#include "localization/odometry.hpp"
#include "localization/field_config.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace localization {

using Gaussian = math::linalg::Gaussian;
using Matrix = math::linalg::Matrix<double>;
using Vector = math::linalg::Vector<double>;
using SolveStatus = math::solver::SolveStatus;

namespace {

constexpr double kMinLength = 1e-6;
constexpr double kMinVariance = 1e-9;
constexpr double kMillimetersPerInch = 25.4;
constexpr double kMaxDistanceReadingMm = 2000.0;
constexpr double kDistanceCalibrationPositionStep = 2.0;
constexpr double kDistanceCalibrationHeadingStep = 5.0 * math::PI / 180.0;
constexpr double kMaxCalibrationResidual = 24.0;
constexpr double kCalibrationHuberResidual = 6.0;
constexpr double kMinCalibrationObservability = 0.005;

using DistanceSensors = std::array<std::unique_ptr<pros::Distance>, 4>;

DistanceSensors create_distance_sensors(const OdometryConfig& config) {
    DistanceSensors sensors;
    if (!config.use_distance_sensors) {
        return sensors;
    }

    for (std::size_t i = 0; i < sensors.size(); ++i) {
        const int port = config.distance_sensors[i].port;
        if (port > 0) {
            sensors[i].reset(
                new pros::Distance(static_cast<std::uint8_t>(port)));
        }
    }
    return sensors;
}

bool valid_distance_reading(double reading_mm) {
    return std::isfinite(reading_mm) && reading_mm >= 0.0 &&
           reading_mm <= kMaxDistanceReadingMm;
}

bool valid_distance_range(double range_inches) {
    return std::isfinite(range_inches) && range_inches >= 0.0 &&
           range_inches <= kMaxDistanceReadingMm / kMillimetersPerInch;
}

/** Expected range to the nearest field edge along a sensor's ray. */
bool predicted_distance(const DistanceSensorConfig& sensor,
                        double x, double y, double heading,
                        double& distance) {
    const double cosine = std::cos(heading);
    const double sine = std::sin(heading);
    const double offset_x = sensor.offset.x.get_value();
    const double offset_y = sensor.offset.y.get_value();
    const double sensor_x = x + cosine * offset_x - sine * offset_y;
    const double sensor_y = y + sine * offset_x + cosine * offset_y;
    const double ray_heading = heading + sensor.mounting_angle.get_value();
    const double ray_x = std::cos(ray_heading);
    const double ray_y = std::sin(ray_heading);
    const double half_length = field_length.get_value() * 0.5;
    const double half_width = field_width.get_value() * 0.5;

    double nearest = std::numeric_limits<double>::infinity();
    if (ray_x > kMinLength) {
        nearest = std::min(nearest, (half_length - sensor_x) / ray_x);
    } else if (ray_x < -kMinLength) {
        nearest = std::min(nearest, (-half_length - sensor_x) / ray_x);
    }
    if (ray_y > kMinLength) {
        nearest = std::min(nearest, (half_width - sensor_y) / ray_y);
    } else if (ray_y < -kMinLength) {
        nearest = std::min(nearest, (-half_width - sensor_y) / ray_y);
    }

    if (!std::isfinite(nearest) || nearest < 0.0) {
        return false;
    }
    distance = nearest;
    return true;
}

/** Wrap an angle to [-pi, pi). */
double wrap_to_pi(double angle) {
    if (!std::isfinite(angle)) {
        return 0.0;
    }

    angle = std::fmod(angle + math::PI, math::TAU);
    if (angle < 0.0) {
        angle += math::TAU;
    }
    return angle - math::PI;
}

/** Wrap an angle to [0, 2*pi). */
double wrap_to_two_pi(double angle) {
    if (!std::isfinite(angle)) {
        return 0.0;
    }

    angle = std::fmod(angle, math::TAU);
    if (angle < 0.0) {
        angle += math::TAU;
    }
    return angle;
}

bool finite_vector(const Vector& vector) {
    for (std::size_t i = 0; i < vector.size(); ++i) {
        if (!std::isfinite(vector(i))) {
            return false;
        }
    }
    return true;
}

/** RAII lock for a PROS mutex. */
class ScopedLock {
 public:
    explicit ScopedLock(pros::Mutex& mutex) : mutex_(mutex) { mutex_.take(); }
    ~ScopedLock() { mutex_.give(); }

    ScopedLock(const ScopedLock&) = delete;
    ScopedLock& operator=(const ScopedLock&) = delete;

 private:
    pros::Mutex& mutex_;
};

/** RAII lock that may fail without blocking. */
class TryScopedLock {
 public:
    TryScopedLock(pros::Mutex& mutex, std::uint32_t timeout_ms)
        : mutex_(mutex), owned_(mutex_.take(timeout_ms)) {}
    ~TryScopedLock() {
        if (owned_) {
            mutex_.give();
        }
    }

    explicit operator bool() const { return owned_; }

    TryScopedLock(const TryScopedLock&) = delete;
    TryScopedLock& operator=(const TryScopedLock&) = delete;

 private:
    pros::Mutex& mutex_;
    bool owned_;
};

}  // namespace

const char* localization_mode_name(LocalizationMode mode) {
    switch (mode) {
        case LocalizationMode::KALMAN_FILTER:
            return "Kalman Filter";
        case LocalizationMode::MONTE_CARLO_LOCALIZATION:
            return "Monte Carlo Localization";
        case LocalizationMode::GAUSSIAN_MIXTURE_MODEL:
            return "Gaussian Mixture Model";
    }
    return "Unknown";
}

math::filters::mcl::ParticleFilterOptions Odometry::particle_options(
    const OdometryConfig& config) {
    math::filters::mcl::ParticleFilterOptions options;
    options.particle_count = std::max<std::size_t>(1, config.particle_count);
    options.resample_ess_ratio = 0.5;
    options.min_weight = 0.0;
    options.resample_after_update = true;
    return options;
}

math::filters::GMMOptions Odometry::gmm_options(
    const OdometryConfig& config) {
    math::filters::GMMOptions options;
    options.max_components =
        std::max<std::size_t>(1, config.gmm_max_components);
    options.min_weight = 0.01;
    options.merge_threshold = 2.0;
    options.covariance_floor = 1e-6;
    return options;
}

Odometry::Odometry(MotorGroup& left_motors_, MotorGroup& right_motors_,
                   InertialSensor& imu_, TrackingWheel* tracking_wheel_,
                   LocalizationMode mode, math::Point start_pos,
                   OdometryConfig config)
    : left_motors(left_motors_),
      right_motors(right_motors_),
      imu(imu_),
      tracking_wheel(tracking_wheel_),
      mode_(mode),
      config_(config),
      distance_sensors_(create_distance_sensors(config)),
      initial_pos_(start_pos),
      initial_heading_(config.start_heading),
      curr_pose_(),
      kalman_(),
      gmm_(gmm_options(config)),
      rng_(static_cast<int>(config.random_seed)),
      particle_filter_(rng_, particle_options(config)),
      sensors_initialized_(false),
      filter_initialized_(false),
      imu_available_(false),
      distance_sensor_calibration_complete_(
          !config.calibrate_distance_sensor_offsets),
      prev_left_position_(std::numeric_limits<double>::quiet_NaN()),
      prev_right_position_(std::numeric_limits<double>::quiet_NaN()),
      prev_track_distance_(std::numeric_limits<double>::quiet_NaN()),
      prev_imu_heading_(std::numeric_limits<double>::quiet_NaN()),
      imu_heading_continuous_(0.0),
      last_status_(SolveStatus::Success) {
    config_.wheel_radius =
        std::max(0.0, config_.wheel_radius.get_value());
    config_.wheel_base = std::max(0.0, config_.wheel_base.get_value());
    config_.encoder_distance_sigma =
        std::max(0.0, config_.encoder_distance_sigma);
    config_.encoder_heading_sigma =
        std::max(0.0, config_.encoder_heading_sigma);
    config_.tracking_wheel_sigma =
        std::max(0.0, config_.tracking_wheel_sigma.get_value());
    config_.imu_heading_sigma =
        std::max(0.0, config_.imu_heading_sigma.get_value());
    config_.distance_sensor_sigma =
        std::max(0.0, config_.distance_sensor_sigma.get_value());
    config_.initial_position_sigma =
        std::max(0.0, config_.initial_position_sigma.get_value());
    config_.initial_heading_sigma =
        std::max(0.0, config_.initial_heading_sigma.get_value());
    config_.particle_motion_noise_scale =
        std::max(0.0, config_.particle_motion_noise_scale);
    if (config_.calibrate_distance_sensor_offsets) {
        for (std::size_t i = 0; i < distance_sensors_.size(); ++i) {
            DistanceSensorCalibrationState& state =
                distance_sensor_calibration_states_[i];
            state.ready = distance_sensors_[i] == nullptr;
            state.estimated_offset = config_.distance_sensors[i].offset;
        }
        distance_sensor_calibration_complete_ = std::all_of(
            distance_sensor_calibration_states_.begin(),
            distance_sensor_calibration_states_.end(),
            [](const DistanceSensorCalibrationState& state) {
                return state.ready;
            });
    }

    curr_pose_.position = initial_pos_;
    curr_pose_.heading = initial_heading_;

    initialize_filters();
    publish_snapshot();
}

Odometry::Odometry(MotorGroup& left_motors_, MotorGroup& right_motors_,
                   InertialSensor& imu_, LocalizationMode mode,
                   math::Point start_pos, OdometryConfig config)
    : Odometry(left_motors_, right_motors_, imu_, nullptr, mode, start_pos,
               config) {}

Odometry::Odometry(MotorGroup& left_motors_, MotorGroup& right_motors_,
                   InertialSensor& imu_, TrackingWheel& tracking_wheel_,
                   LocalizationMode mode, math::Point start_pos,
                   OdometryConfig config)
    : Odometry(left_motors_, right_motors_, imu_, &tracking_wheel_, mode,
               start_pos, config) {}

Odometry::Odometry(MotorGroup& left_motors_, MotorGroup& right_motors_,
                   InertialSensor& imu_, TrackingWheel& tracking_wheel_,
                   math::Point start_pos)
    : Odometry(left_motors_, right_motors_, imu_, &tracking_wheel_,
               LocalizationMode::KALMAN_FILTER, start_pos, OdometryConfig()) {}

Odometry::Odometry(MotorGroup& left_motors_, MotorGroup& right_motors_,
                   InertialSensor& imu_, TrackingWheel& tracking_wheel_,
                   math::fieldunit<> start_pos_x,
                   math::fieldunit<> start_pos_y)
    : Odometry(left_motors_, right_motors_, imu_, &tracking_wheel_,
               LocalizationMode::KALMAN_FILTER,
               math::Point(start_pos_x, start_pos_y), OdometryConfig()) {}

math::Point Odometry::pos() const {
    ScopedLock lock(snapshot_mutex_);
    return published_pose_.position;
}

math::Point Odometry::position() const {
    return pos();
}

Vector Odometry::pos_vector() const {
    return pos().as<Vector>();
}

Pose Odometry::pose() const {
    ScopedLock lock(snapshot_mutex_);
    Pose result = published_pose_;
    result.heading = wrap_to_two_pi(result.heading);
    return result;
}

bool Odometry::try_pose(Pose& out, std::uint32_t timeout_ms) const {
    TryScopedLock lock(snapshot_mutex_, timeout_ms);
    if (!lock) {
        return false;
    }

    out = published_pose_;
    out.heading = wrap_to_two_pi(out.heading);
    return true;
}

Vector Odometry::pose_vector() const {
    return pose().as<Vector>();
}

math::angle<> Odometry::heading() const {
    ScopedLock lock(snapshot_mutex_);
    return wrap_to_two_pi(published_pose_.heading);
}

void Odometry::initialize_filters() {
    const Vector initial_state{curr_pose_.position.x, curr_pose_.position.y,
                               curr_pose_.heading};

    Matrix initial_covariance = Matrix::zeros(3, 3);
    const double position_variance = std::max(
        config_.initial_position_sigma.get_value() *
            config_.initial_position_sigma.get_value(),
        kMinVariance);
    const double heading_variance = std::max(
        config_.initial_heading_sigma.get_value() *
            config_.initial_heading_sigma.get_value(),
        kMinVariance);
    initial_covariance(0, 0) = position_variance;
    initial_covariance(1, 1) = position_variance;
    initial_covariance(2, 2) = heading_variance;

    switch (mode_) {
        case LocalizationMode::KALMAN_FILTER: {
            kalman_.reset();
            last_status_ = kalman_.initialize(initial_state,
                                              initial_covariance);
            filter_initialized_ = (last_status_ == SolveStatus::Success);
            break;
        }

        case LocalizationMode::GAUSSIAN_MIXTURE_MODEL: {
            const std::size_t count = std::max<std::size_t>(
                1, config_.gmm_initial_components);
            const double spread = std::sqrt(heading_variance);

            std::vector<math::filters::GaussianComponent> components;
            components.reserve(count);

            for (std::size_t i = 0; i < count; ++i) {
                const double offset =
                    (count == 1)
                        ? 0.0
                        : (static_cast<double>(i) -
                           0.5 * static_cast<double>(count - 1)) *
                              spread;

                const Vector mean{initial_state(0), initial_state(1),
                                  initial_state(2) + offset};
                Gaussian distribution;
                const SolveStatus create_status =
                    Gaussian::create(mean, initial_covariance, distribution);
                if (create_status != SolveStatus::Success) {
                    last_status_ = create_status;
                    filter_initialized_ = false;
                    last_covariance_ = Matrix::zeros(3, 3);
                    return;
                }

                math::filters::GaussianComponent component;
                component.distribution = distribution;
                component.weight = 1.0 / static_cast<double>(count);
                components.push_back(component);
            }

            last_status_ = gmm_.initialize(components);
            filter_initialized_ = (last_status_ == SolveStatus::Success);
            break;
        }

        case LocalizationMode::MONTE_CARLO_LOCALIZATION: {
            particle_filter_.reset();

            const double position_sigma =
                config_.initial_position_sigma.get_value();
            const double heading_sigma =
                config_.initial_heading_sigma.get_value();

            const math::filters::mcl::ParticleFilter::InitialStateSampler
                sampler = [this, position_sigma,
                           heading_sigma](math::random::RandomSource& random,
                                          Vector& state) {
                    state = Vector{curr_pose_.position.x +
                                       random.normal(0.0, position_sigma),
                                   curr_pose_.position.y +
                                       random.normal(0.0, position_sigma),
                                   curr_pose_.heading +
                                       random.normal(0.0, heading_sigma)};
                    return SolveStatus::Success;
                };

            last_status_ =
                particle_filter_.initialize_random(3, sampler);
            filter_initialized_ = (last_status_ == SolveStatus::Success);
            break;
        }
    }

    last_covariance_ = current_covariance();
}

void Odometry::update() {
    ScopedLock lock(state_mutex_);

    const double left_position = left_motors.average_position();
    const double right_position = right_motors.average_position();
    const double track_distance =
        (tracking_wheel != nullptr)
            ? tracking_wheel->distance().get_value()
            : 0.0;
    const double raw_imu_heading = imu.heading().get_value();
    std::array<double, 4> distance_readings;
    distance_readings.fill(std::numeric_limits<double>::quiet_NaN());
    for (std::size_t i = 0; i < distance_sensors_.size(); ++i) {
        if (distance_sensors_[i] != nullptr) {
            const double reading_mm = distance_sensors_[i]->get_distance();
            if (valid_distance_reading(reading_mm)) {
                distance_readings[i] = reading_mm / kMillimetersPerInch;
            }
        }
    }

    const bool left_ok =
        left_motors.count() > 0 && std::isfinite(left_position);
    const bool right_ok =
        right_motors.count() > 0 && std::isfinite(right_position);
    const bool track_ok =
        tracking_wheel != nullptr && std::isfinite(track_distance);
    const bool imu_ok = std::isfinite(raw_imu_heading);

    // First update: record baselines and initialize the selected filter.
    if (!sensors_initialized_) {
        if (left_ok) {
            prev_left_position_ = left_position;
        }
        if (right_ok) {
            prev_right_position_ = right_position;
        }
        if (track_ok) {
            prev_track_distance_ = track_distance;
        }
        if (imu_ok) {
            prev_imu_heading_ = raw_imu_heading;
            imu_heading_continuous_ = curr_pose_.heading;
            imu_available_ = true;
        } else {
            imu_available_ = false;
        }

        sensors_initialized_ = true;
        initialize_filters();
        publish_snapshot();
        return;
    }

    // Encoder travel, converted from degrees to linear distance.
    double left_delta = 0.0;
    if (left_ok) {
        if (std::isfinite(prev_left_position_)) {
            left_delta = (left_position - prev_left_position_) *
                         math::PI / 180.0 *
                             config_.wheel_radius.get_value();
        }
        prev_left_position_ = left_position;
    }

    double right_delta = 0.0;
    if (right_ok) {
        if (std::isfinite(prev_right_position_)) {
            right_delta = (right_position - prev_right_position_) *
                          math::PI / 180.0 *
                              config_.wheel_radius.get_value();
        }
        prev_right_position_ = right_position;
    }

    const bool both_encoders = left_ok && right_ok;
    const bool any_encoder = left_ok || right_ok;
    const double encoder_forward =
        both_encoders ? 0.5 * (left_delta + right_delta)
                      : (left_ok ? left_delta : right_delta);
    const double encoder_heading =
        (both_encoders &&
         config_.wheel_base.get_value() > kMinLength)
            ? (right_delta - left_delta) /
                  config_.wheel_base.get_value()
            : 0.0;

    // IMU heading is unwrapped so the filter can keep a continuous heading.
    double imu_delta = 0.0;
    if (imu_ok) {
        if (imu_available_ && std::isfinite(prev_imu_heading_)) {
            imu_delta = wrap_to_pi(raw_imu_heading - prev_imu_heading_);
            imu_heading_continuous_ += imu_delta;
        } else {
            // First read, or the sensor just came back after a failure.
            // Re-baseline instead of integrating across the outage.
            imu_heading_continuous_ = curr_pose_.heading;
        }
        prev_imu_heading_ = raw_imu_heading;
        imu_available_ = true;
    } else {
        imu_available_ = false;
    }

    // Tracking-wheel travel.
    double track_delta = 0.0;
    if (track_ok) {
        if (std::isfinite(prev_track_distance_)) {
            track_delta = track_distance - prev_track_distance_;
        }
        prev_track_distance_ = track_distance;
    }

    // Encoders estimate forward travel when available; the tracking wheel
    // corrects that prediction below.
    double control_forward = encoder_forward;
    double control_heading = encoder_heading;
    bool track_in_control = false;
    bool imu_in_control = false;
    const double lateral_offset =
        (tracking_wheel != nullptr)
            ? tracking_wheel->lateral_offset().get_value()
            : 0.0;

    if (!both_encoders || config_.wheel_base.get_value() <= kMinLength) {
        if (imu_available_) {
            control_heading = imu_delta;
            imu_in_control = true;
        } else {
            control_heading = 0.0;
        }
    }

    if (!std::isfinite(control_heading)) {
        control_heading = 0.0;
    }

    if (!any_encoder) {
        if (track_ok) {
            control_forward =
                track_delta + lateral_offset * control_heading;
            track_in_control = true;
        } else {
            control_forward = 0.0;
        }
    }

    if (!std::isfinite(control_forward)) {
        control_forward = 0.0;
    }

    const double heading_delta_for_track =
        imu_available_ ? imu_delta : control_heading;
    const double track_forward =
        track_delta + lateral_offset * heading_delta_for_track;

    const bool use_track = track_ok && !track_in_control;
    const bool use_imu = imu_available_ && !imu_in_control;

    const Pose previous_pose = curr_pose_;
    const Pose dead_reckoned =
        dead_reckon(previous_pose, control_forward, control_heading);

    if (!filter_initialized_) {
        initialize_filters();
    }
    if (!filter_initialized_) {
        curr_pose_ = dead_reckoned;
        publish_snapshot();
        return;
    }

    SolveStatus status = SolveStatus::Success;
    switch (mode_) {
        case LocalizationMode::KALMAN_FILTER:
            status = predict_kalman(control_forward, control_heading);
            break;
        case LocalizationMode::GAUSSIAN_MIXTURE_MODEL:
            status = predict_gmm(control_forward, control_heading);
            break;
        case LocalizationMode::MONTE_CARLO_LOCALIZATION:
            status = predict_mcl(control_forward, control_heading);
            break;
    }

    if (status != SolveStatus::Success) {
        curr_pose_ = dead_reckoned;
        initialize_filters();
        last_status_ = status;
        publish_snapshot();
        return;
    }

    const bool calibrating_distance_offsets =
        config_.calibrate_distance_sensor_offsets &&
        !distance_sensor_calibration_complete_;
    std::array<double, 4> correction_readings = distance_readings;
    if (calibrating_distance_offsets) {
        correction_readings.fill(std::numeric_limits<double>::quiet_NaN());
    }

    SolveStatus correction_status = SolveStatus::Success;

    if (mode_ == LocalizationMode::MONTE_CARLO_LOCALIZATION) {
        correction_status =
            correct_mcl(track_forward, use_track, imu_heading_continuous_,
                        use_imu, correction_readings, previous_pose,
                        heading_delta_for_track);
    } else {
        if (use_track) {
            const SolveStatus track_status =
                correct_track(track_forward, previous_pose,
                              heading_delta_for_track);
            if (track_status != SolveStatus::Success) {
                correction_status = track_status;
            }
        }

        if (use_imu) {
            const SolveStatus heading_status =
                correct_heading(imu_heading_continuous_);
            if (heading_status != SolveStatus::Success &&
                correction_status == SolveStatus::Success) {
                correction_status = heading_status;
            }
        }

        if (!calibrating_distance_offsets) {
            const SolveStatus distance_status =
                correct_distance_sensors(distance_readings);
            if (distance_status != SolveStatus::Success &&
                correction_status == SolveStatus::Success) {
                correction_status = distance_status;
            }
        }
    }

    last_status_ = correction_status;

    const bool filter_state_published = publish_filter_state();
    if (!filter_state_published) {
        curr_pose_ = dead_reckoned;
        initialize_filters();
        last_status_ = SolveStatus::NumericalFailure;
    }

    if (filter_state_published && calibrating_distance_offsets) {
        collect_distance_sensor_calibration(distance_readings);
    }

    publish_snapshot();
}

SolveStatus Odometry::predict_kalman(double forward, double heading) {
    if (!kalman_.initialized() || kalman_.state_dim() != 3) {
        return SolveStatus::InvalidDimensions;
    }

    const Vector& state = kalman_.state();
    if (!finite_vector(state)) {
        return SolveStatus::NonFiniteInput;
    }

    const double mid_heading = state(2) + 0.5 * heading;

    Matrix transition = Matrix::identity(3);
    Matrix control_matrix = Matrix::zeros(3, 2);
    control_matrix(0, 0) = std::cos(mid_heading);
    control_matrix(1, 0) = std::sin(mid_heading);
    control_matrix(2, 1) = 1.0;

    const Vector control{forward, heading};
    const Matrix noise = process_noise(forward, heading, 1.0);

    return kalman_.predict(transition, control_matrix, control, noise);
}

SolveStatus Odometry::predict_gmm(double forward, double heading) {
    const std::vector<math::filters::GaussianComponent>& components =
        gmm_.components();
    if (components.empty()) {
        return SolveStatus::InvalidDimensions;
    }

    std::vector<math::filters::GaussianComponent> shifted;
    shifted.reserve(components.size());

    for (const math::filters::GaussianComponent& component : components) {
        const Vector& mean = component.distribution.mean();
        if (mean.size() != 3) {
            return SolveStatus::InvalidDimensions;
        }

        const double mid_heading = mean(2) + 0.5 * heading;
        const Vector shifted_mean{mean(0) + forward * std::cos(mid_heading),
                                  mean(1) + forward * std::sin(mid_heading),
                                  mean(2) + heading};

        // A tiny diagonal jitter keeps a component's covariance positive
        // definite after many measurement updates.
        Matrix covariance = component.distribution.covariance();
        for (std::size_t i = 0; i < 3; ++i) {
            covariance(i, i) += kMinVariance;
        }

        Gaussian distribution;
        const SolveStatus create_status =
            Gaussian::create(shifted_mean, covariance, distribution);
        if (create_status != SolveStatus::Success) {
            return create_status;
        }

        math::filters::GaussianComponent shifted_component;
        shifted_component.distribution = distribution;
        shifted_component.weight = component.weight;
        shifted.push_back(shifted_component);
    }

    SolveStatus status = gmm_.initialize(shifted);
    if (status != SolveStatus::Success) {
        return status;
    }

    const Matrix transition = Matrix::identity(3);
    const Matrix noise = process_noise(forward, heading, 1.0);
    return gmm_.predict(transition, noise);
}

SolveStatus Odometry::predict_mcl(double forward, double heading) {
    const math::filters::mcl::GaussianMotionModel::TransitionFunction
        transition = [](const Vector& state, const Vector& control,
                        Vector& predicted) {
            if (state.size() != 3 || control.size() != 2) {
                return SolveStatus::InvalidDimensions;
            }

            const double mid_heading = state(2) + 0.5 * control(1);
            predicted = Vector{state(0) + control(0) * std::cos(mid_heading),
                               state(1) + control(0) * std::sin(mid_heading),
                               state(2) + control(1)};
            return SolveStatus::Success;
        };

    const Matrix noise = process_noise(
        forward, heading, config_.particle_motion_noise_scale);
    const math::filters::mcl::GaussianMotionModel motion_model(
        3, 2, transition, noise);
    if (!motion_model.valid()) {
        return motion_model.status();
    }

    const Vector control{forward, heading};
    return particle_filter_.predict(control, motion_model);
}

SolveStatus Odometry::correct_track(double track_forward,
                                    const Pose& previous_pose,
                                    double heading_delta) {
    if (!std::isfinite(track_forward) || !std::isfinite(heading_delta)) {
        return SolveStatus::NonFiniteInput;
    }

    const double reference_heading =
        previous_pose.heading + 0.5 * heading_delta;
    const double cosine = std::cos(reference_heading);
    const double sine = std::sin(reference_heading);

    // The tracking wheel measures forward displacement. Project the measured
    // displacement onto the previous heading to get a pose measurement.
    const double offset = cosine * previous_pose.position.x +
                          sine * previous_pose.position.y;
    const Vector measurement{track_forward + offset};

    Matrix measurement_matrix = Matrix::zeros(1, 3);
    measurement_matrix(0, 0) = cosine;
    measurement_matrix(0, 1) = sine;

    const double variance = std::max(
        config_.tracking_wheel_sigma.get_value() *
            config_.tracking_wheel_sigma.get_value(),
        kMinVariance);
    Matrix measurement_noise = Matrix::zeros(1, 1);
    measurement_noise(0, 0) = variance;

    if (mode_ == LocalizationMode::KALMAN_FILTER) {
        return kalman_.update(measurement, measurement_matrix,
                              measurement_noise);
    }
    if (mode_ == LocalizationMode::GAUSSIAN_MIXTURE_MODEL) {
        return gmm_.update(measurement, measurement_matrix,
                           measurement_noise);
    }
    return SolveStatus::UnsupportedMethod;
}

SolveStatus Odometry::correct_heading(double measured_heading) {
    if (!std::isfinite(measured_heading)) {
        return SolveStatus::NonFiniteInput;
    }

    double predicted_heading = curr_pose_.heading;

    if (mode_ == LocalizationMode::KALMAN_FILTER) {
        if (!kalman_.initialized() || kalman_.state_dim() != 3) {
            return SolveStatus::InvalidDimensions;
        }
        predicted_heading = kalman_.state()(2);
    } else if (mode_ == LocalizationMode::GAUSSIAN_MIXTURE_MODEL) {
        const math::filters::GMMEstimate estimate = gmm_.estimate();
        if (!estimate.success() || estimate.mean.size() != 3) {
            return estimate.status;
        }
        predicted_heading = estimate.mean(2);
    } else {
        return SolveStatus::UnsupportedMethod;
    }

    // Keep the measurement close to the predicted heading so the filter never
    // sees a 2*pi jump when the robot crosses the angle wrap boundary.
    const double measurement_value =
        predicted_heading + wrap_to_pi(measured_heading - predicted_heading);
    const Vector measurement{measurement_value};

    Matrix measurement_matrix = Matrix::zeros(1, 3);
    measurement_matrix(0, 2) = 1.0;

    const double variance = std::max(
        config_.imu_heading_sigma.get_value() *
            config_.imu_heading_sigma.get_value(),
        kMinVariance);
    Matrix measurement_noise = Matrix::zeros(1, 1);
    measurement_noise(0, 0) = variance;

    if (mode_ == LocalizationMode::KALMAN_FILTER) {
        return kalman_.update(measurement, measurement_matrix,
                              measurement_noise);
    }
    return gmm_.update(measurement, measurement_matrix, measurement_noise);
}

SolveStatus Odometry::correct_distance_sensors(
    const std::array<double, 4>& readings) {
    const double variance = std::max(
        config_.distance_sensor_sigma.get_value() *
            config_.distance_sensor_sigma.get_value(),
        kMinVariance);
    Matrix measurement_noise = Matrix::zeros(1, 1);
    measurement_noise(0, 0) = variance;

    for (std::size_t i = 0; i < readings.size(); ++i) {
        if (!valid_distance_range(readings[i]) ||
            distance_sensors_[i] == nullptr) {
            continue;
        }

        double x = curr_pose_.position.x.get_value();
        double y = curr_pose_.position.y.get_value();
        double heading = curr_pose_.heading.get_value();
        if (mode_ == LocalizationMode::KALMAN_FILTER) {
            if (!kalman_.initialized() || kalman_.state_dim() != 3) {
                return SolveStatus::InvalidDimensions;
            }
            const Vector& state = kalman_.state();
            x = state(0);
            y = state(1);
            heading = state(2);
        } else if (mode_ == LocalizationMode::GAUSSIAN_MIXTURE_MODEL) {
            const math::filters::GMMEstimate estimate = gmm_.estimate();
            if (!estimate.success() || estimate.mean.size() != 3) {
                return estimate.status;
            }
            x = estimate.mean(0);
            y = estimate.mean(1);
            heading = estimate.mean(2);
        } else {
            return SolveStatus::UnsupportedMethod;
        }

        double predicted = 0.0;
        if (!predicted_distance(config_.distance_sensors[i], x, y,
                                heading, predicted)) {
            continue;
        }

        const double steps[3] = {1e-3, 1e-3, 1e-5};
        const double state_values[3] = {x, y, heading};
        double derivatives[3] = {};
        bool derivative_valid = true;
        for (std::size_t dimension = 0; dimension < 3; ++dimension) {
            double plus[3] = {x, y, heading};
            double minus[3] = {x, y, heading};
            plus[dimension] += steps[dimension];
            minus[dimension] -= steps[dimension];
            double plus_distance = 0.0;
            double minus_distance = 0.0;
            if (!predicted_distance(config_.distance_sensors[i], plus[0],
                                    plus[1], plus[2], plus_distance) ||
                !predicted_distance(config_.distance_sensors[i], minus[0],
                                    minus[1], minus[2], minus_distance)) {
                derivative_valid = false;
                break;
            }
            derivatives[dimension] =
                (plus_distance - minus_distance) /
                (2.0 * steps[dimension]);
        }
        if (!derivative_valid) {
            continue;
        }

        Matrix measurement_matrix = Matrix::zeros(1, 3);
        double projected_state = 0.0;
        for (std::size_t dimension = 0; dimension < 3; ++dimension) {
            measurement_matrix(0, dimension) = derivatives[dimension];
            projected_state += derivatives[dimension] * state_values[dimension];
        }
        const Vector measurement{
            readings[i] - predicted + projected_state};

        SolveStatus status = SolveStatus::Success;
        if (mode_ == LocalizationMode::KALMAN_FILTER) {
            status = kalman_.update(measurement, measurement_matrix,
                                    measurement_noise);
        } else {
            status = gmm_.update(measurement, measurement_matrix,
                                 measurement_noise);
        }
        if (status != SolveStatus::Success) {
            return status;
        }
    }

    return SolveStatus::Success;
}

void Odometry::collect_distance_sensor_calibration(
    const std::array<double, 4>& readings) {
    if (distance_sensor_calibration_complete_) {
        return;
    }

    const double x = curr_pose_.position.x.get_value();
    const double y = curr_pose_.position.y.get_value();
    const double heading = curr_pose_.heading.get_value();

    for (std::size_t i = 0; i < distance_sensors_.size(); ++i) {
        DistanceSensorCalibrationState& state =
            distance_sensor_calibration_states_[i];
        if (distance_sensors_[i] == nullptr || state.ready) {
            continue;
        }

        if (!valid_distance_range(readings[i])) {
            continue;
        }

        if (state.has_last_pose) {
            const double dx = x - state.last_pose.position.x.get_value();
            const double dy = y - state.last_pose.position.y.get_value();
            const double heading_delta =
                wrap_to_pi(heading - state.last_pose.heading.get_value());
            if (std::hypot(dx, dy) < kDistanceCalibrationPositionStep &&
                std::abs(heading_delta) < kDistanceCalibrationHeadingStep) {
                continue;
            }
        }

        double predicted = 0.0;
        if (!predicted_distance(config_.distance_sensors[i], x, y,
                                heading, predicted) ||
            predicted > kMaxDistanceReadingMm / kMillimetersPerInch) {
            continue;
        }

        constexpr double derivative_step = 1e-3;
        const DistanceSensorConfig& sensor = config_.distance_sensors[i];
        double offset_derivatives[2] = {};
        bool derivatives_valid = true;
        for (std::size_t dimension = 0; dimension < 2; ++dimension) {
            DistanceSensorConfig plus_sensor = sensor;
            DistanceSensorConfig minus_sensor = sensor;
            if (dimension == 0) {
                plus_sensor.offset.x += derivative_step;
                minus_sensor.offset.x -= derivative_step;
            } else {
                plus_sensor.offset.y += derivative_step;
                minus_sensor.offset.y -= derivative_step;
            }

            double plus_distance = 0.0;
            double minus_distance = 0.0;
            if (!predicted_distance(plus_sensor, x, y, heading,
                                    plus_distance) ||
                !predicted_distance(minus_sensor, x, y, heading,
                                    minus_distance)) {
                derivatives_valid = false;
                break;
            }
            offset_derivatives[dimension] =
                (plus_distance - minus_distance) / (2.0 * derivative_step);
        }
        if (!derivatives_valid) {
            continue;
        }

        const double residual = readings[i] - predicted;
        if (!std::isfinite(residual) ||
            std::abs(residual) > kMaxCalibrationResidual) {
            continue;
        }

        const double absolute_residual = std::abs(residual);
        const double weight =
            absolute_residual > kCalibrationHuberResidual
                ? kCalibrationHuberResidual / absolute_residual
                : 1.0;
        const double derivative_x = offset_derivatives[0];
        const double derivative_y = offset_derivatives[1];
        state.normal_xx += weight * derivative_x * derivative_x;
        state.normal_xy += weight * derivative_x * derivative_y;
        state.normal_yy += weight * derivative_y * derivative_y;
        state.rhs_x += weight * derivative_x * residual;
        state.rhs_y += weight * derivative_y * residual;
        ++state.sample_count;
        state.last_pose = curr_pose_;
        state.has_last_pose = true;

        if (state.sample_count < kDistanceSensorCalibrationSamples) {
            continue;
        }

        const double trace = state.normal_xx + state.normal_yy;
        const double determinant =
            state.normal_xx * state.normal_yy -
            state.normal_xy * state.normal_xy;
        if (trace <= kMinVariance ||
            determinant / (trace * trace) <
                kMinCalibrationObservability) {
            continue;
        }

        const double offset_delta_x =
            (state.normal_yy * state.rhs_x -
             state.normal_xy * state.rhs_y) /
            determinant;
        const double offset_delta_y =
            (state.normal_xx * state.rhs_y -
             state.normal_xy * state.rhs_x) /
            determinant;
        state.estimated_offset =
            math::Point(sensor.offset.x + offset_delta_x,
                        sensor.offset.y + offset_delta_y);
        state.ready = true;
    }

    for (std::size_t i = 0; i < distance_sensors_.size(); ++i) {
        if (!distance_sensor_calibration_states_[i].ready) {
            return;
        }
    }

    for (std::size_t i = 0; i < distance_sensors_.size(); ++i) {
        if (distance_sensors_[i] != nullptr) {
            config_.distance_sensors[i].offset =
                distance_sensor_calibration_states_[i].estimated_offset;
        }
    }

    distance_sensor_calibration_complete_ = true;
}

SolveStatus Odometry::correct_mcl(double track_forward, bool has_track,
                                  double measured_heading, bool has_heading,
                                  const std::array<double, 4>&
                                      distance_readings,
                                  const Pose& previous_pose,
                                  double heading_delta) {
    has_track = has_track && std::isfinite(track_forward);
    has_heading = has_heading && std::isfinite(measured_heading);

    std::array<bool, 4> has_distance{};
    std::size_t distance_count = 0;
    for (std::size_t i = 0; i < distance_readings.size(); ++i) {
        has_distance[i] =
            distance_sensors_[i] != nullptr &&
            valid_distance_range(distance_readings[i]);
        distance_count += static_cast<std::size_t>(has_distance[i]);
    }

    if (!has_track && !has_heading && distance_count == 0) {
        return SolveStatus::Success;
    }

    const std::size_t measurement_size =
        static_cast<std::size_t>(has_track) +
        static_cast<std::size_t>(has_heading) + distance_count;
    Vector measurement(measurement_size);

    std::size_t index = 0;
    if (has_track) {
        measurement(index++) = track_forward;
    }
    if (has_heading) {
        measurement(index++) = measured_heading;
    }
    for (std::size_t i = 0; i < has_distance.size(); ++i) {
        if (has_distance[i]) {
            measurement(index++) = distance_readings[i];
        }
    }

    const double reference_heading =
        previous_pose.heading + 0.5 * heading_delta;
    const double cosine = std::cos(reference_heading);
    const double sine = std::sin(reference_heading);
    const double offset = cosine * previous_pose.position.x +
                          sine * previous_pose.position.y;

    const double track_variance = std::max(
        config_.tracking_wheel_sigma.get_value() *
            config_.tracking_wheel_sigma.get_value(),
        kMinVariance);
    const double imu_variance = std::max(
        config_.imu_heading_sigma.get_value() *
            config_.imu_heading_sigma.get_value(),
        kMinVariance);
    const double distance_variance = std::max(
        config_.distance_sensor_sigma.get_value() *
            config_.distance_sensor_sigma.get_value(),
        kMinVariance);
    const double track_log_normalizer =
        std::log(math::TAU * track_variance);
    const double imu_log_normalizer =
        std::log(math::TAU * imu_variance);
    const double distance_log_normalizer =
        std::log(math::TAU * distance_variance);
    const std::array<DistanceSensorConfig, 4> distance_configs =
        config_.distance_sensors;

    const math::filters::mcl::ParticleFilter::LogLikelihoodModel likelihood =
        [has_track, has_heading, track_variance, imu_variance,
         has_distance, distance_variance, track_log_normalizer,
         imu_log_normalizer, distance_log_normalizer, distance_configs,
         cosine, sine, offset](const Vector& state, const Vector& z,
                               double& log_likelihood) {
            if (state.size() != 3) {
                return SolveStatus::InvalidDimensions;
            }

            double value = 0.0;
            std::size_t measurement_index = 0;

            if (has_track) {
                const double predicted =
                    cosine * state(0) + sine * state(1) - offset;
                const double residual = z(measurement_index++) - predicted;
                value -= 0.5 * (residual * residual / track_variance +
                                track_log_normalizer);
            }

            if (has_heading) {
                const double residual =
                    wrap_to_pi(z(measurement_index++) - state(2));
                value -= 0.5 * (residual * residual / imu_variance +
                                imu_log_normalizer);
            }

            for (std::size_t i = 0; i < has_distance.size(); ++i) {
                if (!has_distance[i]) {
                    continue;
                }
                double predicted = 0.0;
                if (!predicted_distance(distance_configs[i], state(0),
                                        state(1), state(2), predicted)) {
                    predicted = 1e6;
                }
                const double residual =
                    z(measurement_index++) - predicted;
                value -= 0.5 * (residual * residual / distance_variance +
                                distance_log_normalizer);
            }

            log_likelihood = value;
            return SolveStatus::Success;
        };

    return particle_filter_.update(measurement, likelihood);
}

bool Odometry::publish_filter_state() {
    switch (mode_) {
        case LocalizationMode::KALMAN_FILTER: {
            if (!kalman_.initialized() || kalman_.state_dim() != 3) {
                return false;
            }

            const Vector& state = kalman_.state();
            if (!finite_vector(state)) {
                return false;
            }

            curr_pose_.position = math::Point(state(0), state(1));
            curr_pose_.heading = state(2);
            last_covariance_ = kalman_.covariance();
            return true;
        }

        case LocalizationMode::GAUSSIAN_MIXTURE_MODEL: {
            const math::filters::GMMEstimate estimate = gmm_.estimate();
            if (!estimate.success() || estimate.mean.size() != 3 ||
                !finite_vector(estimate.mean)) {
                return false;
            }

            curr_pose_.position =
                math::Point(estimate.mean(0), estimate.mean(1));
            curr_pose_.heading = estimate.mean(2);
            last_covariance_ = estimate.covariance;
            return true;
        }

        case LocalizationMode::MONTE_CARLO_LOCALIZATION: {
            const math::filters::mcl::ParticleEstimate estimate =
                particle_filter_.estimate();
            if (!estimate.success() || estimate.mean.size() != 3 ||
                !finite_vector(estimate.mean)) {
                return false;
            }

            curr_pose_.position =
                math::Point(estimate.mean(0), estimate.mean(1));
            curr_pose_.heading = estimate.mean(2);
            last_covariance_ = estimate.covariance;
            return true;
        }
    }

    return false;
}

Matrix Odometry::current_covariance() const {
    switch (mode_) {
        case LocalizationMode::KALMAN_FILTER:
            if (kalman_.initialized() && kalman_.state_dim() == 3) {
                return kalman_.covariance();
            }
            break;

        case LocalizationMode::GAUSSIAN_MIXTURE_MODEL: {
            const math::filters::GMMEstimate estimate = gmm_.estimate();
            if (estimate.success()) {
                return estimate.covariance;
            }
            break;
        }

        case LocalizationMode::MONTE_CARLO_LOCALIZATION: {
            const math::filters::mcl::ParticleEstimate estimate =
                particle_filter_.estimate();
            if (estimate.success()) {
                return estimate.covariance;
            }
            break;
        }
    }

    return Matrix::zeros(3, 3);
}

void Odometry::publish_snapshot() {
    // Every caller except the constructor holds state_mutex_, so the fields
    // copied below are stable. The object is not shared during construction.
    // snapshot_mutex_ is only held for the copy, never during filter math.
    ScopedLock lock(snapshot_mutex_);
    published_pose_ = curr_pose_;
    published_covariance_ = last_covariance_;
    published_mode_ = mode_;
    published_status_ = last_status_;
    published_initialized_ = sensors_initialized_ && filter_initialized_;
}

void Odometry::reset_pose_locked(const Pose& new_pose) {
    curr_pose_ = new_pose;
    imu_heading_continuous_ = new_pose.heading;
    initialize_filters();
}

Matrix Odometry::process_noise(double forward, double heading,
                               double scale) const {
    const double effective_scale = std::max(0.0, scale);
    const double travel =
        std::abs(forward) +
        0.5 * std::abs(heading) *
        std::max(0.0, config_.wheel_base.get_value());

    const double position_sigma =
        std::max(config_.encoder_distance_sigma * std::max(travel, 0.05),
                 1e-4) *
        effective_scale;
    const double heading_sigma =
        std::max(config_.encoder_heading_sigma *
                     std::max(std::abs(heading), 0.005),
                 1e-5) *
        effective_scale;

    Matrix noise = Matrix::zeros(3, 3);
    noise(0, 0) = position_sigma * position_sigma + kMinVariance;
    noise(1, 1) = position_sigma * position_sigma + kMinVariance;
    noise(2, 2) = heading_sigma * heading_sigma + kMinVariance;
    return noise;
}

Pose Odometry::dead_reckon(const Pose& from, double forward,
                           double heading) const {
    Pose result = from;
    const double mid_heading = from.heading + 0.5 * heading;
    result.position.x += forward * std::cos(mid_heading);
    result.position.y += forward * std::sin(mid_heading);
    result.heading += heading;
    return result;
}

void Odometry::reset_pos() {
    reset_pos(math::Point());
}

void Odometry::reset_pos(math::Point new_pos) {
    ScopedLock lock(state_mutex_);
    curr_pose_.position = new_pos;
    initialize_filters();
    publish_snapshot();
}

void Odometry::reset_pos(math::fieldunit<> new_x,
                         math::fieldunit<> new_y) {
    reset_pos(math::Point(new_x, new_y));
}

void Odometry::reset_pose(const Pose& new_pose) {
    ScopedLock lock(state_mutex_);
    reset_pose_locked(new_pose);
    publish_snapshot();
}

void Odometry::reset_pose(math::fieldunit<> new_x, math::fieldunit<> new_y,
                          math::angle<> new_heading) {
    Pose new_pose;
    new_pose.position = math::Point(new_x, new_y);
    new_pose.heading = new_heading;
    reset_pose(new_pose);
}

void Odometry::reset_heading(math::angle<> new_heading) {
    ScopedLock lock(state_mutex_);
    Pose new_pose = curr_pose_;
    new_pose.heading = new_heading;
    reset_pose_locked(new_pose);
    publish_snapshot();
}

void Odometry::reset_to_start() {
    ScopedLock lock(state_mutex_);
    Pose start_pose;
    start_pose.position = initial_pos_;
    start_pose.heading = initial_heading_;
    reset_pose_locked(start_pose);
    publish_snapshot();
}

void Odometry::reset_sensors() {
    ScopedLock lock(state_mutex_);
    sensors_initialized_ = false;
    imu_available_ = false;
    prev_left_position_ = std::numeric_limits<double>::quiet_NaN();
    prev_right_position_ = std::numeric_limits<double>::quiet_NaN();
    prev_track_distance_ = std::numeric_limits<double>::quiet_NaN();
    prev_imu_heading_ = std::numeric_limits<double>::quiet_NaN();
    publish_snapshot();
}

LocalizationMode Odometry::localization_mode() const {
    ScopedLock lock(snapshot_mutex_);
    return published_mode_;
}

const char* Odometry::localization_mode_name() const {
    return localization::localization_mode_name(localization_mode());
}

void Odometry::set_localization_mode(LocalizationMode mode) {
    ScopedLock lock(state_mutex_);
    if (mode == mode_ && filter_initialized_) {
        return;
    }

    mode_ = mode;
    initialize_filters();
    publish_snapshot();
}

bool Odometry::initialized() const {
    ScopedLock lock(snapshot_mutex_);
    return published_initialized_;
}

bool Odometry::distance_sensor_calibration_active() const {
    ScopedLock lock(state_mutex_);
    return config_.use_distance_sensors &&
           config_.calibrate_distance_sensor_offsets &&
           !distance_sensor_calibration_complete_;
}

bool Odometry::distance_sensor_calibration_complete() const {
    ScopedLock lock(state_mutex_);
    return config_.use_distance_sensors &&
           config_.calibrate_distance_sensor_offsets &&
           distance_sensor_calibration_complete_;
}

std::array<math::Point, 4> Odometry::distance_sensor_offsets() const {
    ScopedLock lock(state_mutex_);
    std::array<math::Point, 4> offsets;
    for (std::size_t i = 0; i < offsets.size(); ++i) {
        offsets[i] = config_.distance_sensors[i].offset;
    }
    return offsets;
}

Matrix Odometry::covariance() const {
    ScopedLock lock(snapshot_mutex_);
    return published_covariance_;
}

math::fieldunit<> Odometry::position_uncertainty() const {
    const Matrix covariance_matrix = covariance();
    const double variance = covariance_matrix(0, 0) + covariance_matrix(1, 1);
    return math::fieldunit<>(std::sqrt(std::max(0.0, variance)));
}

math::angle<> Odometry::heading_uncertainty() const {
    const Matrix covariance_matrix = covariance();
    return math::angle<>(
        std::sqrt(std::max(0.0, covariance_matrix(2, 2))));
}

SolveStatus Odometry::last_status() const {
    ScopedLock lock(snapshot_mutex_);
    return published_status_;
}

}  // namespace localization
