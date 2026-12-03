#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>

#include "hardware/motor.hpp"
#include "hardware/imu.hpp"
#include "localization/tracking_wheel.hpp"

#include "mathlib/mathlib.hpp"
#include "mathlib/abstract/object.hpp"

#include "pros/distance.hpp"
#include "pros/rtos.hpp"

using namespace hardware;

namespace localization {

struct Pose : public math::MathObj<Pose> {
    math::Point position;
    math::angle<> heading;
};

/**
 * @brief Pose estimator selected when an Odometry object is constructed.
 *
 * - KALMAN_FILTER: a linear Kalman filter over [x, y, heading].
 * - MONTE_CARLO_LOCALIZATION: a particle filter over the same state.
 * - GAUSSIAN_MIXTURE_MODEL: a Gaussian mixture over the same state.
 *
 * The enum is intentionally passed to the Odometry constructor so the
 * estimator is chosen at initialization, not in the middle of a match.
 */
enum class LocalizationMode {
    KALMAN_FILTER,
    MONTE_CARLO_LOCALIZATION,
    GAUSSIAN_MIXTURE_MODEL,

    GAUSSIAN_MIXED_MODEL = GAUSSIAN_MIXTURE_MODEL
};

/** Human-readable name for a LocalizationMode. */
const char* localization_mode_name(LocalizationMode mode);

/**
 * @brief A distance sensor's port and robot-relative mounting geometry.
 *
 * The offset is measured from the robot center, where local +x is forward
 * and local +y is left. The mounting angle is relative to local +x, with
 * positive angles counterclockwise.
 */
struct DistanceSensorConfig {
    int port = 0;
    math::Point offset = math::Point();
    math::angle<> mounting_angle = 0.0;
};

/**
 * @brief Hardware geometry and estimator tuning for Odometry.
 *
 * Distances are in the same linear unit as the wheel radius and the field
 * coordinates (the rest of BatLib uses inches). Angles are radians.
 *
 * The sigma values are standard deviations:
 * - encoder_distance_sigma is per unit of travel.
 * - encoder_heading_sigma is per radian of heading change.
 * - tracking_wheel_sigma is in inches and imu_heading_sigma is in radians,
 *   both per update; distance_sensor_sigma is in inches.
 * - initial_position_sigma is in inches and initial_heading_sigma is in
 *   radians.
 */
struct OdometryConfig {
    /** Radius of the drivetrain wheels. */
    math::fieldunit<> wheel_radius = 1.375;
    /** Distance between the left and right wheel contact patches. */
    math::fieldunit<> wheel_base = 10.5;
    /** Heading assigned to the starting pose. */
    math::angle<> start_heading = 0.0;

    /** Encoder distance noise, as a fraction of distance traveled. */
    double encoder_distance_sigma = 0.03;
    /** Encoder heading noise, as a fraction of heading change. */
    double encoder_heading_sigma = 0.03;
    /** Tracking-wheel distance noise per update. */
    math::fieldunit<> tracking_wheel_sigma = 0.02;
    /** IMU heading noise per update. */
    math::angle<> imu_heading_sigma = 0.01;
    /** Distance-sensor range noise, in inches. */
    math::fieldunit<> distance_sensor_sigma = 1.0;

    /** Enable distance-sensor readings in calibration and pose corrections. */
    bool use_distance_sensors = false;
    /** Range sensors mounted along robot-local +x, -x, +y, and -y axes. */
    std::array<DistanceSensorConfig, 4> distance_sensors{};
    /**
     * Learn each sensor's robot-relative x/y offset from encoder/IMU odometry
     * before using distance sensors for pose corrections.
     */
    bool calibrate_distance_sensor_offsets = false;

    /** Standard deviation of the starting x/y estimate. */
    math::fieldunit<> initial_position_sigma = 0.05;
    /** Standard deviation of the starting heading estimate. */
    math::angle<> initial_heading_sigma = 0.01;

    /** Extra motion noise used by the particle filter. */
    double particle_motion_noise_scale = 2.0;

    /** Number of particles used by Monte Carlo Localization. */
    std::size_t particle_count = 500;
    /** Number of initial Gaussian components used by the GMM. */
    std::size_t gmm_initial_components = 1;
    /** Maximum number of components kept by the GMM. */
    std::size_t gmm_max_components = 4;

    /** Seed for the particle filter's random source. */
    unsigned int random_seed = 0x5EEDu;
};

/**
 * @brief Differential-drive pose estimator using wheel encoders and an IMU.
 *
 * The motor groups, IMU, and optional tracking wheel are non-owning references
 * and must outlive the Odometry object. Distance sensors are created from the
 * configured ports and owned by Odometry. The tracking wheel is optional;
 * pass a pointer (or nullptr) to select the encoder-only mode, or use one of
 * the reference overloads.
 *
 * The estimator fuses:
 * - drivetrain encoder travel (forward motion and heading prediction),
 * - an optional tracking wheel (forward-distance measurement),
 * - the IMU heading (absolute heading measurement), and
 * - optional distance sensors (range measurements to field boundaries).
 *
 * The selected LocalizationMode decides how those measurements are combined.
 * Call update() periodically from the odometry task. The first call primes
 * the sensor baselines and initializes the selected filter; later calls
 * predict and correct the pose.
 *
 * Thread safety: update(), the reset methods, and set_localization_mode() are
 * serialized by an internal state mutex, so they may be called from different
 * tasks without corrupting the filter. Pose and covariance reads use a
 * separate published snapshot protected by a short-lived mutex, so a GUI task
 * never waits for a filter update to finish and always sees a consistent
 * pose. Use try_pose() when the caller must not block at all. Do not call any
 * of these methods from an ISR.
 *
 * Positions are reported in field coordinates, whose origin is the center of
 * the field (see localization/field_config.hpp). The estimator starts at the
 * robot's starting pose, (start_pos, config.start_heading), unless a different
 * starting pose is supplied.
 */
class Odometry {
 public:
    /**
     * @brief Construct with an optional tracking wheel and an explicit mode.
     *
     * @param tracking_wheel_ Tracking wheel, or nullptr for encoder-only.
     * @param mode Estimator selected at initialization.
     * @param start_pos Starting field position.
     * @param config Geometry and noise tuning.
     */
    Odometry(MotorGroup& left_motors_, MotorGroup& right_motors_,
             InertialSensor& imu_, TrackingWheel* tracking_wheel_,
             LocalizationMode mode = LocalizationMode::KALMAN_FILTER,
             math::Point start_pos = math::Point(),
             OdometryConfig config = OdometryConfig());

    /** @brief Construct without a tracking wheel. */
    Odometry(MotorGroup& left_motors_, MotorGroup& right_motors_,
             InertialSensor& imu_,
             LocalizationMode mode = LocalizationMode::KALMAN_FILTER,
             math::Point start_pos = math::Point(),
             OdometryConfig config = OdometryConfig());

    /** @brief Construct with a tracking wheel reference. */
    Odometry(MotorGroup& left_motors_, MotorGroup& right_motors_,
             InertialSensor& imu_, TrackingWheel& tracking_wheel_,
             LocalizationMode mode = LocalizationMode::KALMAN_FILTER,
             math::Point start_pos = math::Point(),
             OdometryConfig config = OdometryConfig());

    /** @brief Backwards-compatible constructor using a Point start pose. */
    Odometry(MotorGroup& left_motors_, MotorGroup& right_motors_,
             InertialSensor& imu_, TrackingWheel& tracking_wheel_,
             math::Point start_pos);

    /** @brief Backwards-compatible constructor using x/y start coordinates. */
    Odometry(MotorGroup& left_motors_, MotorGroup& right_motors_,
             InertialSensor& imu_, TrackingWheel& tracking_wheel_,
             math::fieldunit<> start_pos_x, math::fieldunit<> start_pos_y);

    /** Current field position. */
    math::Point pos() const;

    /** Alias for pos(), matching the debug screen API. */
    math::Point position() const;

    math::linalg::Vector<double> pos_vector() const;

    math::linalg::Vector<double> pose_vector() const;

    /**
     * @brief Current pose with the heading normalized to [0, 2*pi).
     *
     * Blocks only while another task is publishing a snapshot, never for the
     * duration of a filter update.
     */
    Pose pose() const;

    /**
     * @brief Copy the latest pose without waiting for a filter update.
     *
     * x, y, and heading come from one published snapshot, so the result is
     * internally consistent. Safe to call from an LVGL timer or any other
     * latency-sensitive task.
     *
     * @param out Receives the pose when the snapshot was read.
     * @param timeout_ms Maximum wait in milliseconds; zero polls once.
     * @return true when out was filled, false if the snapshot was busy.
     */
    bool try_pose(Pose& out, std::uint32_t timeout_ms = 0) const;

    /** Current heading, normalized to [0, 2*pi). */
    math::angle<> heading() const;

    /**
     * @brief Read the sensors, predict the motion, and apply corrections.
     *
     * The first call after construction (or reset_sensors()) only records the
     * sensor baselines and initializes the selected filter.
     */
    void update();

    /** Reset the position to the field origin, keeping the heading. */
    void reset_pos();

    /** Reset the position to a field point, keeping the heading. */
    void reset_pos(math::Point new_pos);

    /** Reset the position to x/y field coordinates, keeping the heading. */
    void reset_pos(math::fieldunit<> new_x, math::fieldunit<> new_y);

    /** Reset the full pose and reinitialize the selected filter. */
    void reset_pose(const Pose& new_pose);

    /** Reset the full pose and reinitialize the selected filter. */
    void reset_pose(math::fieldunit<> new_x, math::fieldunit<> new_y,
                    math::angle<> new_heading);

    /** Reset the heading, keeping the position. */
    void reset_heading(math::angle<> new_heading);

    /** Return to the pose supplied at construction. */
    void reset_to_start();

    /**
     * @brief Forget the sensor baselines.
     *
     * The next update() re-reads every sensor and starts a fresh interval.
     * Useful after resetting an encoder or rotation sensor.
     */
    void reset_sensors();

    /** Estimator currently in use. */
    LocalizationMode localization_mode() const;

    /** Human-readable name of the current estimator. */
    const char* localization_mode_name() const;

    /**
     * @brief Switch estimators at runtime.
     *
     * The new estimator is initialized at the current pose. Prefer choosing
     * the mode in the constructor during normal match code.
     */
    void set_localization_mode(LocalizationMode mode);

    /** Whether the sensor baselines and the selected filter are ready. */
    bool initialized() const;

    /** Whether automatic distance-sensor offset calibration is still active. */
    bool distance_sensor_calibration_active() const;

    /** Whether the configured distance-sensor calibration has completed. */
    bool distance_sensor_calibration_complete() const;

    /** Current robot-relative distance-sensor offsets. */
    std::array<math::Point, 4> distance_sensor_offsets() const;

    /** Full 3x3 [x, y, heading] covariance of the current estimate. */
    math::linalg::Matrix<double> covariance() const;

    /** Root-sum-square position uncertainty from the covariance. */
    math::fieldunit<> position_uncertainty() const;

    /** Heading uncertainty from the covariance. */
    math::angle<> heading_uncertainty() const;

    /** Result of the most recent filter operation. */
    math::solver::SolveStatus last_status() const;

 private:
    MotorGroup& left_motors;
    MotorGroup& right_motors;
    InertialSensor& imu;
    TrackingWheel* tracking_wheel;

    LocalizationMode mode_;
    OdometryConfig config_;
    std::array<std::unique_ptr<pros::Distance>, 4> distance_sensors_;

    math::Point initial_pos_;
    math::angle<> initial_heading_;
    Pose curr_pose_;

    math::filters::KalmanFilter kalman_;
    math::filters::GaussianMixtureFilter gmm_;
    math::random::Rng rng_;
    math::filters::mcl::ParticleFilter particle_filter_;

    bool sensors_initialized_;
    bool filter_initialized_;
    bool imu_available_;
    static constexpr std::size_t kDistanceSensorCalibrationSamples = 20;
    struct DistanceSensorCalibrationState {
        double normal_xx = 0.0;
        double normal_xy = 0.0;
        double normal_yy = 0.0;
        double rhs_x = 0.0;
        double rhs_y = 0.0;
        std::size_t sample_count = 0;
        Pose last_pose{};
        math::Point estimated_offset{};
        bool has_last_pose = false;
        bool ready = false;
    };
    bool distance_sensor_calibration_complete_;
    std::array<DistanceSensorCalibrationState, 4>
        distance_sensor_calibration_states_{};
    double prev_left_position_;
    double prev_right_position_;
    double prev_track_distance_;
    double prev_imu_heading_;
    double imu_heading_continuous_;

    math::solver::SolveStatus last_status_;

    /** Serializes update(), resets, and mode changes. */
    mutable pros::Mutex state_mutex_;
    /** Protects the published snapshot read by other tasks. */
    mutable pros::Mutex snapshot_mutex_;

    Pose published_pose_{};
    math::linalg::Matrix<double> published_covariance_ =
        math::linalg::Matrix<double>::zeros(3, 3);
    LocalizationMode published_mode_ = LocalizationMode::KALMAN_FILTER;
    math::solver::SolveStatus published_status_ =
        math::solver::SolveStatus::Success;
    bool published_initialized_ = false;

    /** Latest filter covariance; written with state_mutex_ held. */
    math::linalg::Matrix<double> last_covariance_ =
        math::linalg::Matrix<double>::zeros(3, 3);

    static math::filters::mcl::ParticleFilterOptions particle_options(
        const OdometryConfig& config);
    static math::filters::GMMOptions gmm_options(const OdometryConfig& config);

    // Called with state_mutex_ held, or from the constructor before the object
    // is shared with any other task.
    void initialize_filters();
    math::solver::SolveStatus predict_kalman(double forward, double heading);
    math::solver::SolveStatus predict_gmm(double forward, double heading);
    math::solver::SolveStatus predict_mcl(double forward, double heading);
    math::solver::SolveStatus correct_track(double track_forward,
                                            const Pose& previous_pose,
                                            double heading_delta);
    math::solver::SolveStatus correct_heading(double measured_heading);
    math::solver::SolveStatus correct_distance_sensors(
        const std::array<double, 4>& readings);
    void collect_distance_sensor_calibration(
        const std::array<double, 4>& readings);
    math::solver::SolveStatus correct_mcl(double track_forward, bool has_track,
                                          double measured_heading,
                                          bool has_heading,
                                          const std::array<double, 4>&
                                              distance_readings,
                                          const Pose& previous_pose,
                                          double heading_delta);
    bool publish_filter_state();
    math::linalg::Matrix<double> current_covariance() const;
    void publish_snapshot();
    void reset_pose_locked(const Pose& new_pose);
    math::linalg::Matrix<double> process_noise(double forward, double heading,
                                               double scale) const;
    Pose dead_reckon(const Pose& from, double forward, double heading) const;
};

}  // namespace localization

// Pose conversion to Vector

template <>
struct math::conversion<localization::Pose, math::linalg::Vector<double>> {
    static math::linalg::Vector<double> convert(
        const localization::Pose& pose) {
        return math::linalg::Vector<double>{pose.position.x, pose.position.y,
                                            pose.heading};
    }
};
