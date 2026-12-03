#include "robot/claw.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>

#include "gui/log.hpp"
#include "pros/motors.h"
#include "pros/rtos.hpp"

namespace robot {

namespace {

/** Position at or past which the claw counts as open. */
constexpr double kOpenPositionThreshold = 13.5;

// Variances use output-angle degrees squared.
constexpr double kAngleProcessVariance = 0.005;
constexpr double kMotorEncoderVariance = 0.05;
constexpr double kRotationSensorVariance = 0.25;
constexpr double kRotationPositionTolerance = 5.0;

void kalman_update(double measurement, double measurement_variance,
                   double& estimate, double& estimate_variance) {
    const double gain =
        estimate_variance / (estimate_variance + measurement_variance);
    estimate += gain * (measurement - estimate);
    estimate_variance *= 1.0 - gain;
}

}  // namespace

Claw::Claw(int motor_port) : motor_(motor_port) {}

void Claw::open(double speed) {
  motor_.start();
  motor_.spin(speed);
}

void Claw::close(double speed) {
  motor_.start();
  motor_.spin(-speed);
}

void Claw::stop() {
  motor_.stop(pros::E_MOTOR_BRAKE_HOLD);
}

void Claw::openf(double speed, const std::atomic<bool>* cancelled) {
  // Only drive in the opening direction. Re-issuing an absolute target after
  // the claw has passed it would reverse the motor and close the jaws.
  if (motor_.position() >= kOpenPositionThreshold) {
    motor_.stop(pros::E_MOTOR_BRAKE_HOLD);
    return;
  }
  motor_.spin_to_degrees(200, speed, 5000, 500, cancelled,
                         pros::E_MOTOR_BRAKE_HOLD);
}

void Claw::closef(double speed, const std::atomic<bool>* cancelled) {
  // Only drive in the closing direction. Without this guard, a close command
  // issued after the claw has coasted past zero would drive the jaws back
  // open, which is what made the claw oscillate around the closed position.
  if (motor_.position() <= 0.0) {
    motor_.stop(pros::E_MOTOR_BRAKE_HOLD);
    return;
  }
  motor_.spin_to_degrees(0.0, speed, 5000, 500, cancelled,
                         pros::E_MOTOR_BRAKE_HOLD);
}

RollerClaw::RollerClaw(int angle_port, int RollerClaw_port, real gear_ratio,
                       hardware::RotationSensor* angle_sensor)
    : is_up(false),
      angle_motor(angle_port, pros::E_MOTOR_GEARSET_18),
      roller_motor(RollerClaw_port),
      angle_sensor_(angle_sensor),
      rotation_sensor_offset_(0.0),
      rotation_sensor_offset_initialized_(false),
      angle_estimate_(0.0),
      angle_estimate_variance_(kMotorEncoderVariance),
      angle_estimate_initialized_(false),
      rotation_sensor_failure_reported_(false),
      persistent_intake_(false),
      persistent_intake_speed_(100.0),
      active_angle_moves_(0),
      flip_state_(FlipState::IDLE),
      flip_speed_(100.0),
      gear_ratio_(gear_ratio) {}

double RollerClaw::fused_angle_position() {
    if (angle_sensor_ == nullptr) {
        return angle_motor.position() * gear_ratio_;
    }

    while (angle_filter_lock_.test_and_set(std::memory_order_acquire)) {
        pros::delay(1);
    }

    const double encoder_measurement =
        angle_motor.position() * gear_ratio_;
    const double rotation_measurement =
        (angle_sensor_->degrees().get_value() * gear_ratio_).get_value();
    const bool rotation_valid =
        angle_sensor_->valid() && std::isfinite(rotation_measurement);
    if (rotation_valid && !rotation_sensor_offset_initialized_) {
        rotation_sensor_offset_ =
            encoder_measurement - rotation_measurement;
        rotation_sensor_offset_initialized_ = true;
    }

    if (!angle_estimate_initialized_) {
        angle_estimate_ = encoder_measurement;
        angle_estimate_variance_ = kMotorEncoderVariance;
        angle_estimate_initialized_ = true;
    }
    angle_estimate_variance_ += kAngleProcessVariance;
    kalman_update(encoder_measurement, kMotorEncoderVariance,
                  angle_estimate_, angle_estimate_variance_);
    if (rotation_valid && rotation_sensor_offset_initialized_) {
        kalman_update(rotation_measurement + rotation_sensor_offset_,
                      kRotationSensorVariance, angle_estimate_,
                      angle_estimate_variance_);
    }

    const bool report_sensor_failure =
        !rotation_valid && !rotation_sensor_failure_reported_;
    if (report_sensor_failure) {
        rotation_sensor_failure_reported_ = true;
    }
    const double estimate = angle_estimate_;
    angle_filter_lock_.clear(std::memory_order_release);

    if (report_sensor_failure) {
        debug::log::warn(
            "Roller claw rotation sensor read failed; using motor encoder.");
    }
    return estimate;
}

double RollerClaw::rotation_sensor_position() {
    if (angle_sensor_ == nullptr) {
        return std::numeric_limits<double>::quiet_NaN();
    }

    while (angle_filter_lock_.test_and_set(std::memory_order_acquire)) {
        pros::delay(1);
    }
    const double sensor_angle = angle_sensor_->degrees().get_value();
    const bool valid = angle_sensor_->valid() &&
                       std::isfinite(sensor_angle) &&
                       rotation_sensor_offset_initialized_;
    const double position =
        valid ? (sensor_angle * gear_ratio_).get_value() +
                    rotation_sensor_offset_
              : std::numeric_limits<double>::quiet_NaN();
    angle_filter_lock_.clear(std::memory_order_release);
    return position;
}

void RollerClaw::synchronize_angle_position(double position) {
    if (angle_sensor_ == nullptr) {
        return;
    }

    while (angle_filter_lock_.test_and_set(std::memory_order_acquire)) {
        pros::delay(1);
    }
    angle_estimate_ = position;
    angle_estimate_variance_ = kMotorEncoderVariance;
    angle_estimate_initialized_ = true;
    angle_filter_lock_.clear(std::memory_order_release);
}

void RollerClaw::lock_angle_motion() {
    while (angle_motion_lock_.test_and_set(std::memory_order_acquire)) {
        pros::delay(1);
    }
}

void RollerClaw::unlock_angle_motion() {
    angle_motion_lock_.clear(std::memory_order_release);
}

bool RollerClaw::move_to(double angle, double speed, bool is_up_target,
                         const std::atomic<bool>* cancelled) {
    lock_angle_motion();
    flip_state_ = FlipState::IDLE;
    ++active_angle_moves_;
    unlock_angle_motion();

    std::function<double()> position_feedback;
    if (angle_sensor_ != nullptr) {
        fused_angle_position();
        position_feedback = [this]() {
            const double sensor_position = rotation_sensor_position();
            if (std::isfinite(sensor_position)) {
                return (sensor_position / gear_ratio_).get_value();
            }
            return angle_motor.position();
        };
    }

    const double move_speed = std::min(std::abs(speed), 127.0);
    bool reached_target = angle_motor.spin_to_degrees_profiled(
        angle / gear_ratio_, move_speed, 5000, 500, cancelled,
        pros::E_MOTOR_BRAKE_HOLD, position_feedback, 12, 0.0);
    double measured_angle = angle_sensor_ != nullptr
                                ? rotation_sensor_position()
                                : std::numeric_limits<double>::quiet_NaN();
    if (reached_target && std::isfinite(measured_angle)) {
        if (std::fabs(angle - measured_angle) >
                kRotationPositionTolerance) {
            reached_target = false;
        }
    }
    lock_angle_motion();
    --active_angle_moves_;
    unlock_angle_motion();

    if (reached_target) {
        is_up = is_up_target;
    } else {
        if (!std::isfinite(measured_angle)) {
            measured_angle = fused_angle_position();
        }
        synchronize_angle_position(measured_angle);
        char message[debug::log::MAX_TEXT + 1];
        std::snprintf(message, sizeof(message),
                      "Roller claw move incomplete: target=%.1f deg, "
                      "position estimate=%.1f deg, error=%.1f deg.",
                      angle, measured_angle, angle - measured_angle);
        debug::log::warn(message);
    }
    return reached_target;
}

void RollerClaw::up(double speed) {
    move_to(90.0, speed, true, nullptr);
}

bool RollerClaw::up_async(double speed) {
    const pros::task_t task = pros::Task::create(
        [this, speed]() { move_to(90.0, speed, true, nullptr); },
        "Roller claw raise");
    if (task == nullptr) {
        debug::log::error("Failed to start asynchronous roller claw raise.");
        return false;
    }
    return true;
}

bool RollerClaw::up(double speed, const std::atomic<bool>& cancelled) {
    return move_to(90.0, speed, true, &cancelled);
}

bool RollerClaw::spin_to(double speed, double angle) {
    return move_to(angle, speed, angle > 0.0, nullptr);
}

bool RollerClaw::spin_to(double speed, double angle,
                         const std::atomic<bool>& cancelled) {
    return move_to(angle, speed, angle > 0.0, &cancelled);
}

void RollerClaw::upf(double speed) {
    move_to(117.5, speed, true, nullptr);
}

bool RollerClaw::upf(double speed, const std::atomic<bool>& cancelled) {
    return move_to(117.5, speed, true, &cancelled);
}

void RollerClaw::ups(double speed) {
    move_to(15.0, speed, true, nullptr);
}

void RollerClaw::down(double speed) {
    move_to(0.0, speed, false, nullptr);
}

void RollerClaw::stopa() {
    lock_angle_motion();
    flip_state_ = FlipState::IDLE;
    angle_motor.stop(pros::E_MOTOR_BRAKE_HOLD);
    unlock_angle_motion();
}

void RollerClaw::intake(double speed) {
    roller_motor.start();
    roller_motor.spin(std::abs(speed));
}

void RollerClaw::outtake(double speed) {
    roller_motor.start();
    roller_motor.spin(-std::abs(speed));
}

void RollerClaw::intake_for(double speed, std::uint32_t duration_ms) {
    stop_persistent_intake();
    roller_motor.start();
    roller_motor.spin_for(std::abs(speed), duration_ms);
}

void RollerClaw::outtake_for(double speed, std::uint32_t duration_ms) {
    stop_persistent_intake();
    roller_motor.start();
    roller_motor.spin_for(-std::abs(speed), duration_ms);
}

void RollerClaw::stopr() {
    roller_motor.stop();
}

void RollerClaw::start_persistent_intake(double speed) {
    const double command = std::abs(speed);
    if (persistent_intake_ && persistent_intake_speed_ == command) {
        return;
    }
    persistent_intake_speed_ = command;
    persistent_intake_ = true;
    intake(persistent_intake_speed_);
}

void RollerClaw::stop_persistent_intake() {
    persistent_intake_ = false;
    stopr();
}

void RollerClaw::update() {
    if (persistent_intake_) {
        intake(persistent_intake_speed_);
    }

    lock_angle_motion();
    if (active_angle_moves_ > 0) {
        unlock_angle_motion();
        return;
    }

    if (flip_state_ == FlipState::RAISING) {
        angle_motor.start();
        if (fused_angle_position() / gear_ratio_ < 15) {
            angle_motor.spin(std::abs(flip_speed_));
        } else {
            angle_motor.stop(pros::E_MOTOR_BRAKE_HOLD);
            is_up = true;
            flip_state_ = FlipState::LOWERING;
        }
    } else if (flip_state_ == FlipState::LOWERING) {
        angle_motor.start();
        if (fused_angle_position() / gear_ratio_ > 0.0) {
            angle_motor.spin(-std::abs(flip_speed_));
        } else {
            angle_motor.stop(pros::E_MOTOR_BRAKE_HOLD);
            is_up = false;
            flip_state_ = FlipState::IDLE;
        }
    }
    unlock_angle_motion();
}

void RollerClaw::flip_up_then_down(double speed) {
    lock_angle_motion();
    if (active_angle_moves_ > 0) {
        unlock_angle_motion();
        return;
    }
    if (flip_state_ != FlipState::IDLE) {
        unlock_angle_motion();
        return;
    }

    flip_speed_ = std::abs(speed);
    if (flip_speed_ == 0.0) {
        unlock_angle_motion();
        return;
    }
    flip_state_ = FlipState::RAISING;
    unlock_angle_motion();
}


}  // namespace robot
