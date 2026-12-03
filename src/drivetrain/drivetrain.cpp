#include "drivetrain/drivetrain.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "mathlib/control/aabc.hpp"
#include "gui/log.hpp"
#include "lemlib/pid.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "pros/motors.h"

namespace drive {

namespace {

const double kMinimumTurnCommand = 40.0;

DrivePower tank_rotation_for_heading_command(double command,
                                             double max_speed) {
  // Heading errors are counterclockwise-positive; positive tank rotation
  // commands turn clockwise with the existing drivetrain mixer.
  return DrivePower(
      math::clamp(-command, -max_speed, max_speed));
}

}  // namespace

Drivetrain::Drivetrain(localization::Odometry& odometry,
                       hardware::MotorGroup& left_motors,
                       hardware::MotorGroup& right_motors, DriveMode mode)
    : odometry_(odometry),
      left_motors_(left_motors),
      right_motors_(right_motors),
      mode_(mode) {}

Drivetrain::Drivetrain(localization::Odometry& odometry,
                       hardware::MotorGroup& left_motors,
                       hardware::MotorGroup& right_motors,
                       lemlib::Chassis& lemlib_chassis, DriveMode mode)
    : Drivetrain(odometry, left_motors, right_motors, mode) {
  lemlib_chassis_ = &lemlib_chassis;
}

bool Drivetrain::prepare_lemlib() {
  if (lemlib_chassis_ == nullptr) {
    debug::log::error(
        "LemLib motion requested without a configured LemLib chassis.");
    stop(pros::E_MOTOR_BRAKE_BRAKE);
    return false;
  }

  const math::Point position = odometry_.position();
  const double heading = odometry_.heading();
  const double lemlib_heading_degrees =
      90.0 - heading * 180.0 / math::PI;
  char message[debug::log::MAX_TEXT + 1];
  std::snprintf(message, sizeof(message),
                "[LemLib] sync pose=(%.2f,%.2f,%.1f deg)",
                position.x.get_value(), position.y.get_value(),
                lemlib_heading_degrees);
  debug::log::print(message);
  lemlib_chassis_->setPose(
      lemlib::Pose(static_cast<float>(position.x.get_value()),
                   static_cast<float>(position.y.get_value()),
                   static_cast<float>(lemlib_heading_degrees)));
  return true;
}

void Drivetrain::drive(DrivePower forward, DrivePower rotation, double dt) {
  if (mode_ == DriveMode::TANK) {
    drive_tank(forward, rotation, dt);
  } else {
    // Forward plus rotation maps onto the major and rotation axes of the
    // three-axis drive. Calling the three-argument overload here would
    // recurse into itself forever.
    drive(forward, 0.0, rotation, dt);
  }
}

void Drivetrain::drive(DrivePower major, DrivePower minor,
                       DrivePower rotation, double dt) {
  if (mode_ == DriveMode::TANK) {
    debug::log::panic("Three-axis drive requested for tank drivetrain");
    return;
  }
  (void)major;
  (void)minor;
  (void)rotation;
  (void)dt;
}

void Drivetrain::drive_tank(DrivePower forward, DrivePower rotation,
                            double dt) {
  double left = forward.get_value() + rotation.get_value();
  double right = forward.get_value() - rotation.get_value();
  const double max_output = std::max(std::fabs(left), std::fabs(right));
  if (max_output > 127.0) {
    const double scale = 127.0 / max_output;
    left *= scale;
    right *= scale;
  }

  left_motors_.spin(left);
  right_motors_.spin(right);
  prev_left = left;
  prev_right = right;
}

void Drivetrain::move_to_pose(localization::Pose pose, double dlead,
                              math::fieldunit<> dtol, math::angle<> htol,
                              math::fieldunit<> close_dist, int timeout,
                              int stall_timeout, DrivePower max_speed,
                              bool backwards, DrivePower speed_override) {
  const double theta = pose.heading;
  const math::Point target = pose.position;
  const double travel_direction = backwards ? -1.0 : 1.0;
  const double position_tolerance = dtol.get_value();
  const double heading_tolerance = htol.get_value();
  const double close_distance = close_dist.get_value();
  const double max_speed_value =
      math::clamp(max_speed.get_value(), 0.0, 127.0);
  const double speed_override_value = speed_override.get_value();
  const std::uint32_t start = pros::millis();
  std::uint32_t last_progress_time = start;
  std::uint32_t last_debug_time = start;
  const math::Point start_position = odometry_.position();
  const double target_distance = start_position.distance_to(target);
  const double path_heading =
      target_distance > 0.0 ? start_position.angle_to(target).get_value()
                            : theta;
  double last_progress_distance = 0.0;
  double last_progress_heading = odometry_.heading();
  double previous_sample_heading = last_progress_heading;
  math::control::PIDController fwdPID(math::control::PIDGains(12, 0, 1), math::control::PIDOptions{});
  constexpr float kTurnKp = 0.6f;
  constexpr float kTurnKi = 0.0f;
  constexpr float kTurnKd = 1.5f;
  constexpr double kTurnVelocityTolerance = 0.05;
  constexpr double kTurnBrakingAcceleration = 4.0;
  lemlib::PID rotPID(kTurnKp, kTurnKi, kTurnKd);
  rotPID.reset();

  double fwd_err;
  double rot_err;
  double fwd_pwr = 1;
  double rot_pwr;
  bool settled = false;
  double prev_time = start;
  double dt;
  double curr_heading;
  double h;
  bool stalled = false;
  bool wrong_direction = false;

  while (!settled && timeout > 0 &&
         pros::millis() - start < static_cast<std::uint32_t>(timeout)) {
    const math::Point curr_pos = odometry_.position();
    curr_heading = odometry_.heading();
    h = curr_pos.distance_to(target);
    dt = pros::millis() - prev_time;
    const double dt_seconds = dt / 1000.0;
    double angular_velocity = 0.0;
    if (dt_seconds > 0.0) {
      angular_velocity =
          math::angle_error(curr_heading, previous_sample_heading) /
          dt_seconds;
    }
    const math::Point displacement = curr_pos - start_position;
    const double travelled =
        displacement.x * std::cos(path_heading) +
        displacement.y * std::sin(path_heading);
    fwd_err = target_distance - travelled;
    if (target_distance > 0.0 &&
        travelled < -std::max(position_tolerance, 0.5)) {
      wrong_direction = true;
      break;
    }

    if (h > close_distance) {
      const math::Point carrot =
          target - math::Point(travel_direction * h * std::cos(theta) * dlead,
                               travel_direction * h * std::sin(theta) * dlead);

      const double carrot_theta = curr_pos.angle_to(carrot);
      rot_err = math::angle_error(
          carrot_theta + (backwards ? math::PI : 0.0), curr_heading);

      fwd_pwr = fwdPID.update(fwd_err, dt / 1000);
    } else {
      const double target_angle = curr_pos.angle_to(target);
      const bool position_settled = h < position_tolerance;
      const double heading_target =
          position_settled
              ? theta
              : target_angle + (backwards ? math::PI : 0.0);
      rot_err = math::angle_error(heading_target, curr_heading);

      fwd_pwr = position_settled
                    ? 0.0
                    : fwdPID.update(fwd_err, dt / 1000).get_value();
    }

    const double error_degrees = rot_err * 180.0 / math::PI;
    double rotation_command_value = rotPID.update(error_degrees);
    const double stopping_angle =
        angular_velocity * angular_velocity /
        (2.0 * kTurnBrakingAcceleration);
    if (std::fabs(rot_err) >
            heading_tolerance + stopping_angle &&
        std::fabs(angular_velocity) < 0.2 &&
        rotation_command_value * error_degrees > 0.0) {
      const double minimum_command =
          std::min(max_speed_value, kMinimumTurnCommand);
      if (std::fabs(rotation_command_value) < minimum_command) {
        rotation_command_value =
            std::copysign(minimum_command, error_degrees);
      }
    }
    rot_pwr =
        tank_rotation_for_heading_command(rotation_command_value,
                                          max_speed_value)
            .get_value();

    if (speed_override_value >= 0.0 && h >= position_tolerance) {
      fwd_pwr = std::copysign(
          math::clamp(speed_override_value, 0.0, max_speed_value), fwd_err);
    }
    if (std::fabs(rot_err) > math::PI / 2.0) {
      fwd_pwr = 0.0;
    }
    fwd_pwr =
        travel_direction *
        math::clamp(fwd_pwr, -max_speed_value, max_speed_value);

    const std::uint32_t log_time = pros::millis();
    if (log_time - last_debug_time >= 250) {
      char message[debug::log::MAX_TEXT + 1];
      std::snprintf(
          message, sizeof(message),
          "[Boomerang] pos=(%.1f,%.1f) target=(%.1f,%.1f) dist=%.1f "
          "heading=%.2f target=%.2f fwd_err=%.1f rot_err=%.2f "
          "cmd=(%.0f,%.0f) %s",
          curr_pos.x.get_value(), curr_pos.y.get_value(),
          target.x.get_value(), target.y.get_value(), h, curr_heading, theta,
          fwd_err, rot_err, fwd_pwr, rot_pwr,
          h > close_distance ? "carrot" : "approach");
      debug::log::print(message);
      last_debug_time = log_time;
    }

    drive_tank(fwd_pwr, rot_pwr, dt);
    if (curr_pos.distance_to(target) < position_tolerance &&
        std::fabs(math::angle_error(theta, curr_heading)) <
            heading_tolerance &&
        std::fabs(angular_velocity) <= kTurnVelocityTolerance) {
      settled = true;
    }

    if (!settled) {
      const bool position_progress =
          std::fabs(travelled - last_progress_distance) >= 0.1;
      const bool heading_progress =
          std::fabs(math::angle_error(curr_heading, last_progress_heading)) >=
          0.02;
      const std::uint32_t now = pros::millis();
      if (position_progress || heading_progress) {
        last_progress_distance = travelled;
        last_progress_heading = curr_heading;
        last_progress_time = now;
      } else if (now - last_progress_time >=
                 static_cast<std::uint32_t>(std::max(stall_timeout, 0))) {
        stalled = true;
        break;
      }
    }

    prev_time = pros::millis();
    previous_sample_heading = curr_heading;
    pros::delay(10);
  }
  const math::Point final_position = odometry_.position();
  const double final_distance = final_position.distance_to(target);
  const double final_heading_error =
      math::angle_error(theta, odometry_.heading());
  char result[debug::log::MAX_TEXT + 1];
  const char* status = settled
                           ? "reached"
                           : wrong_direction
                                 ? "moving in the wrong direction"
                                 : stalled ? "stalled" : "timed out";
  std::snprintf(result, sizeof(result),
                "[Boomerang] %s after %lu ms: pos=(%.1f,%.1f) "
                "target=(%.1f,%.1f) dist=%.1f heading_err=%.2f",
                status,
                static_cast<unsigned long>(pros::millis() - start),
                final_position.x.get_value(), final_position.y.get_value(),
                target.x.get_value(), target.y.get_value(), final_distance,
                final_heading_error);
  if (settled) {
    debug::log::print(result);
  } else {
    debug::log::warn(result);
  }
  stop(pros::E_MOTOR_BRAKE_BRAKE);
}

void Drivetrain::lemlib_move_to_pose(
    localization::Pose pose, int timeout, DrivePower max_speed, double lead,
    math::fieldunit<> position_tolerance, bool backwards,
    DrivePower speed_override) {
  const double max_speed_value =
      math::clamp(std::fabs(max_speed.get_value()), 0.0, 127.0);
  if (timeout <= 0 || max_speed_value <= 0.0) {
    debug::log::warn(
        "LemLib pose move stopped: timeout and speed must be positive.");
    stop(pros::E_MOTOR_BRAKE_BRAKE);
    return;
  }
  if (!prepare_lemlib()) return;

  lemlib::MoveToPoseParams params;
  params.forwards = !backwards;
  params.lead = static_cast<float>(math::clamp(lead, 0.0, 1.0));
  params.maxSpeed = static_cast<float>(max_speed_value);
  params.minSpeed = speed_override.get_value() >= 0.0
                        ? static_cast<float>(math::clamp(
                              speed_override.get_value(), 0.0,
                              max_speed_value))
                        : 1.0f;
  params.earlyExitRange = static_cast<float>(
      std::max(0.0, position_tolerance.get_value()));

  const double heading_degrees =
      90.0 - pose.heading * 180.0 / math::PI;
  lemlib_chassis_->moveToPose(
      static_cast<float>(pose.position.x.get_value()),
      static_cast<float>(pose.position.y.get_value()),
      static_cast<float>(heading_degrees), timeout, params, false);
  const lemlib::Pose final_pose = lemlib_chassis_->getPose();
  const double position_error =
      std::hypot(final_pose.x - pose.position.x.get_value(),
                 final_pose.y - pose.position.y.get_value());
  char message[debug::log::MAX_TEXT + 1];
  std::snprintf(message, sizeof(message),
                "[LemLib] moveToPose finished target=(%.1f,%.1f,%.1f) "
                "pose=(%.1f,%.1f,%.1f) error=%.2f in",
                pose.position.x.get_value(), pose.position.y.get_value(),
                heading_degrees, final_pose.x, final_pose.y,
                final_pose.theta, position_error);
  if (position_error > std::max(0.0, position_tolerance.get_value()) + 0.1) {
    debug::log::warn(message);
  } else {
    debug::log::print(message);
  }
  stop(pros::E_MOTOR_BRAKE_BRAKE);
}

void Drivetrain::rot_in_place(math::angle<> theta, DrivePower speed,
                              math::angle<> threshold) {
  const double theta_value = theta.get_value();
  const double threshold_value = threshold.get_value();
  const double max_speed =
      math::clamp(std::fabs(speed.get_value()), 0.0, 127.0);
  math::AngularControllerConfig controller_config;
  controller_config.max_velocity = 2.5;
  controller_config.max_acceleration = 4.0;
  controller_config.max_braking_acceleration = 4.0;
  controller_config.position_tolerance = threshold_value;
  controller_config.velocity_tolerance = 0.05;
  controller_config.settling_time = 0.15;
  controller_config.max_command = math::powerunit<>(DrivePower(max_speed));
  math::AngularController controller(controller_config);
  controller.set_target(theta);

  const std::uint32_t start = pros::millis();
  const std::uint32_t timeout = 10000;
  const std::uint32_t stall_timeout = 750;
  std::uint32_t prev_time = start;
  std::uint32_t last_progress_time = start;
  std::uint32_t last_debug_time = start;
  bool stalled = false;
  math::angle<> last_heading = odometry_.heading();
  math::angle<> previous_sample_heading = last_heading;

  while (!controller.is_settled() && max_speed > 0.0 &&
         pros::millis() - start < timeout) {
    const std::uint32_t now = pros::millis();
    const double dt_ms = now - prev_time;
    const double dt_seconds = dt_ms / 1000.0;
    const math::angle<> current_heading = odometry_.heading();
    double angular_velocity = 0.0;
    if (dt_seconds > 0.0) {
      angular_velocity =
          math::angle_error(current_heading, previous_sample_heading) /
          dt_seconds;
    }
    const math::angle<> rot_err = math::angle_error(theta, current_heading);
    const math::powerunit<> controller_command =
        controller.update(current_heading, angular_velocity, dt_seconds);
    if (controller.is_settled()) {
      break;
    }

    double rotation_command_value =
        DrivePower(controller_command).get_value();
    const double stopping_angle =
        angular_velocity * angular_velocity /
        (2.0 * controller_config.max_braking_acceleration);
    if (std::fabs(rot_err.get_value()) >
            threshold_value + stopping_angle &&
        std::fabs(angular_velocity) < 0.2 &&
        rotation_command_value * rot_err.get_value() > 0.0) {
      const double minimum_command =
          std::min(max_speed, kMinimumTurnCommand);
      if (std::fabs(rotation_command_value) < minimum_command) {
        rotation_command_value =
            std::copysign(minimum_command, rot_err.get_value());
      }
    }
    const DrivePower rotation_command =
        tank_rotation_for_heading_command(rotation_command_value, max_speed);
    drive_tank(0, rotation_command, dt_ms);
    if (now - last_debug_time >= 250) {
      char message[debug::log::MAX_TEXT + 1];
      std::snprintf(message, sizeof(message),
                    "[Turn] heading=%.1f target=%.1f error=%.1f "
                    "omega=%.2f command=%.1f",
                    current_heading.get_value() * 180.0 / math::PI,
                    theta_value * 180.0 / math::PI,
                    rot_err.get_value() * 180.0 / math::PI,
                    angular_velocity,
                    rotation_command.get_value());
      debug::log::print(message);
      last_debug_time = now;
    }
    if (std::fabs(math::angle_error(current_heading, last_heading)) >= 0.02) {
      last_heading = current_heading;
      last_progress_time = now;
    } else if (now - last_progress_time >= stall_timeout) {
      stalled = true;
      break;
    }
    prev_time = now;
    previous_sample_heading = current_heading;
    pros::delay(10);
  }
  if (!controller.is_settled() && max_speed == 0.0) {
    debug::log::warn("Drivetrain turn stopped: speed is zero.");
  } else if (stalled) {
    debug::log::warn("Drivetrain turn stopped: no odometry progress.");
  } else if (!controller.is_settled() &&
             pros::millis() - start >= timeout) {
    debug::log::warn("Drivetrain turn timed out.");
  }
  stop(pros::E_MOTOR_BRAKE_BRAKE);
}

void Drivetrain::lemlib_rot_in_place(math::angle<> theta, DrivePower speed,
                                     math::angle<> threshold) {
  const double theta_value = theta.get_value();
  const double threshold_value = threshold.get_value();
  const double max_speed =
      math::clamp(std::fabs(speed.get_value()), 0.0, 127.0);
  constexpr float kTurnKp = 1.5f;
  constexpr float kTurnKi = 0.0f;
  constexpr float kTurnKd = 15.0f;
  constexpr double kTurnMinimumCommand = 20.0;
  constexpr double kTurnBrakingVelocityGain = 5.0;
  constexpr double kTurnVelocityTolerance = 0.05;
  constexpr double kTurnBrakingAcceleration = 2.0;
  lemlib::PID turn_pid(kTurnKp, kTurnKi, kTurnKd);
  turn_pid.reset();

  const std::uint32_t start = pros::millis();
  const std::uint32_t timeout = 10000;
  const std::uint32_t stall_timeout = 750;
  std::uint32_t prev_time = start;
  std::uint32_t last_progress_time = start;
  std::uint32_t last_debug_time = start;
  bool stalled = false;
  bool settled = false;
  math::angle<> last_heading = odometry_.heading();
  math::angle<> previous_sample_heading = last_heading;

  while (!settled && max_speed > 0.0 &&
         pros::millis() - start < timeout) {
    const std::uint32_t now = pros::millis();
    const double dt_ms = now - prev_time;
    const double dt_seconds = dt_ms / 1000.0;
    const math::angle<> current_heading = odometry_.heading();
    double angular_velocity = 0.0;
    if (dt_seconds > 0.0) {
      angular_velocity =
          math::angle_error(current_heading, previous_sample_heading) /
          dt_seconds;
    }
    const math::angle<> rot_err = math::angle_error(theta, current_heading);
    const double error_degrees =
        rot_err.get_value() * 180.0 / math::PI;
    if (std::fabs(rot_err.get_value()) <= threshold_value &&
        std::fabs(angular_velocity) <= kTurnVelocityTolerance) {
      settled = true;
      break;
    }

    double rotation_command_value = turn_pid.update(error_degrees);
    const double stopping_angle =
        angular_velocity * angular_velocity /
        (2.0 * kTurnBrakingAcceleration);
    const double remaining_angle =
        std::max(0.0, std::fabs(rot_err.get_value()) - threshold_value);
    if (rot_err.get_value() * angular_velocity > 0.0 &&
        stopping_angle > remaining_angle && stopping_angle > 0.0) {
      const double braking_urgency = math::clamp(
          1.0 - remaining_angle / stopping_angle, 0.0, 1.0);
      const double braking_command = std::copysign(
          std::min(max_speed,
                   kTurnBrakingVelocityGain * std::fabs(angular_velocity)),
          -angular_velocity);
      rotation_command_value +=
          braking_urgency * (braking_command - rotation_command_value);
    }
    if (std::fabs(rot_err.get_value()) >
            threshold_value + stopping_angle &&
        std::fabs(angular_velocity) < 0.2 &&
        rotation_command_value * error_degrees > 0.0) {
      const double minimum_command =
          std::min(max_speed, kTurnMinimumCommand);
      if (std::fabs(rotation_command_value) < minimum_command) {
        rotation_command_value =
            std::copysign(minimum_command, error_degrees);
      }
    }
    const DrivePower rotation_command =
        tank_rotation_for_heading_command(rotation_command_value, max_speed);
    drive_tank(0, rotation_command, dt_ms);
    if (now - last_debug_time >= 250) {
      char message[debug::log::MAX_TEXT + 1];
      std::snprintf(message, sizeof(message),
                    "[Turn] heading=%.1f target=%.1f error=%.1f "
                    "omega=%.2f command=%.1f",
                    current_heading.get_value() * 180.0 / math::PI,
                    theta_value * 180.0 / math::PI,
                    error_degrees,
                    angular_velocity,
                    rotation_command.get_value());
      debug::log::print(message);
      last_debug_time = now;
    }
    if (std::fabs(math::angle_error(current_heading, last_heading)) >= 0.02) {
      last_heading = current_heading;
      last_progress_time = now;
    } else if (now - last_progress_time >= stall_timeout) {
      stalled = true;
      break;
    }
    prev_time = now;
    previous_sample_heading = current_heading;
    pros::delay(10);
  }
  if (!settled && max_speed == 0.0) {
    debug::log::warn("Drivetrain turn stopped: speed is zero.");
  } else if (stalled) {
    debug::log::warn("Drivetrain turn stopped: no odometry progress.");
  } else if (!settled && pros::millis() - start >= timeout) {
    debug::log::warn("Drivetrain turn timed out.");
  }
  stop(pros::E_MOTOR_BRAKE_BRAKE);
}

void Drivetrain::lemlib_turn_to_heading(math::angle<> theta, DrivePower speed,
                                        math::angle<> threshold,
                                        int timeout, bool finish_on_sensor,
                                        int direction) {
  const double max_speed =
      math::clamp(std::fabs(speed.get_value()), 0.0, 127.0);
  const std::uint32_t start = pros::millis();
  if (timeout <= 0 || max_speed <= 0.0) {
    debug::log::warn(
        "LemLib turn stopped: timeout and speed must be positive.");
    stop(pros::E_MOTOR_BRAKE_BRAKE);
    return;
  }
  if (!prepare_lemlib()) return;

  lemlib::TurnToHeadingParams params;
  // A forced way round: LemLib keeps to it until the short-way error changes
  // sign, then finishes the short way.
  if (direction > 0) {
    params.direction = lemlib::AngularDirection::CCW_COUNTERCLOCKWISE;
  } else if (direction < 0) {
    params.direction = lemlib::AngularDirection::CW_CLOCKWISE;
  }
  params.maxSpeed = static_cast<int>(max_speed);
  params.minSpeed = max_speed >= 1.0 ? 1 : 0;
  params.earlyExitRange = static_cast<float>(
      std::max(0.0, threshold.get_value()) * 180.0 / math::PI);
  const double heading_degrees =
      90.0 - theta.get_value() * 180.0 / math::PI;
  char message[debug::log::MAX_TEXT + 1];
  std::snprintf(message, sizeof(message),
                "[LemLib] turn start target=%.1f current=%.1f speed=%.0f",
                heading_degrees, lemlib_chassis_->getPose().theta, max_speed);
  debug::log::print(message);
  lemlib_chassis_->turnToHeading(static_cast<float>(heading_degrees), timeout,
                                 params, false);
  stop(pros::E_MOTOR_BRAKE_BRAKE);

  // LemLib ends the turn as the heading passes inside the threshold, with the
  // robot still turning, or when its own exit timers run out up to 3 degrees
  // away. Finishing on the sensor: the brakes stay on until the robot is at
  // rest, and if it rests outside the threshold it turns toward the target at
  // the lowest command that moves it, until it is well inside. The time is
  // limited, so it cannot hunt back and forth.
  if (finish_on_sensor) {
    constexpr double kFinishCommand = 20.0;       // as kTurnMinimumCommand
    constexpr double kRestDegreesPerSecond = 20.0;
    constexpr std::uint32_t kFinishLimitMs = 300;
    const double tolerance =
        std::max(0.1, static_cast<double>(params.earlyExitRange));
    const std::uint32_t finish_start = pros::millis();
    const std::uint32_t deadline =
        std::min(start + static_cast<std::uint32_t>(timeout),
                 finish_start + kFinishLimitMs);
    double previous_heading = lemlib_chassis_->getPose().theta;
    std::uint32_t previous_time = finish_start;
    double nudge_direction = 0.0;  // +1 clockwise, -1 counterclockwise
    while (true) {
      pros::delay(10);
      const std::uint32_t now = pros::millis();
      const double current_heading = lemlib_chassis_->getPose().theta;
      const double dt_seconds =
          std::max<std::uint32_t>(1, now - previous_time) / 1000.0;
      const double rate =
          std::remainder(current_heading - previous_heading, 360.0) /
          dt_seconds;
      previous_heading = current_heading;
      previous_time = now;
      // Clockwise degrees still to turn.
      const double error =
          std::remainder(heading_degrees - current_heading, 360.0);
      const bool inside = std::fabs(error) <= tolerance;
      const bool at_rest = std::fabs(rate) <= kRestDegreesPerSecond;
      if (nudge_direction != 0.0 &&
          (std::fabs(error) <= tolerance / 2.0 ||
           error * nudge_direction <= 0.0)) {
        nudge_direction = 0.0;
        stop(pros::E_MOTOR_BRAKE_BRAKE);
      }
      if (nudge_direction == 0.0 && at_rest) {
        if (inside) break;
        nudge_direction = error > 0.0 ? 1.0 : -1.0;
      }
      if (now >= deadline) break;
      if (nudge_direction != 0.0) {
        // Positive tank rotation turns clockwise.
        drive_tank(0,
                   DrivePower(nudge_direction *
                              std::min(max_speed, kFinishCommand)),
                   10.0);
      }
    }
    stop(pros::E_MOTOR_BRAKE_BRAKE);
  }

  const double final_heading = lemlib_chassis_->getPose().theta;
  const double heading_error =
      std::fabs(std::remainder(final_heading - heading_degrees, 360.0));
  std::snprintf(message, sizeof(message),
                "[LemLib] turn finished heading=%.1f error=%.1f deg",
                final_heading, heading_error);
  if (heading_error > params.earlyExitRange + 0.1) {
    debug::log::warn(message);
  } else {
    debug::log::print(message);
  }
  stop(pros::E_MOTOR_BRAKE_BRAKE);
}

void Drivetrain::drive_fwd(math::fieldunit<> dist, DrivePower speed,
                           math::fieldunit<> threshold) {
  math::control::PIDController fwdPID(math::control::PIDGains(12, 0, 1), math::control::PIDOptions{});
  const math::Point start_position = odometry_.position();
  const double start_heading = odometry_.heading();
  const double distance = dist.get_value();
  const double distance_threshold = threshold.get_value();
  const double max_speed =
      math::clamp(std::fabs(speed.get_value()), 0.0, 127.0);
  const std::uint32_t start = pros::millis();
  const std::uint32_t timeout = 10000;
  const std::uint32_t stall_timeout = 750;
  std::uint32_t previous_time = start;
  std::uint32_t last_progress_time = start;
  double last_progress_distance = 0.0;
  bool settled = false;
  bool stalled = false;
  bool wrong_direction = false;

  while (!settled && max_speed > 0.0 &&
         pros::millis() - start < timeout) {
    const std::uint32_t now = pros::millis();
    const double dt = now - previous_time;
    const math::Point displacement =
        odometry_.position() - start_position;
    const double travelled =
        displacement.x * std::cos(start_heading) +
        displacement.y * std::sin(start_heading);
    if (distance != 0.0 && travelled * distance < 0.0 &&
        std::fabs(travelled) >
            std::max(distance_threshold, 0.5)) {
      wrong_direction = true;
      break;
    }
    const double error = distance - travelled;
    const double power =
        math::clamp(fwdPID.update(error, dt / 1000), -max_speed, max_speed);

    drive_tank(power, 0.0, dt);
    settled = std::fabs(error) <= distance_threshold;
    if (!settled) {
      if (std::fabs(travelled - last_progress_distance) >= 0.1) {
        last_progress_distance = travelled;
        last_progress_time = now;
      } else if (now - last_progress_time >= stall_timeout) {
        stalled = true;
        break;
      }
    }
    previous_time = now;
    pros::delay(10);
  }

  if (max_speed == 0.0 &&
      std::fabs(distance) > distance_threshold) {
    debug::log::warn("Drivetrain forward move stopped: speed is zero.");
  } else if (wrong_direction) {
    debug::log::warn(
        "Drivetrain forward move stopped: odometry shows opposite travel.");
  } else if (stalled) {
    debug::log::warn("Drivetrain forward move stopped: no odometry progress.");
  } else if (!settled && pros::millis() - start >= timeout) {
    debug::log::warn("Drivetrain forward move timed out.");
  }
  stop(pros::E_MOTOR_BRAKE_BRAKE);
}

void Drivetrain::lemlib_drive_fwd(math::fieldunit<> dist, DrivePower speed,
                                  math::fieldunit<> threshold, int timeout) {
  const double distance = dist.get_value();
  const double tolerance = std::max(0.0, threshold.get_value());
  const double max_speed =
      math::clamp(std::fabs(speed.get_value()), 0.0, 127.0);
  if (std::fabs(distance) <= tolerance) {
    stop(pros::E_MOTOR_BRAKE_BRAKE);
    return;
  }
  if (timeout <= 0 || max_speed <= 0.0) {
    debug::log::warn(
        "LemLib forward move stopped: timeout and speed must be positive.");
    stop(pros::E_MOTOR_BRAKE_BRAKE);
    return;
  }
  if (!prepare_lemlib()) return;

  const math::Point start_position = odometry_.position();
  const double heading = odometry_.heading();
  const math::Point target(
      start_position.x.get_value() + distance * std::cos(heading),
      start_position.y.get_value() + distance * std::sin(heading));
  char message[debug::log::MAX_TEXT + 1];
  std::snprintf(
      message, sizeof(message),
      "[LemLib] drive start=(%.1f,%.1f) target=(%.1f,%.1f) "
      "distance=%.1f forwards=%d speed=%.0f",
      start_position.x.get_value(), start_position.y.get_value(),
      target.x.get_value(), target.y.get_value(), distance,
      distance > 0.0 ? 1 : 0, max_speed);
  debug::log::print(message);

  lemlib::MoveToPointParams params;
  params.forwards = distance > 0.0;
  params.maxSpeed = static_cast<float>(max_speed);
  params.minSpeed = 1.0f;
  params.earlyExitRange = static_cast<float>(tolerance);
  lemlib_chassis_->moveToPoint(
      static_cast<float>(target.x.get_value()),
      static_cast<float>(target.y.get_value()), timeout, params, false);
  const lemlib::Pose final_pose = lemlib_chassis_->getPose();
  const double position_error =
      std::hypot(final_pose.x - target.x.get_value(),
                 final_pose.y - target.y.get_value());
  std::snprintf(message, sizeof(message),
                "[LemLib] moveToPoint pose=(%.1f,%.1f,%.1f) error=%.2f in",
                final_pose.x, final_pose.y, final_pose.theta, position_error);
  if (position_error > tolerance + 0.1) {
    debug::log::warn(message);
  } else {
    debug::log::print(message);
  }
  stop(pros::E_MOTOR_BRAKE_BRAKE);
}

void Drivetrain::back_until_stopped(math::fieldunit<> max_distance,
                                    DrivePower speed, int timeout) {
  const double furthest = std::fabs(max_distance.get_value());
  const double command =
      math::clamp(std::fabs(speed.get_value()), 0.0, 127.0);
  if (timeout <= 0 || command <= 0.0 || furthest <= 0.0) {
    debug::log::warn(
        "Back-until-stopped needs a distance, a speed and a time limit.");
    stop(pros::E_MOTOR_BRAKE_BRAKE);
    return;
  }
  // The motor command stays the same all the way, so the robot does not slow
  // down and stop short as a move to a point does near its target.
  constexpr std::uint32_t kStartMs = 150;      // time to get moving
  constexpr int kWindow = 8;                   // 8 samples of 10 ms
  constexpr double kStoppedInches = 0.04;      // less travel than this in 80 ms
  constexpr double kHeadingGain = 2.0;         // motor command per degree
  constexpr double kHeadingLimit = 15.0;

  const math::Point start_position = odometry_.position();
  const math::angle<> start_heading = odometry_.heading();
  const std::uint32_t start = pros::millis();
  double history[kWindow];
  for (int i = 0; i < kWindow; ++i) history[i] = 0.0;
  int sample = 0;
  double travelled = 0.0;
  const char* ended = "time limit";
  while (pros::millis() - start < static_cast<std::uint32_t>(timeout)) {
    travelled = odometry_.position().distance_to(start_position);
    const std::uint32_t elapsed = pros::millis() - start;
    // A bounce back off the Goal is travel too, so it does not count as
    // stopped: the robot keeps pushing until it is at rest against the Goal.
    if (elapsed >= kStartMs && sample >= kWindow &&
        std::fabs(travelled - history[sample % kWindow]) < kStoppedInches) {
      ended = "stopped";
      break;
    }
    if (travelled >= furthest) {
      ended = "nothing stopped it";
      break;
    }
    history[sample % kWindow] = travelled;
    ++sample;
    const double heading_error_degrees =
        math::angle_error(start_heading, odometry_.heading()).get_value() *
        180.0 / math::PI;
    drive_tank(-command,
               tank_rotation_for_heading_command(
                   kHeadingGain * heading_error_degrees, kHeadingLimit),
               10.0);
    pros::delay(10);
  }
  stop(pros::E_MOTOR_BRAKE_BRAKE);
  char message[debug::log::MAX_TEXT + 1];
  std::snprintf(message, sizeof(message),
                "[onto] back %.1f in at %.0f, %lu ms: %s", travelled, command,
                static_cast<unsigned long>(pros::millis() - start), ended);
  if (ended[0] == 's') {
    debug::log::print(message);
  } else {
    debug::log::warn(message);
  }
}

void Drivetrain::drive_to_pt(math::Point pt) {
  const double t_theta = odometry_.position().angle_to(pt);
  const double d_err = odometry_.position().distance_to(pt);

  rot_in_place(t_theta);
  drive_fwd(d_err);

}

void Drivetrain::lemlib_drive_to_pt(math::Point pt, DrivePower speed,
                                    math::fieldunit<> threshold, int timeout,
                                    bool backwards) {
  const double max_speed =
      math::clamp(std::fabs(speed.get_value()), 0.0, 127.0);
  if (timeout <= 0 || max_speed <= 0.0) {
    debug::log::warn(
        "LemLib point move stopped: timeout and speed must be positive.");
    stop(pros::E_MOTOR_BRAKE_BRAKE);
    return;
  }
  if (!prepare_lemlib()) return;

  lemlib::MoveToPointParams params;
  params.forwards = !backwards;
  params.maxSpeed = static_cast<float>(max_speed);
  params.minSpeed = 1.0f;
  params.earlyExitRange = static_cast<float>(
      std::max(0.0, threshold.get_value()));
  lemlib_chassis_->moveToPoint(
      static_cast<float>(pt.x.get_value()),
      static_cast<float>(pt.y.get_value()), timeout, params, false);
  const lemlib::Pose final_pose = lemlib_chassis_->getPose();
  const double position_error =
      std::hypot(final_pose.x - pt.x.get_value(),
                 final_pose.y - pt.y.get_value());
  char message[debug::log::MAX_TEXT + 1];
  std::snprintf(message, sizeof(message),
                "[LemLib] point move target=(%.1f,%.1f) "
                "pose=(%.1f,%.1f,%.1f) error=%.2f in",
                pt.x.get_value(), pt.y.get_value(), final_pose.x,
                final_pose.y, final_pose.theta, position_error);
  if (position_error >
      std::max(0.0, threshold.get_value()) + 0.1) {
    debug::log::warn(message);
  } else {
    debug::log::print(message);
  }
  stop(pros::E_MOTOR_BRAKE_BRAKE);
}

void Drivetrain::stop(pros::motor_brake_mode_e_t brake_mode) {
  left_motors_.stop(brake_mode);
  right_motors_.stop(brake_mode);
}

localization::Odometry& Drivetrain::odometry() {
  return odometry_;
}

}  // namespace drive
