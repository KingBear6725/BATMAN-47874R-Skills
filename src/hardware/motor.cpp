#include "hardware/motor.hpp"
#include "utils/timer.hpp"
#include "gui/log.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "pros/motors.h"

namespace hardware {

namespace {

const double kPositionProgressThreshold = 0.5;
const double profiledKp = 0.8;
const double profiledKi = 0.0;
const double profiledKd = 0.05;

std::string motor_label(const Motor& motor) {
  return motor.name().empty() ? "unnamed motor" : motor.name();
}

pros::v5::MotorGears to_motor_gears(pros::motor_gearset_e_t gearset) {
  switch (gearset) {
    case pros::E_MOTOR_GEARSET_36:
      return pros::v5::MotorGears::red;
    case pros::E_MOTOR_GEARSET_18:
      return pros::v5::MotorGears::green;
    case pros::E_MOTOR_GEARSET_06:
      return pros::v5::MotorGears::blue;
    default:
      return pros::v5::MotorGears::invalid;
  }
}

}  // namespace

Motor::Motor(int port, pros::motor_gearset_e_t gearset, MotorSide side,
             const std::string& name)
    : Motor(port, to_motor_gears(gearset), side, name) {}

Motor::Motor(int port, pros::v5::MotorGears gearset, MotorSide side,
             const std::string& name)
    : motor_(port, gearset, pros::v5::MotorUnits::degrees),
      port_(port),
      side_(side),
      name_(name),
      reversed_(port < 0) {}

void Motor::set_side(MotorSide side) {
  side_ = side;
}

std::int32_t Motor::spin(double value, MotorMode mode) {
  lock_command();
  ++command_generation_;
  std::int32_t result;
  if (mode == MotorMode::VOLTAGE) {
    result = motor_.move(static_cast<std::int32_t>(value));
  } else {
    result = motor_.move_velocity(static_cast<std::int32_t>(value));
  }
  unlock_command();
  return result;
}

void Motor::spin_for(double value, double milliseconds, MotorMode mode) {
  util::Timer timer;
  while (timer.elapsed() < milliseconds) {
    spin(value, mode);
    pros::delay(10);
  }
  stop();
}

bool Motor::spin_degrees(double degrees, double speed,
                         std::uint32_t timeout_ms,
                         std::uint32_t stall_timeout_ms,
                         const std::atomic<bool>* cancelled,
                         pros::motor_brake_mode_e_t stop_mode) {
  start();
  if (cancelled != nullptr && cancelled->load()) {
    return false;
  }
  lock_command();
  const std::uint32_t generation = ++command_generation_;
  unlock_command();

  if (cancelled != nullptr && cancelled->load()) {
    stop_if_current(generation, stop_mode);
    return false;
  }
  if (degrees == 0.0) {
    stop_if_current(generation, stop_mode);
    return true;
  }
  if (speed == 0.0) {
    debug::log::warn("Encoder move aborted for " + motor_label(*this) +
                     ": speed is zero.");
    stop_if_current(generation, stop_mode);
    return false;
  }

  const double target_position = position() + degrees;
  double last_progress_position = position();
  std::uint32_t start_time = pros::millis();
  std::uint32_t last_progress_time = start_time;
  const double command = degrees > 0.0 ? speed : -speed;

  while (pros::millis() - start_time < timeout_ms) {
    if (cancelled != nullptr && cancelled->load()) {
      char message[debug::log::MAX_TEXT + 1];
      const double current_position = position();
      std::snprintf(message, sizeof(message),
                    "Profiled position move cancelled for %s: target=%.1f, "
                    "position=%.1f, error=%.1f.",
                    motor_label(*this).c_str(), degrees, current_position,
                    degrees - current_position);
      debug::log::warn(message);
      stop_if_current(generation, stop_mode);
      return false;
    }

    lock_command();
    const bool still_owner = command_generation_ == generation;
    unlock_command();
    if (!still_owner) {
      char message[debug::log::MAX_TEXT + 1];
      const double current_position = position();
      std::snprintf(message, sizeof(message),
                    "Profiled position move superseded for %s: target=%.1f, "
                    "position=%.1f, error=%.1f.",
                    motor_label(*this).c_str(), degrees, current_position,
                    degrees - current_position);
      debug::log::warn(message);
      return false;
    }

    const double current_position = position();
    if ((degrees > 0.0 && current_position >= target_position) ||
        (degrees < 0.0 && current_position <= target_position)) {
      stop_if_current(generation, stop_mode);
      return true;
    }

    const std::uint32_t now = pros::millis();
    if (std::fabs(current_position - last_progress_position) >=
        kPositionProgressThreshold) {
      last_progress_position = current_position;
      last_progress_time = now;
    } else if (now - last_progress_time >= stall_timeout_ms) {
      debug::log::warn("Encoder move stopped for " + motor_label(*this) +
                       ": no encoder progress.");
      stop_if_current(generation, stop_mode);
      return false;
    }

    lock_command();
    if (command_generation_ != generation) {
      unlock_command();
      return false;
    }
    motor_.move(static_cast<std::int32_t>(command));
    unlock_command();
    pros::delay(10);
  }

  debug::log::warn("Encoder move timed out for " + motor_label(*this) + ".");
  stop_if_current(generation, stop_mode);
  return false;
}

bool Motor::spin_to_degrees(double degrees, double speed,
                            std::uint32_t timeout_ms,
                            std::uint32_t stall_timeout_ms,
                            const std::atomic<bool>* cancelled,
                            pros::motor_brake_mode_e_t stop_mode) {
  return spin_degrees(degrees - position(), speed, timeout_ms,
                      stall_timeout_ms, cancelled, stop_mode);
}

bool Motor::spin_to_degrees_profiled(
    double degrees, double speed, std::uint32_t timeout_ms,
    std::uint32_t stall_timeout_ms, const std::atomic<bool>* cancelled,
    pros::motor_brake_mode_e_t stop_mode,
    const std::function<double()>& position_feedback,
    double position_tolerance,
    double minimum_target_correction_command) {
  const auto read_position = [this, &position_feedback]() {
    return position_feedback ? position_feedback() : position();
  };
  const double max_command = std::min(std::fabs(speed), 127.0);

  lock_command();
  const std::uint32_t generation = ++command_generation_;
  unlock_command();

  if (max_command == 0.0) {
    debug::log::warn("Profiled position move aborted for " +
                     motor_label(*this) + ": speed is zero.");
    stop_if_current(generation, stop_mode);
    return false;
  }

  const double start_position = read_position();
  double profile_position = start_position;
  double profile_velocity = 0.0;
  const double max_velocity = max_command * 16.0;
  const double max_acceleration = max_velocity * 6.0;
  math::control::PIDOptions pid_options;
  pid_options.derivative_filter_alpha = 0.05;
  pid_options.output_min = -max_command;
  pid_options.output_max = max_command;
  math::control::PIDController pid(
      math::control::PIDGains(profiledKp, profiledKi, profiledKd), pid_options);

  std::uint32_t start_time = pros::millis();
  std::uint32_t previous_time = start_time;
  std::uint32_t last_progress_time = start_time;
  std::uint32_t settled_time = 0;
  double last_progress_position = start_position;
  double last_command = 0.0;
  int last_command_direction = 0;
  unsigned int command_direction_reversals = 0;
  bool holding_target = false;
  constexpr std::uint32_t kSettlingTimeMs = 150;

  while (pros::millis() - start_time < timeout_ms) {
    if (cancelled != nullptr && cancelled->load()) {
      const double current_position = read_position();
      char message[debug::log::MAX_TEXT + 1];
      std::snprintf(message, sizeof(message),
                    "Profiled position move cancelled for %s: target=%.1f, "
                    "position=%.1f, error=%.1f.",
                    motor_label(*this).c_str(), degrees, current_position,
                    degrees - current_position);
      debug::log::warn(message);
      stop_if_current(generation, stop_mode);
      return false;
    }

    lock_command();
    const bool still_owner = command_generation_ == generation;
    unlock_command();
    if (!still_owner) {
      const double current_position = read_position();
      char message[debug::log::MAX_TEXT + 1];
      std::snprintf(message, sizeof(message),
                    "Profiled position move superseded for %s: target=%.1f, "
                    "position=%.1f, error=%.1f.",
                    motor_label(*this).c_str(), degrees, current_position,
                    degrees - current_position);
      debug::log::warn(message);
      return false;
    }

    const std::uint32_t now = pros::millis();
    const double dt = (now - previous_time) / 1000.0;
    if (dt <= 0.0) {
      pros::delay(10);
      continue;
    }

    const double current_position = read_position();
    previous_time = now;

    const double remaining = degrees - profile_position;
    const double direction = remaining > 0.0 ? 1.0 : -1.0;
    const double braking_velocity =
        std::sqrt(2.0 * max_acceleration * std::fabs(remaining));
    const double desired_velocity =
        direction * std::min(max_velocity, braking_velocity);
    const double max_velocity_change = max_acceleration * dt;
    profile_velocity += math::clamp(
                            desired_velocity - profile_velocity,
                            -max_velocity_change, max_velocity_change)
                            .get_value();

    const double next_profile_position =
        profile_position + profile_velocity * dt;
    if ((degrees - profile_position) *
            (degrees - next_profile_position) <=
        0.0) {
      profile_position = degrees;
      profile_velocity = 0.0;
    } else {
      profile_position = next_profile_position;
    }

    const double position_error = profile_position - current_position;
    const double feedforward =
        profile_velocity / max_velocity * max_command;

    const bool within_position_tolerance =
        profile_position == degrees &&
        std::fabs(degrees - current_position) <= position_tolerance;
    if (within_position_tolerance) {
      last_progress_position = current_position;
      last_progress_time = now;
    } else if (std::fabs(current_position - last_progress_position) >=
               kPositionProgressThreshold) {
      last_progress_position = current_position;
      last_progress_time = now;
    } else if (now - last_progress_time >= stall_timeout_ms) {
      char message[debug::log::MAX_TEXT + 1];
      std::snprintf(message, sizeof(message),
                    "Profiled position move stopped for %s: no progress "
                    "(target=%.1f, position=%.1f, error=%.1f).",
                    motor_label(*this).c_str(), degrees, current_position,
                    degrees - current_position);
      debug::log::warn(message);
      stop_if_current(generation, stop_mode);
      return false;
    }

    if (within_position_tolerance && !holding_target) {
      lock_command();
      if (command_generation_ != generation) {
        unlock_command();
        return false;
      }
      motor_.set_brake_mode(stop_mode);
      motor_.brake();
      holding_target = true;
      unlock_command();
    } else if (!within_position_tolerance && holding_target) {
      holding_target = false;
    }

    if (holding_target) {
      if (settled_time == 0) {
        settled_time = now;
      } else if (now - settled_time >= kSettlingTimeMs) {
        stop_if_current(generation, stop_mode);
        return true;
      }
    } else {
      settled_time = 0;
      double command = math::clamp(
                           feedforward +
                               pid.update(position_error, dt).get_value(),
                           -max_command, max_command)
                           .get_value();
      const double target_error = degrees - current_position;
      if (profile_position == degrees &&
          std::fabs(target_error) > position_tolerance &&
          minimum_target_correction_command > 0.0 &&
          command * target_error > 0.0 &&
          std::fabs(command) < minimum_target_correction_command) {
        command = std::copysign(
            std::min(minimum_target_correction_command, max_command),
            target_error);
      }

      const int command_direction =
          command > 5.0 ? 1 : (command < -5.0 ? -1 : 0);
      if (command_direction != 0) {
        if (last_command_direction != 0 &&
            command_direction != last_command_direction) {
          ++command_direction_reversals;
        }
        last_command_direction = command_direction;
      }
      last_command = command;

      lock_command();
      if (command_generation_ != generation) {
        unlock_command();
        return false;
      }
      motor_.move(static_cast<std::int32_t>(command));
      unlock_command();
    }
    pros::delay(10);
  }

  char message[debug::log::MAX_TEXT + 1];
  const double final_position = read_position();
  const double final_encoder_position = position();
  std::snprintf(message, sizeof(message),
                "Profiled position move timed out for %s: target=%.1f, "
                "feedback=%.1f, encoder=%.1f, profile=%.1f, "
                "command=%.1f, reversals=%u, error=%.1f.",
                motor_label(*this).c_str(), degrees, final_position,
                final_encoder_position, profile_position, last_command,
                command_direction_reversals, degrees - final_position);
  debug::log::warn(message);
  stop_if_current(generation, stop_mode);
  return false;
}

void Motor::reverse() {
  lock_command();
  ++command_generation_;
  motor_.set_reversed(!motor_.is_reversed());
  reversed_ = !reversed_;
  unlock_command();
}

double Motor::position() const {
  const double raw = static_cast<double>(motor_.get_position());
  // PROS inverts the position of a reversed motor so that it tracks the
  // commanded direction. Undo that here so every motor reports positions in
  // its own command frame: a positive command always increases the reported
  // position. A drivetrain with one bank reversed needs this, otherwise the
  // two banks report opposite signs for the same physical motion and the
  // forward travel cancels out while the heading delta doubles.
  return raw;
}

void Motor::start() {
  lock_command();
  motor_.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  unlock_command();
}

void Motor::stop(pros::motor_brake_mode_e_t brake_mode) {
  lock_command();
  ++command_generation_;
  motor_.set_brake_mode(brake_mode);
  motor_.brake();
  unlock_command();
}

void Motor::lock_command() {
  while (command_lock_.test_and_set(std::memory_order_acquire)) {
    pros::delay(1);
  }
}

void Motor::unlock_command() {
  command_lock_.clear(std::memory_order_release);
}

void Motor::stop_if_current(std::uint32_t generation,
                            pros::motor_brake_mode_e_t brake_mode) {
  lock_command();
  if (command_generation_ == generation) {
    ++command_generation_;
    motor_.set_brake_mode(brake_mode);
    motor_.brake();
  }
  unlock_command();
}

MotorSide Motor::side() const {
  return side_;
}

const std::string& Motor::name() const {
  return name_;
}

int Motor::port() const {
  return port_;
}


MotorGroup::MotorGroup(const std::vector<Motor*>& motors) 
    : pros::MotorGroup([&]() {
          std::vector<std::int8_t> ports;
          ports.reserve(motors.size());
          for (const auto* m : motors) {
              if (m) ports.push_back(m->port());
          }
          return ports;
      }()), 
      motors_(motors) {}

void MotorGroup::add(Motor& motor) {
  motors_.push_back(&motor);
}

std::vector<double> MotorGroup::positions() const {
  std::vector<double> result;
  result.reserve(motors_.size());
  for (std::size_t i = 0; i < motors_.size(); ++i) {
    result.push_back(motors_[i]->position());
  }
  return result;
}

double MotorGroup::average_position() const {
  if (motors_.empty()) {
    return 0.0;
  }
  double total = 0.0;
  for (std::size_t i = 0; i < motors_.size(); ++i) {
    total += motors_[i]->position();
  }
  return total / static_cast<double>(motors_.size());
}

std::int32_t MotorGroup::spin(double value, MotorMode mode) {
  std::int32_t result = PROS_SUCCESS;
  for (std::size_t i = 0; i < motors_.size(); ++i) {
    if (motors_[i]->spin(value, mode) == PROS_ERR) {
      result = PROS_ERR;
    }
  }
  return result;
}

void MotorGroup::spin_for(double value, double milliseconds, MotorMode mode) {
  util::Timer timer;
  while (timer.elapsed() < milliseconds) {
    spin(value, mode);
    pros::delay(10);
  }
  stop();
}

void MotorGroup::spin_degrees(double degrees, double speed,
                              std::uint32_t timeout_ms,
                              std::uint32_t stall_timeout_ms) {
  if (degrees == 0.0 || speed == 0.0) {
    if (speed == 0.0 && degrees != 0.0) {
      debug::log::warn("Motor group encoder move aborted: speed is zero.");
    }
    stop();
    return;
  }

  const std::size_t count = motors_.size();
  std::vector<double> targets(count);
  std::vector<double> last_progress_positions(count);
  std::vector<std::uint32_t> last_progress_times(
      count, pros::millis());
  std::vector<std::uint32_t> generations(count);
  std::vector<bool> active(count, true);
  const std::uint32_t start_time = pros::millis();
  std::size_t active_count = count;
  for (std::size_t i = 0; i < count; ++i) {
    motors_[i]->lock_command();
    generations[i] = ++motors_[i]->command_generation_;
    motors_[i]->unlock_command();
    last_progress_positions[i] = motors_[i]->position();
    targets[i] = last_progress_positions[i] + degrees;
  }

  while (active_count > 0 &&
         pros::millis() - start_time < timeout_ms) {
    const std::uint32_t now = pros::millis();
    for (std::size_t i = 0; i < count; ++i) {
      if (!active[i]) {
        continue;
      }

      Motor& motor = *motors_[i];
      motor.lock_command();
      const bool still_owner =
          motor.command_generation_ == generations[i];
      motor.unlock_command();
      if (!still_owner) {
        active[i] = false;
        --active_count;
        continue;
      }

      const double current_position = motor.position();
      if ((degrees > 0.0 && current_position >= targets[i]) ||
          (degrees < 0.0 && current_position <= targets[i])) {
        motor.stop_if_current(generations[i], pros::E_MOTOR_BRAKE_COAST);
        active[i] = false;
        --active_count;
        continue;
      }

      if (std::fabs(current_position - last_progress_positions[i]) >=
          kPositionProgressThreshold) {
        last_progress_positions[i] = current_position;
        last_progress_times[i] = now;
      } else if (now - last_progress_times[i] >= stall_timeout_ms) {
        debug::log::warn("Encoder move stopped for " + motor_label(motor) +
                         ": no encoder progress.");
        motor.stop_if_current(generations[i], pros::E_MOTOR_BRAKE_COAST);
        active[i] = false;
        --active_count;
        continue;
      }

      motor.lock_command();
      if (motor.command_generation_ == generations[i]) {
        motor.motor_.move(
            static_cast<std::int32_t>(degrees > 0.0 ? speed : -speed));
      } else {
        active[i] = false;
        --active_count;
      }
      motor.unlock_command();
    }
    if (active_count > 0) {
      pros::delay(10);
    }
  }

  if (active_count > 0) {
    debug::log::warn("Motor group encoder move timed out.");
    for (std::size_t i = 0; i < count; ++i) {
      if (active[i]) {
        motors_[i]->stop_if_current(generations[i],
                                    pros::E_MOTOR_BRAKE_COAST);
      }
    }
  }
}

void MotorGroup::start() {
  for (std::size_t i = 0; i < motors_.size(); ++i) {
    motors_[i]->start();
  }
}

void MotorGroup::stop(pros::motor_brake_mode_e_t brake_mode) {
  for (std::size_t i = 0; i < motors_.size(); ++i) {
    motors_[i]->stop(brake_mode);
  }
}

void MotorGroup::set_side(MotorSide side) {
  for (std::size_t i = 0; i < motors_.size(); ++i) {
    motors_[i]->set_side(side);
  }
}

MotorSide MotorGroup::side() const {
  if (motors_.empty()) {
    return MotorSide::NONE;
  }
  const MotorSide first_side = motors_[0]->side();
  for (std::size_t i = 1; i < motors_.size(); ++i) {
    if (motors_[i]->side() != first_side) {
      return MotorSide::NONE;
    }
  }
  return first_side;
}

std::size_t MotorGroup::count() const {
  return motors_.size();
}

Motor& MotorGroup::at(std::size_t index) {
  return *motors_.at(index);
}

const Motor& MotorGroup::at(std::size_t index) const {
  return *motors_.at(index);
}

}  // namespace hardware
