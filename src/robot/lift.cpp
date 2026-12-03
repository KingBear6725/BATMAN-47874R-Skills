#include "robot/lift.hpp"

#include <algorithm>
#include <cmath>
#include <string>

#include "robot/robot_mode.hpp"
#include "gui/log.hpp"
#include "pros/motors.h"

namespace robot {

namespace {

const double kMaxLiftTravelDegrees = 5000;
const double kPositionProgressThreshold = 0.5;
const double kPositionTolerance = 0.5;

void lock_command(std::atomic_flag& command_lock) {
  while (command_lock.test_and_set(std::memory_order_acquire)) {
    pros::delay(1);
  }
}

void unlock_command(std::atomic_flag& command_lock) {
  command_lock.clear(std::memory_order_release);
}

bool move_to_positions(hardware::MotorGroup& motors,
                       const std::vector<double>& targets, double speed,
                       bool moving_up, std::uint32_t timeout_ms,
                       std::uint32_t stall_timeout_ms,
                       const std::atomic<bool>* cancelled,
                       std::atomic_flag& command_lock,
                       std::uint32_t& command_generation,
                       std::uint32_t generation) {
  if (speed == 0.0) {
    debug::log::warn("Lift movement aborted: speed is zero.");
    lock_command(command_lock);
    if (command_generation == generation) {
      ++command_generation;
      motors.stop(pros::E_MOTOR_BRAKE_HOLD);
    }
    unlock_command(command_lock);
    return false;
  }

  std::vector<double> last_progress_positions = motors.positions();
  std::vector<std::uint32_t> last_progress_times(
      motors.size(), pros::millis());
  std::vector<bool> active(motors.size(), true);
  std::size_t active_count = motors.size();
  const std::uint32_t start_time = pros::millis();
  const double command = moving_up ? std::abs(speed) : -std::abs(speed);
  bool stalled = false;

  while (active_count > 0 &&
         pros::millis() - start_time < timeout_ms) {
    lock_command(command_lock);
    if (command_generation != generation) {
      unlock_command(command_lock);
      return false;
    }
    if (cancelled != nullptr && cancelled->load()) {
      ++command_generation;
      motors.stop(pros::E_MOTOR_BRAKE_HOLD);
      unlock_command(command_lock);
      return false;
    }

    const std::uint32_t now = pros::millis();
    for (std::size_t i = 0; i < motors.size(); ++i) {
      if (!active[i]) {
        continue;
      }

      hardware::Motor& motor = motors.at(i);
      const double current_position = motor.position();
      const bool reached_target =
          moving_up ? current_position >= targets[i] - kPositionTolerance
                    : current_position <= targets[i] + kPositionTolerance;
      if (reached_target) {
        motor.stop(pros::E_MOTOR_BRAKE_HOLD);
        active[i] = false;
        --active_count;
        continue;
      }

      if (std::fabs(current_position - last_progress_positions[i]) >=
          kPositionProgressThreshold) {
        last_progress_positions[i] = current_position;
        last_progress_times[i] = now;
      } else if (now - last_progress_times[i] >= stall_timeout_ms) {
        const std::string label =
            motor.name().empty() ? "motor " + std::to_string(i) : motor.name();
        debug::log::warn("Lift stopped " + label +
                         ": no encoder progress.");
        motor.stop(pros::E_MOTOR_BRAKE_HOLD);
        active[i] = false;
        --active_count;
        stalled = true;
        continue;
      }

      motor.start();
      motor.spin(command);
    }

    unlock_command(command_lock);
    if (active_count > 0) {
      pros::delay(10);
    }
  }

  if (active_count > 0) {
    bool still_owner = false;
    lock_command(command_lock);
    if (command_generation == generation) {
      ++command_generation;
      still_owner = true;
      debug::log::warn("Lift movement timed out; stopping remaining motors.");
    }
    for (std::size_t i = 0; i < motors.size(); ++i) {
      if (still_owner && active[i]) {
        motors.at(i).stop(pros::E_MOTOR_BRAKE_HOLD);
      }
    }
    unlock_command(command_lock);
    return false;
  }
  return !stalled;
}

}  // namespace

Lift::Lift(hardware::MotorGroup& motors)
    : motors_(motors), initial_positions_(motors.positions()) {}

void Lift::up(double speed) {
  lock_command(command_lock_);
  ++command_generation_;
#if ACTIVE_ROBOT == 1
  const double command = std::abs(speed);
#else
  const double command = std::abs(speed - 27);
#endif
  for (std::size_t i = 0; i < motors_.size(); ++i) {
    hardware::Motor& motor = motors_.at(i);
    const double max_position =
        initial_positions_[i] + kMaxLiftTravelDegrees;
    if (motor.position() < max_position) {
      motor.start();
      motor.spin(command);
    } else {
      motor.stop(pros::E_MOTOR_BRAKE_HOLD);
    }
  }
  unlock_command(command_lock_);
}

void Lift::raise(double speed) { up(speed); }

void Lift::down(double speed) {
  lock_command(command_lock_);
  ++command_generation_;
  const double command = -std::abs(speed);
  for (std::size_t i = 0; i < motors_.size(); ++i) {
    hardware::Motor& motor = motors_.at(i);
    if (motor.position() > initial_positions_[i]) {
      motor.start();
      motor.spin(command);
    } else {
      motor.stop(pros::E_MOTOR_BRAKE_HOLD);
    }
  }
  unlock_command(command_lock_);
}

void Lift::upf(double speed, std::uint32_t timeout_ms,
               std::uint32_t stall_timeout_ms) {
  lock_command(command_lock_);
  const std::uint32_t generation = ++command_generation_;
  unlock_command(command_lock_);
  std::vector<double> targets;
  targets.reserve(motors_.size());
  for (std::size_t i = 0; i < motors_.size(); ++i) {
    targets.push_back(initial_positions_[i] + kMaxLiftTravelDegrees);
  }
  move_to_positions(motors_, targets, speed, true, timeout_ms,
                    stall_timeout_ms, nullptr, command_lock_,
                    command_generation_, generation);
}

void Lift::downf(double speed, std::uint32_t timeout_ms,
                 std::uint32_t stall_timeout_ms) {
  lock_command(command_lock_);
  const std::uint32_t generation = ++command_generation_;
  unlock_command(command_lock_);
  move_to_positions(motors_, initial_positions_, speed, false, timeout_ms,
                    stall_timeout_ms, nullptr, command_lock_,
                    command_generation_, generation);
}

bool Lift::up_to(double pos, double speed, std::uint32_t timeout_ms,
                 std::uint32_t stall_timeout_ms,
                 const std::atomic<bool>* cancelled) {
  lock_command(command_lock_);
  const std::uint32_t generation = ++command_generation_;
  unlock_command(command_lock_);
  std::vector<double> targets;
  targets.reserve(motors_.size());
  for (std::size_t i = 0; i < motors_.size(); ++i) {
    targets.push_back(
        std::min(pos, initial_positions_[i] + kMaxLiftTravelDegrees));
  }
  const bool reached_target =
      move_to_positions(motors_, targets, speed, true, timeout_ms,
                        stall_timeout_ms, cancelled, command_lock_,
                        command_generation_, generation);
  log_lift_change();
  return reached_target;
}

bool Lift::down_to(double pos, double speed, std::uint32_t timeout_ms,
                   std::uint32_t stall_timeout_ms,
                   const std::atomic<bool>* cancelled) {
  lock_command(command_lock_);
  const std::uint32_t generation = ++command_generation_;
  unlock_command(command_lock_);
  std::vector<double> targets;
  targets.reserve(motors_.size());
  for (std::size_t i = 0; i < motors_.size(); ++i) {
    targets.push_back(std::max(pos, initial_positions_[i]));
  }
  const bool reached_target =
      move_to_positions(motors_, targets, speed, false, timeout_ms,
                        stall_timeout_ms, cancelled, command_lock_,
                        command_generation_, generation);
  log_lift_change();
  return reached_target;
}

void Lift::log_lift_change() {
  std::string message = "Lift encoder change from initial:";
  for (std::size_t i = 0; i < motors_.size(); ++i) {
    const double lift_change =
        motors_.at(i).position() - initial_positions_[i];
    message += " motor " + std::to_string(i) + "=" +
               std::to_string(lift_change);
  }
  debug::log::print(message);
}

void Lift::stop() {
  lock_command(command_lock_);
  ++command_generation_;
  motors_.stop(pros::E_MOTOR_BRAKE_HOLD);
  unlock_command(command_lock_);
}

double Lift::pos() {
  double pos = motors_.average_position();
  return pos;
}

double Lift::position_from_start() const {
  if (initial_positions_.empty()) {
    return 0.0;
  }

  double initial_position_total = 0.0;
  for (std::size_t i = 0; i < initial_positions_.size(); ++i) {
    initial_position_total += initial_positions_[i];
  }
  const double average_initial_position =
      initial_position_total / static_cast<double>(initial_positions_.size());
  return motors_.average_position() - average_initial_position;
}

}  // namespace robot
