#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "mathlib/mathlib.hpp"

#include "main.h"

namespace hardware {

/** Physical side assignment for a motor used by a differential drivetrain. */
enum class MotorSide {
  LEFT,
  RIGHT,
  NONE
};

/** Command interpretation used when setting a motor's speed. */
enum class MotorMode {
  VOLTAGE,
  VELOCITY
};

/**
 * @brief Owns a PROS motor and provides motor commands.
 *
 * The motor port follows PROS conventions: a negative port reverses the motor.
 */
class Motor {
 public:
  /**
   * @param port PROS motor port, optionally negative to reverse the motor.
   * @param side Physical side for drivetrain grouping.
   * @param name Optional diagnostic name.
   */
  explicit Motor(int port,
    pros::motor_gearset_e_t gearset = pros::E_MOTOR_GEARSET_INVALID,
    MotorSide side = MotorSide::NONE,
    const std::string& name = std::string());

  explicit Motor(int port,
    pros::v5::MotorGears gearset,
    MotorSide side = MotorSide::NONE,
    const std::string& name = std::string());

  /** Assign the physical side of this motor. */
  void set_side(MotorSide side);

  /**
   * Set motor output.
   * @param value Voltage command or target velocity, according to mode.
   * @param mode Select voltage or velocity control.
   * @return PROS_SUCCESS or PROS_ERR.
   */
  std::int32_t spin(double value, MotorMode mode = MotorMode::VOLTAGE);

  /** Run at the requested output for the requested number of milliseconds. */
  void spin_for(double value, double milliseconds,
                MotorMode mode = MotorMode::VOLTAGE);

  /**
   * Move by a relative encoder angle, then stop.
   * @param timeout_ms Maximum movement duration before stopping.
   * @param stall_timeout_ms Stop if encoder progress stays below the movement
   *                         threshold for this long.
   * @param cancelled Optional task cancellation flag.
   * @param stop_mode Brake mode used whenever this move stops itself.
   * @return true if the target was reached; false if cancelled, stalled, or
   *         timed out.
   */
  bool spin_degrees(double degrees, double speed = 127.0,
                    std::uint32_t timeout_ms = 5000,
                    std::uint32_t stall_timeout_ms = 500,
                    const std::atomic<bool>* cancelled = nullptr,
                    pros::motor_brake_mode_e_t stop_mode =
                        pros::E_MOTOR_BRAKE_COAST);

  /**
   * Move to an absolute encoder angle, then stop, with movement watchdogs.
   * @param stop_mode Brake mode used whenever this move stops itself.
   * @return true if the target was reached; false if cancelled, stalled, or
   *         timed out.
   */
  bool spin_to_degrees(double degrees, double speed = 127.0,
                       std::uint32_t timeout_ms = 5000,
                       std::uint32_t stall_timeout_ms = 500,
                       const std::atomic<bool>* cancelled = nullptr,
                       pros::motor_brake_mode_e_t stop_mode =
                           pros::E_MOTOR_BRAKE_COAST);

  /**
   * Move to an absolute angle with a trapezoidal motion profile and
   * PID position tracking.
   * @param position_feedback Optional position reader in motor degrees. When
   *                           omitted, the built-in motor encoder is used.
   * @param position_tolerance Error allowed before holding the target.
   * @param minimum_target_correction_command Minimum output near the target.
   * @return true if the target was reached; false if cancelled, stalled,
   *         timed out, or another command took over the motor.
   */
  bool spin_to_degrees_profiled(
      double degrees, double speed = 127.0,
      std::uint32_t timeout_ms = 5000,
      std::uint32_t stall_timeout_ms = 500,
      const std::atomic<bool>* cancelled = nullptr,
      pros::motor_brake_mode_e_t stop_mode = pros::E_MOTOR_BRAKE_COAST,
      const std::function<double()>& position_feedback = {},
      double position_tolerance = 6.0,
      double minimum_target_correction_command = 12.0);

  /** Toggle the PROS motor's reversed setting. */
  void reverse();

  /**
   * Return the cumulative encoder position in degrees, in the motor's command
   * frame.
   *
   * PROS inverts the position it reports for a reversed motor so that it
   * matches the commanded direction. This wrapper undoes that inversion, so
   * every motor reports positions the same way: a positive command always
   * increases the reported position, whether or not the motor is reversed.
   * Differential drivetrains need this, because one bank is usually reversed
   * to mirror the other bank and the two banks would otherwise report
   * opposite signs for the same physical motion.
   */
  double position() const;

  /** Configure the motor to coast before subsequent movement. */
  void start();

  /** Stop the motor using the selected brake mode. */
  void stop(pros::motor_brake_mode_e_t brake_mode =
                pros::E_MOTOR_BRAKE_COAST);

  /** Return the configured side. */
  MotorSide side() const;

  /** Return the optional diagnostic name. */
  const std::string& name() const;

  /** Return the configured PROS port, including its reversal sign. */
  int port() const;

 private:
  friend class MotorGroup;

  void lock_command();
  void unlock_command();
  void stop_if_current(std::uint32_t generation,
                       pros::motor_brake_mode_e_t brake_mode);

  pros::Motor motor_;
  int port_;
  MotorSide side_;
  std::string name_;
  bool reversed_;
  std::atomic_flag command_lock_ = ATOMIC_FLAG_INIT;
  std::uint32_t command_generation_ = 0;
};

/**
 * @brief Non-owning group of motors controlled together.
 *
 * The referenced Motor objects must outlive the group.
 */
class MotorGroup : public pros::MotorGroup {
 public:
  MotorGroup();

  /** Construct a group from non-owning motor pointers. */
  explicit MotorGroup(const std::vector<Motor*>& motors);

  /** Add a non-owning motor reference to the group. */
  void add(Motor& motor);

  /** Return encoder positions, in degrees, in group order. */
  std::vector<double> positions() const;

  /** Return the arithmetic mean encoder position, or zero for an empty group. */
  double average_position() const;

  /** Apply one command to each motor and aggregate PROS errors. */
  std::int32_t spin(double value, MotorMode mode = MotorMode::VOLTAGE);

  /** Run all motors for a duration in milliseconds, then stop. */
  void spin_for(double value, double milliseconds,
                MotorMode mode = MotorMode::VOLTAGE);

  /**
   * Move every motor by the same relative encoder angle.
   * Each motor is monitored independently and yields while moving.
   */
  void spin_degrees(double degrees, double speed = 127.0,
                    std::uint32_t timeout_ms = 5000,
                    std::uint32_t stall_timeout_ms = 500);

  /** Set each motor to coast before subsequent movement. */
  void start();

  /** Stop every motor with the selected brake mode. */
  void stop(pros::motor_brake_mode_e_t brake_mode =
                pros::E_MOTOR_BRAKE_COAST);

  /** Assign the same physical side to each motor in the group. */
  void set_side(MotorSide side);

  /**
   * Return the common side, or MotorSide::NONE for an empty or mixed group.
   */
  MotorSide side() const;

  /** Return the number of referenced motors. */
  std::size_t count() const;

  /** Access a motor by group index. */
  Motor& at(std::size_t index);

  /** Access a motor by group index. */
  const Motor& at(std::size_t index) const;

 private:
  std::vector<Motor*> motors_;
};

}  // namespace hardware
