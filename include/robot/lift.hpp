#pragma once

#include <atomic>
#include <cstdint>

#include "hardware/motor.hpp"

#include <vector>

namespace robot {

/**
 * Lift controlled as a group of motors.
 *
 * The supplied motor group is a non-owning reference and must outlive this
 * component.
 */
class Lift {
 public:
  std::vector<double> initial_positions_;
  explicit Lift(hardware::MotorGroup& motors);

  /** Raise the lift, stopping each motor at its maximum position. */
  void up(double speed = 127.0);

  /** Alias for up(). */
  void raise(double speed = 127.0);

  /** Lower the lift, stopping each motor at its starting position. */
  void down(double speed = 127.0);

  /** Raise the lift to its maximum position, 4750 degrees above its start. */
  void upf(double speed = 127.0, std::uint32_t timeout_ms = 10000,
           std::uint32_t stall_timeout_ms = 500);

  /** Lower the lift to its starting position. */
  void downf(double speed = 127.0, std::uint32_t timeout_ms = 10000,
             std::uint32_t stall_timeout_ms = 500);

  /**
   * Raise to an absolute encoder position, holding motors at the target.
   * Each motor is stopped independently if stalled; timeout bounds the action.
   * @return true only if all motors reached their targets.
   */
  bool up_to(double pos, double speed = 127, std::uint32_t timeout_ms = 10000,
             std::uint32_t stall_timeout_ms = 500,
             const std::atomic<bool>* cancelled = nullptr);

  /**
   * Lower to an absolute encoder position, holding motors at the target.
   * Each motor is stopped independently if stalled; timeout bounds the action.
   * @return true only if all motors reached their targets.
   */
  bool down_to(double pos, double speed = 127,
               std::uint32_t timeout_ms = 10000,
               std::uint32_t stall_timeout_ms = 500,
               const std::atomic<bool>* cancelled = nullptr);

  /** Log each motor's encoder travel relative to the starting position. */
  void log_lift_change();

  /** Stop the lift using the PROS hold brake mode. */
  void stop();

  /** Returns the current lift position */
  double pos();

  /** Return lift travel relative to its encoder position at construction. */
  double position_from_start() const;

 private:
  hardware::MotorGroup& motors_;
  std::atomic_flag command_lock_ = ATOMIC_FLAG_INIT;
  std::uint32_t command_generation_ = 0;
};

}  // namespace robot
