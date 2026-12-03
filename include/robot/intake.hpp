#pragma once

#include "hardware/motor.hpp"

namespace robot {

/**
 * Which way the Skills run spins the flippers at a Toggle: -1 is the opposite
 * way to a plain toggle(). To go back, change this one number.
 */
inline constexpr int skills_toggle_direction = -1;

/** Single-motor intake with inward, outward, and stop commands. */
class Intake {
 public:
  explicit Intake(int motor_port);

  /** Run the intake inward at the requested motor command. */
  void in(double speed = 127.0);

  /** Run the intake outward at the requested motor command. */
  void out(double speed = 127.0);

  /**
   * Use the intake to spin the toggle flippers a quarter turn.
   * @param direction +1 runs the motor the way this always has (outward);
   *     -1 runs it the other way.
   * @param quarter_turns How many quarter turns, made as one move.
   */
  void toggle(int direction = 1, int quarter_turns = 1);

  /** Stop the intake. */
  void stop();

 private:
  hardware::Motor motor_;
};

}  // namespace robot
