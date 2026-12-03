#pragma once

#include "hardware/motor.hpp"

namespace robot {

/** Single-motor intake with inward, outward, and stop commands. */
class Intake {
 public:
  explicit Intake(int motor_port);

  /** Run the intake inward at the requested motor command. */
  void in(double speed = 127.0);

  /** Run the intake outward at the requested motor command. */
  void out(double speed = 127.0);

  /** Use the intake to spin the toggle one full rotation.*/
  void toggle();

  /** Stop the intake. */
  void stop();

 private:
  hardware::Motor motor_;
};

}  // namespace robot
