#pragma once

#include "hardware/motor.hpp"

namespace robot {

/** Single-motor arm with explicit up, down, and hold-stop commands. */
class Arm {
 public:
  explicit Arm(int motor_port);

  /** Run the arm upward at the requested motor command. */
  void up(double speed);

  /** Run the arm downward at the requested motor command. */
  void down(double speed);

  /** Stop the arm using the PROS hold brake mode. */
  void stop();

 private:
  hardware::Motor motor_;
};

}  // namespace robot
