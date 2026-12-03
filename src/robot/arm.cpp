#include "robot/arm.hpp"

namespace robot {

Arm::Arm(int motor_port) : motor_(motor_port) {}

void Arm::up(double speed) {
  motor_.start();
  motor_.spin(speed);
}

void Arm::down(double speed) {
  motor_.start();
  motor_.spin(-speed);
}

void Arm::stop() {
  motor_.stop(pros::E_MOTOR_BRAKE_HOLD);
}

}  // namespace robot
