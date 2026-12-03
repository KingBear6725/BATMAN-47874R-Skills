#include "robot/intake.hpp"

inline constexpr double motor_turns_per_toggle_turn = 3.5;

namespace robot {

Intake::Intake(int motor_port) : motor_(motor_port) {}

void Intake::in(double speed) {
  motor_.spin(speed);
}

void Intake::out(double speed) {
  motor_.spin(-speed);
}

void Intake::stop() {
  motor_.spin(0.0);
}

void Intake::toggle() {
  motor_.spin_degrees(-90.0 * motor_turns_per_toggle_turn, 127.0);
}

}  // namespace robot
