#pragma once

#include "main.h"

namespace hardware {

class Solenoid : public pros::adi::Pneumatics {
public:
    Solenoid(const std::uint8_t port, bool starts_extended = false): pros::adi::Pneumatics(port, starts_extended) {}
};

}