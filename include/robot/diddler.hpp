#pragma once

#include "hardware/pneumatic.hpp"

namespace robot {

class Diddler : public hardware::Solenoid {
 public:
    Diddler(std::uint8_t port = 1): hardware::Solenoid(port) {}
};

}