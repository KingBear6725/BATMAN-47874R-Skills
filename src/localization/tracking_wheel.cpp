#include "localization/tracking_wheel.hpp"

#include "mathlib/arithmetic/arithmetic.hpp"

namespace localization {

TrackingWheel::TrackingWheel(int port, bool reversed,
                             math::fieldunit<> wheel_radius,
                             math::fieldunit<> lateral_offset)
    : hardware::RotationSensor(port, reversed),
      wheel_radius_(wheel_radius),
      lateral_offset_(lateral_offset) {}

math::fieldunit<> TrackingWheel::distance() {
  const double revolutions = this->revolutions();
  if (!this->valid()) {
    return PROS_ERR_F;
  }
  return revolutions * 2.0 * math::PI * wheel_radius_;
}

math::fieldunit<> TrackingWheel::wheel_radius() const {
  return wheel_radius_;
}

math::fieldunit<> TrackingWheel::lateral_offset() const {
  return lateral_offset_;
}

}  // namespace localization
