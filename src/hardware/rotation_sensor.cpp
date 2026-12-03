#include "hardware/rotation_sensor.hpp"

namespace hardware {

namespace {

/** PROS reports rotation sensor positions in hundredths of a degree. */
const double kCentidegreesPerDegree = 100.0;
/** PROS reports rotation sensor positions in hundredths of a degree. */
const double kCentidegreesPerRevolution = 36000.0;

}  // namespace

RotationSensor::RotationSensor(int port, bool reversed)
    : rot_sensor(port), valid_(false) {
  rot_sensor.reset_position();
  rot_sensor.set_reversed(reversed);
}

double RotationSensor::read_raw_position() {
  const std::int32_t raw = rot_sensor.get_position();
  if (raw == PROS_ERR) {
    valid_ = false;
    return PROS_ERR_F;
  }
  valid_ = true;
  return static_cast<double>(raw);
}

math::angle<math::AngleUnits::DEGREES> RotationSensor::degrees() {
  const double raw = read_raw_position();
  if (!valid_) {
    return PROS_ERR_F;
  }
  return math::angle<math::AngleUnits::DEGREES>(
      raw / kCentidegreesPerDegree);
}

double RotationSensor::revolutions() {
  const double raw = read_raw_position();
  if (!valid_) {
    return PROS_ERR_F;
  }
  return raw / kCentidegreesPerRevolution;
}

double RotationSensor::rot() {
  return revolutions();
}

bool RotationSensor::valid() const {
  return valid_;
}

void RotationSensor::reset() {
  rot_sensor.reset_position();
}

pros::Rotation& RotationSensor::pros_sensor() {
  return rot_sensor;
}

}  // namespace hardware
