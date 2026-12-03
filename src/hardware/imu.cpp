#include "hardware/imu.hpp"

#include <cmath>

#include "pros/apix.h"
#include "mathlib/arithmetic/arithmetic.hpp"

namespace hardware {

namespace {

bool valid_sensor_value(double value) {
  return std::isfinite(value) && value != static_cast<double>(PROS_ERR);
}

}  // namespace

InertialSensor::InertialSensor(int port, InertialMounting mounting)
    : sensor_(port),
      mounting_(mounting),
      calibration_succeeded_(false),
      error_code_(0),
      bound_device_type_(pros::c::E_DEVICE_NONE),
      plugged_device_type_(pros::c::E_DEVICE_NONE) {
  errno = 0;
  const std::int32_t reset_result = sensor_.reset(true);
  if (reset_result == PROS_ERR) {
    error_code_ = errno;
    const std::uint8_t registry_port = static_cast<std::uint8_t>(port - 1);
    bound_device_type_ = pros::c::registry_get_bound_type(registry_port);
    plugged_device_type_ = pros::c::registry_get_plugged_type(registry_port);
  } else {
    calibration_succeeded_ = true;
  }
}

double InertialSensor::heading(AngleUnit unit) {
  if (!calibration_succeeded_) {
    return PROS_ERR_F;
  }

  errno = 0;
  const double heading_degrees = sensor_.get_heading();
  if (!valid_sensor_value(heading_degrees)) {
    error_code_ = errno;
    return PROS_ERR_F;
  }

  error_code_ = 0;
  // PROS reports the raw heading clockwise-positive when the sensor is
  // mounted right side up, and counterclockwise-positive when it is mounted
  // upside down. Negate the upright reading so both mountings report the
  // same counterclockwise-positive heading.
  const double degrees =
      mounting_ == InertialMounting::UPRIGHT ? -heading_degrees
                                             : heading_degrees;
  if (unit == AngleUnit::DEGREES) {
    return degrees;
  }
  return degrees * math::PI / 180.0;
}

bool InertialSensor::calibrated() const {
  return calibration_succeeded_;
}

pros::Imu& InertialSensor::pros_sensor() {
  return sensor_;
}

int InertialSensor::last_error() const {
  return error_code_;
}

int InertialSensor::bound_device_type() const {
  return static_cast<int>(bound_device_type_);
}

int InertialSensor::plugged_device_type() const {
  return static_cast<int>(plugged_device_type_);
}

}  // namespace hardware
