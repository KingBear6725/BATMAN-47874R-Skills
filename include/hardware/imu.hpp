#pragma once

#include <cstdint>
#include <string>

#include "main.h"
#include "mathlib/units/angleunit.hpp"

namespace hardware {

using AngleUnit = math::AngleUnits;

/**
 * How the inertial sensor is mounted on the robot.
 *
 * PROS reports the raw heading clockwise-positive for a sensor that is
 * mounted right side up, and counterclockwise-positive for one that is
 * mounted upside down. The wrapper normalizes both cases to the
 * counterclockwise-positive headings BatLib's geometry APIs use.
 */
enum class InertialMounting {
  UPRIGHT,
  UPSIDE_DOWN
};

/**
 * @brief PROS inertial sensor wrapper with calibration and read status.
 *
 * Headings are counterclockwise-positive, matching BatLib's geometry APIs.
 */
class InertialSensor {
 public:
  /**
   * Construct and reset the sensor on the PROS one-based port.
   *
   * @param port PROS inertial sensor port.
   * @param mounting How the sensor is mounted, which sets the sign of the
   * raw heading the sensor reports.
   */
  explicit InertialSensor(int port,
                          InertialMounting mounting = InertialMounting::UPRIGHT);

  /**
   * Read heading as a mathlib angle; returns PROS_ERR_F on sensor failure.
   * The default is radians; use heading<math::AngleUnits::DEGREES>() for
   * degrees.
   */
  template <math::AngleUnits unit = math::default_angle_unit_type>
  math::angle<unit> heading() {
    return math::angle<unit>(math::angle<math::AngleUnits::DEGREES>(
        heading(AngleUnit::DEGREES)));
  }

  /** Legacy numeric read for callers that select units at runtime. */
  double heading(AngleUnit unit);

  /** Whether the sensor reset/calibration succeeded. */
  bool calibrated() const;

  /** Access the underlying PROS IMU for libraries that consume PROS sensors. */
  pros::Imu& pros_sensor();

  /** PROS error code from the last failed reset or read. */
  int last_error() const;

  /** Bound device type reported by the PROS registry. */
  int bound_device_type() const;

  /** Plugged device type reported by the PROS registry. */
  int plugged_device_type() const;

 private:
  pros::Imu sensor_;
  InertialMounting mounting_;
  bool calibration_succeeded_;
  int error_code_;
  pros::c::v5_device_e_t bound_device_type_;
  pros::c::v5_device_e_t plugged_device_type_;
};

}  // namespace hardware
