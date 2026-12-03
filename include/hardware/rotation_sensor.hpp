#pragma once

#include <cstdint>

#include "main.h"
#include "mathlib/units/angleunit.hpp"
#include "pros/rotation.hpp"

namespace hardware {

/**
 * @brief Wrapper around a PROS rotation sensor.
 *
 * PROS reports the raw rotation sensor position in centidegrees, so this
 * wrapper converts every reading into degrees or revolutions before the rest
 * of BatLib consumes it.
 */
class RotationSensor {
 public:
  /**
   * @param port PROS rotation sensor port, 1-21.
   * @param reversed Whether the sensor counts in the opposite direction.
   */
  RotationSensor(int port, bool reversed = false);

  /**
   * @brief Return the sensor angle in degrees.
   * @return The angle in degrees, or PROS_ERR_F when the read failed.
   */
  math::angle<math::AngleUnits::DEGREES> degrees();

  /**
   * @brief Return the sensor angle in revolutions.
   * @return The angle in revolutions, or PROS_ERR_F when the read failed.
   */
  double revolutions();

  /**
   * @brief Return the sensor angle in revolutions.
   *
   * Kept for callers that predate the explicit unit names.
   */
  double rot();

  /** Whether the most recent read succeeded. */
  bool valid() const;

  /** Reset the sensor position to zero. */
  void reset();

  /** Access the underlying PROS sensor for libraries that consume it directly. */
  pros::Rotation& pros_sensor();

 private:
  /** Read the raw centidegree position and record whether it succeeded. */
  double read_raw_position();

  pros::Rotation rot_sensor;
  bool valid_;
};

}  // namespace hardware
