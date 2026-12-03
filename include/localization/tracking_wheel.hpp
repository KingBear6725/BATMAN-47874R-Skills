#pragma once

#include "hardware/rotation_sensor.hpp"
#include "mathlib/units/coordinate.hpp"

namespace localization {

/**
 * @brief Tracking wheel that converts sensor rotation into travel distance.
 *
 * The wheel is expected to roll along the robot's forward axis. A wheel that
 * sits on the robot's centerline measures the forward travel of the robot
 * center exactly, no matter how far the robot turns, which makes it a far
 * better forward distance reference than the drivetrain encoders.
 */
class TrackingWheel : public hardware::RotationSensor {
 public:
  /**
   * @param port PROS rotation sensor port, 1-21.
   * @param reversed Whether the sensor counts in the opposite direction.
   * @param wheel_radius Radius of the tracking wheel, in the same travel units
   *        as the drivetrain wheel radius.
   * @param lateral_offset Distance from the robot's centerline to the wheel,
   *        positive to the left of the robot, in travel units. Leave this at
   *        zero for a wheel mounted in the middle of the robot.
   */
  TrackingWheel(int port, bool reversed, math::fieldunit<> wheel_radius,
                math::fieldunit<> lateral_offset = 0.0);

  /**
   * @brief Total distance the wheel has rolled.
   * @return The distance in travel units, or PROS_ERR_F when the read failed.
   */
  math::fieldunit<> distance();

  /** Radius of the tracking wheel in travel units. */
  math::fieldunit<> wheel_radius() const;

  /** Distance from the robot's centerline to the wheel, positive to the left. */
  math::fieldunit<> lateral_offset() const;

 private:
  math::fieldunit<> wheel_radius_;
  math::fieldunit<> lateral_offset_;
};

}  // namespace localization
