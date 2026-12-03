#pragma once

#include <string>

#include "drivetrain/drivetrain.hpp"

namespace auton {

/** Which of the robot's four distance sensors a wall check reads. */
enum class WallSide { FRONT, BACK, LEFT, RIGHT };

/** What a wall check did. `used` is false when the reading was not trusted. */
struct WallCheckResult {
  bool used = false;
  /** What the sensor read, in inches (0 when it saw nothing). */
  double reading = 0.0;
  /** What it should have read from where the odometry believed the robot was. */
  double expected = 0.0;
  /** How far the believed x or y was moved, in inches (0 when not used). */
  double moved = 0.0;
};

/** Turn "front", "back", "left" or "right" into a WallSide. */
bool parse_wall_side(const std::string& word, WallSide& side);

/**
 * @brief Correct the odometry position from one distance sensor and the field
 *        wall it faces. The route step `wall SIDE [LIMIT]`.
 *
 * Call it while the robot is standing still. From the position and heading the
 * odometry believes, it works out which wall the sensor's line of sight meets
 * and how far away that wall should be. The difference from the reading is how
 * far off the believed position is along that wall's direction, and x or y is
 * moved by it. The heading is never changed.
 *
 * Nothing is changed when the sensor sees nothing in range, when its line of
 * sight is more than 20 degrees off square to the wall, or when the correction
 * would be more than `limit` inches - then something is in the way (a Goal, a
 * Loader, a Pin). Every call writes one line to the brain log.
 *
 * With `apply` false (the route step `wall SIDE log`) the correction is worked
 * out and logged but the odometry is left alone, so the robot drives exactly
 * as it would without the check. Use that until the sensor positions in
 * wall_check.cpp have been measured.
 */
WallCheckResult wall_check(drive::Drivetrain& drivetrain, WallSide side,
                           double limit = 3.0, bool apply = true);

}  // namespace auton
