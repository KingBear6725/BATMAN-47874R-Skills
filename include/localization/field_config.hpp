#pragma once

#include "mathlib/arithmetic/arithmetic.hpp"
#include "mathlib/units/angleunit.hpp"
#include "mathlib/units/coordinate.hpp"

namespace localization {

/**
 * @brief Field geometry shared by the robot code and the desktop simulation.
 *
 * The field origin (0, 0) is the center of the field, so field coordinates
 * run from -field_length / 2 to +field_length / 2 along the x axis and from
 * -field_width / 2 to +field_width / 2 along the y axis. Everything that
 * reports or consumes a pose (odometry, the auton routines, the simulation
 * display) uses this frame.
 */
constexpr math::fieldunit<> field_length = 144.0;
constexpr math::fieldunit<> field_width = 144.0;

/**
 * @brief Starting pose of the robot in field coordinates.
 *
 * The robot starts against the +x edge of the field, level with the origin,
 * facing away from the center (+x direction).
 */
constexpr math::fieldunit<> start_position_x = 72.0;
constexpr math::fieldunit<> start_position_y = 0.0;
constexpr math::angle<> start_heading = math::TAU;

}  // namespace localization