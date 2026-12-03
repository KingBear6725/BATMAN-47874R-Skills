#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "autonomous/auton_queue.hpp"
#include "autonomous/load_wait.hpp"
#include "autonomous/wall_check.hpp"
#include "drivetrain/drivetrain.hpp"
#include "robot/claw.hpp"
#include "robot/intake.hpp"
#include "robot/lift.hpp"

namespace auton {

/**
 * @brief One line of static/skills_route.txt after parsing.
 *
 * The route file is shared with the simulator (model-3d/src/route.js reads the
 * same file), so the grammar lives in the comment block at the top of that
 * file. Keep the two readers in step when adding a command.
 */
struct RouteStep {
  /** First word of the line, lower case (drive, turn, claw, ...). */
  std::string command;
  /** Remaining words, in order. */
  std::vector<std::string> args;
  /** One-based line number in the route file, for error messages. */
  std::size_t line = 0;
};

/** Result of parsing a route file. error is empty when parsing succeeded. */
struct RouteParseResult {
  std::vector<RouteStep> steps;
  std::string error;
  std::size_t error_line = 0;
};

/**
 * @brief The parts of Robot One a route step can act on.
 *
 * All pointers are non-owning and must outlive the routine built from them.
 */
struct RouteRobot {
  drive::Drivetrain* drivetrain = nullptr;
  robot::Lift* lift = nullptr;
  robot::RollerClaw* roller = nullptr;
  robot::Intake* intake = nullptr;
};

/** Split the route text into steps. Does not check argument values. */
RouteParseResult parse_skills_route(const std::string& text);

/**
 * @brief Turn the shared route file into an autonomous routine.
 *
 * Every step is checked before anything is queued. If any line is wrong the
 * returned routine is empty and *error (when given) says which line and why,
 * so a bad route never half-runs on the field.
 */
AutonRoutine build_skills_route(const std::string& text, RouteRobot robot,
                                std::string* error = nullptr);

}  // namespace auton
