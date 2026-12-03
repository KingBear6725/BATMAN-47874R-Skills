#include "autonomous/skills_route.hpp"

#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <sstream>
#include <utility>

#include "mathlib/units/angleunit.hpp"
#include "mathlib/units/coordinate.hpp"
#include "pros/rtos.hpp"

// Reads static/skills_route.txt - the one file that holds the Skills route for
// both this program and the simulator - and turns each line into a call on the
// same drivetrain, lift, roller claw and intake objects that the hand-written
// routines in main.cpp use. No motion code lives here: every step forwards to
// an existing method, so the robot moves exactly as it does in those routines.
//
// NOT YET COMPILED: the machine this was written on has no PROS toolchain.
// Every call below was checked by eye against the headers in include/.

namespace auton {
namespace {

std::string lower(std::string text) {
  for (char& c : text) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  return text;
}

// `deadline SECONDS ... resume` (see build_skills_route): when the run began,
// and whether the steps of the current stretch are being skipped.
std::uint32_t route_started_ms = 0;
std::atomic<bool> route_skipping{false};

/** Parse a whole word as a finite number. */
bool to_number(const std::string& word, double& out) {
  if (word.empty()) {
    return false;
  }
  char* end = nullptr;
  const double value = std::strtod(word.c_str(), &end);
  if (end == word.c_str() || *end != '\0' || !std::isfinite(value)) {
    return false;
  }
  out = value;
  return true;
}

std::string describe(const RouteStep& step, const std::string& problem) {
  return "line " + std::to_string(step.line) + " (" + step.command + "): " +
         problem;
}

/** Read `count` numbers starting at args[first]. */
bool read_numbers(const RouteStep& step, std::size_t first, std::size_t count,
                  double* out) {
  if (step.args.size() < first + count) {
    return false;
  }
  for (std::size_t i = 0; i < count; ++i) {
    if (!to_number(step.args[first + i], out[i])) {
      return false;
    }
  }
  return true;
}

// `lift N nowait` and `claw N nowait` start the move in a task of their own and
// let the route go on, so the lift or claw moves while the robot drives. These
// flags are up while such a move is running; `lift wait` / `claw wait` block
// until they come down. (pros::Task::create with a capturing lambda is the same
// call RollerClaw::up_async makes in src/robot/claw.cpp.)
std::atomic<bool> lift_busy{false};
std::atomic<bool> claw_busy{false};

void move_lift_to(robot::Lift* lift, double position) {
  if (lift->pos() < position) {
    lift->up_to(position);
  } else {
    lift->down_to(position);
  }
}

}  // namespace

RouteParseResult parse_skills_route(const std::string& text) {
  RouteParseResult result;
  std::istringstream stream(text);
  std::string line;
  std::size_t line_number = 0;
  while (std::getline(stream, line)) {
    ++line_number;
    const std::size_t comment = line.find('#');
    if (comment != std::string::npos) {
      line.erase(comment);
    }
    // getline keeps the '\r' of a Windows line ending; operator>> below skips
    // it along with the other white space.
    std::istringstream words(line);
    RouteStep step;
    step.line = line_number;
    std::string word;
    while (words >> word) {
      if (step.command.empty()) {
        step.command = lower(word);
      } else {
        step.args.push_back(lower(word));
      }
    }
    if (!step.command.empty()) {
      result.steps.push_back(step);
    }
  }
  return result;
}

AutonRoutine build_skills_route(const std::string& text, RouteRobot robot,
                                std::string* error) {
  const auto reject = [error](const std::string& message) {
    if (error != nullptr) {
      *error = message;
    }
    return AutonRoutine();
  };
  if (error != nullptr) {
    error->clear();
  }
  if (robot.drivetrain == nullptr || robot.lift == nullptr ||
      robot.roller == nullptr || robot.intake == nullptr) {
    return reject("the robot parts were not passed in");
  }

  const RouteParseResult parsed = parse_skills_route(text);
  if (!parsed.error.empty()) {
    return reject("line " + std::to_string(parsed.error_line) + ": " +
                  parsed.error);
  }
  if (parsed.steps.empty()) {
    return reject("the route file has no steps");
  }

  drive::Drivetrain* const drivetrain = robot.drivetrain;
  robot::Lift* const lift = robot.lift;
  robot::RollerClaw* const roller = robot.roller;
  robot::Intake* const intake = robot.intake;

  std::vector<AutonRoutine::Action> actions;
  actions.reserve(parsed.steps.size());

  // `deadline SECONDS ... resume`: the steps in between are skipped when more
  // than SECONDS of the run have gone by at the deadline. `gate_open` is the
  // index of the first step after a deadline that has no resume yet.
  const std::size_t no_gate = static_cast<std::size_t>(-1);
  std::size_t gate_open = no_gate;
  std::vector<std::pair<std::size_t, std::size_t> > gated;

  for (const RouteStep& step : parsed.steps) {
    const std::string& command = step.command;
    const std::size_t count = step.args.size();
    double n[3] = {0.0, 0.0, 0.0};

    if (command == "start") {
      if (count != 3 || !read_numbers(step, 0, 3, n)) {
        return reject(describe(step, "needs X Y HEADING"));
      }
      const double x = n[0], y = n[1], heading = n[2];
      actions.push_back([drivetrain, x, y, heading] {
        route_started_ms = pros::millis();
        route_skipping.store(false);
        drivetrain->odometry().reset_pose(
            x, y, math::angle<math::AngleUnits::DEGREES>(heading));
      });
    } else if (command == "deadline") {
      if (count != 1 || !read_numbers(step, 0, 1, n) || n[0] <= 0.0 ||
          n[0] >= 60.0) {
        return reject(describe(step, "needs a time into the run in seconds"));
      }
      if (gate_open != no_gate) {
        return reject(describe(step, "comes before the last deadline has its resume"));
      }
      const double seconds = n[0];
      actions.push_back([seconds] {
        route_skipping.store((pros::millis() - route_started_ms) / 1000.0 >
                             seconds);
      });
      gate_open = actions.size();
    } else if (command == "resume") {
      if (count != 0) {
        return reject(describe(step, "takes nothing after it"));
      }
      if (gate_open == no_gate) {
        return reject(describe(step, "has no deadline before it"));
      }
      gated.push_back(std::make_pair(gate_open, actions.size()));
      gate_open = no_gate;
      actions.push_back([] { route_skipping.store(false); });
    } else if (command == "drive") {
      // drive INCHES [SPEED] [for MS]
      // `for` is the move's time limit: a move that is meant to end against
      // something gives up after MS instead of the usual 10 s.
      double speed = 127.0, limit = 10000.0;
      auto plain = count;
      bool ok = true;
      if (count >= 3 && step.args[count - 2] == "for") {
        ok = to_number(step.args[count - 1], limit) && limit >= 100.0 &&
             limit <= 10000.0;
        plain = count - 2;
      }
      if (!ok || plain < 1 || plain > 2 || !read_numbers(step, 0, 1, n) ||
          (plain == 2 && (!to_number(step.args[1], speed) || speed < 1.0 ||
                          speed > 127.0))) {
        return reject(describe(
            step, "needs a distance in inches, then optionally a speed from 1 "
                  "to 127 and for MS"));
      }
      const double distance = n[0];
      const int timeout = static_cast<int>(limit);
      actions.push_back([drivetrain, distance, speed, timeout] {
        drivetrain->lemlib_drive_fwd(distance, speed, 0.3, timeout);
      });
    } else if (command == "onto") {
      // onto MAX_IN [SPEED] [for MS]: reverse straight until something (a Goal
      // in the aligner) stops the robot, MAX_IN at most.
      double speed = 45.0, limit = 1500.0;
      auto plain = count;
      bool ok = true;
      if (count >= 3 && step.args[count - 2] == "for") {
        ok = to_number(step.args[count - 1], limit) && limit >= 100.0 &&
             limit <= 10000.0;
        plain = count - 2;
      }
      if (!ok || plain < 1 || plain > 2 || !read_numbers(step, 0, 1, n) ||
          n[0] <= 0.0 || n[0] > 24.0 ||
          (plain == 2 && (!to_number(step.args[1], speed) || speed < 1.0 ||
                          speed > 127.0))) {
        return reject(describe(
            step, "needs the furthest to go in inches (up to 24), then "
                  "optionally a speed from 1 to 127 and for MS"));
      }
      const double furthest = n[0];
      const int timeout = static_cast<int>(limit);
      actions.push_back([drivetrain, furthest, speed, timeout] {
        drivetrain->back_until_stopped(furthest, speed, timeout);
      });
    } else if (command == "seat") {
      // seat GX GY [BEHIND]: the robot has backed onto the Goal at GX GY and
      // the aligner holds that Goal's axis BEHIND inches (8.45) behind the
      // robot's centre. The position is worked out from the current heading.
      if ((count != 2 && count != 3) || !read_numbers(step, 0, count, n) ||
          (count == 3 && (n[2] <= 0.0 || n[2] > 18.0))) {
        return reject(describe(
            step,
            "needs the Goal's X Y, optionally how far behind the centre it sits"));
      }
      const double gx = n[0], gy = n[1], behind = count == 3 ? n[2] : 8.45;
      actions.push_back([drivetrain, gx, gy, behind] {
        const double heading = drivetrain->odometry().heading();
        drivetrain->odometry().reset_pose(gx + behind * std::cos(heading),
                                          gy + behind * std::sin(heading),
                                          heading);
      });
    } else if (command == "square") {
      // square HEADING: the robot is pressed square against something (both
      // flipper bumpers on a Toggle), so its heading is known. The position
      // is kept as it is.
      if (count != 1 || !read_numbers(step, 0, 1, n)) {
        return reject(describe(step, "needs a heading in degrees"));
      }
      const double heading = n[0];
      actions.push_back([drivetrain, heading] {
        const math::Point position = drivetrain->odometry().position();
        drivetrain->odometry().reset_pose(
            position.x, position.y,
            math::angle<math::AngleUnits::DEGREES>(heading));
      });
    } else if (command == "wall") {
      // wall SIDE [LIMIT] [log]: correct the position from the distance sensor
      // on that side and the wall it faces (autonomous/wall_check.hpp). A
      // correction bigger than LIMIT inches (3) is ignored. With `log` as the
      // last word it is worked out and logged but not applied.
      WallSide side = WallSide::FRONT;
      double limit = 3.0;
      const bool log_only = count >= 2 && step.args[count - 1] == "log";
      const std::size_t words = log_only ? count - 1 : count;
      if ((words != 1 && words != 2) || !parse_wall_side(step.args[0], side) ||
          (words == 2 && (!to_number(step.args[1], limit) || limit <= 0.0 ||
                          limit > 12.0))) {
        return reject(describe(
            step, "needs front, back, left or right, optionally the biggest "
                  "correction to accept (0 to 12 in), optionally log"));
      }
      actions.push_back([drivetrain, side, limit, log_only] {
        wall_check(*drivetrain, side, limit, !log_only);
      });
    } else if (command == "setpose") {
      // setpose X Y [HEADING]: tell the odometry where the robot is, once it
      // has seated against something whose place is known (a Goal, through
      // the aligner). Without HEADING the heading is kept as it is.
      if ((count != 2 && count != 3) || !read_numbers(step, 0, count, n)) {
        return reject(
            describe(step, "needs X Y, optionally a heading in degrees"));
      }
      const double x = n[0], y = n[1], heading = count == 3 ? n[2] : 0.0;
      const bool with_heading = count == 3;
      actions.push_back([drivetrain, x, y, heading, with_heading] {
        if (with_heading) {
          drivetrain->odometry().reset_pose(
              x, y, math::angle<math::AngleUnits::DEGREES>(heading));
        } else {
          drivetrain->odometry().reset_pose(x, y,
                                            drivetrain->odometry().heading());
        }
      });
    } else if (command == "turn") {
      // turn HEADING [left|right] [SPEED] [for MS]
      // left / right force the way round; without one it is the short way.
      std::vector<std::string> rest(step.args.begin() + (count >= 1 ? 1 : 0),
                                    step.args.end());
      double limit = 10000.0, speed = 127.0;
      int direction = 0;
      bool ok = count >= 1 && read_numbers(step, 0, 1, n);
      if (ok && rest.size() >= 2 && rest[rest.size() - 2] == "for") {
        ok = to_number(rest.back(), limit) && limit >= 100.0 && limit <= 10000.0;
        rest.resize(rest.size() - 2);
      }
      if (ok && !rest.empty() && (rest[0] == "left" || rest[0] == "right")) {
        direction = rest[0] == "left" ? 1 : -1;
        rest.erase(rest.begin());
      }
      if (ok && !rest.empty()) {
        ok = rest.size() == 1 && to_number(rest[0], speed) && speed >= 1.0 &&
             speed <= 127.0;
      }
      if (!ok) {
        return reject(describe(
            step, "needs a heading in degrees, optionally left or right, a "
                  "speed from 1 to 127 and for MS"));
      }
      const double heading = n[0];
      const int timeout = static_cast<int>(limit);
      actions.push_back([drivetrain, heading, speed, timeout, direction] {
        drivetrain->lemlib_turn_to_heading(
            math::angle<math::AngleUnits::DEGREES>(heading), speed,
            math::PI / 180, timeout, true, direction);
      });
    } else if (command == "goto") {
      // goto X Y [back] [SPEED] [within IN]
      // `within` is LemLib's early exit range: the move ends that far short of
      // the point, still moving, so the next move follows on in one sweep.
      std::vector<std::string> rest(step.args.begin() + (count >= 2 ? 2 : count),
                                    step.args.end());
      bool back = false;
      double speed = 127.0, within = 0.5, limit = 10000.0;
      bool ok = count >= 2 && read_numbers(step, 0, 2, n);
      // a trailing `for MS` is the move's time limit
      if (ok && rest.size() >= 2 && rest[rest.size() - 2] == "for") {
        ok = to_number(rest.back(), limit) && limit >= 100.0 && limit <= 10000.0;
        rest.resize(rest.size() - 2);
      }
      if (ok && !rest.empty() && rest.front() == "back") {
        back = true;
        rest.erase(rest.begin());
      }
      if (ok && !rest.empty() && rest.front() != "within") {
        ok = to_number(rest.front(), speed) && speed >= 1.0 && speed <= 127.0;
        rest.erase(rest.begin());
      }
      if (ok && !rest.empty()) {
        ok = rest.size() == 2 && rest[0] == "within" &&
             to_number(rest[1], within) && within >= 0.0 && within <= 24.0;
      }
      if (!ok) {
        return reject(describe(
            step,
            "needs X Y, then optionally back, a speed from 1 to 127, within IN "
            "and for MS"));
      }
      const double x = n[0], y = n[1];
      const int timeout = static_cast<int>(limit);
      actions.push_back([drivetrain, x, y, back, speed, within, timeout] {
        drivetrain->lemlib_drive_to_pt(math::Point(x, y), speed, within, timeout,
                                       back);
      });
    } else if (command == "wait") {
      if (count != 1 || !read_numbers(step, 0, 1, n) || n[0] < 0.0 ||
          n[0] > 60000.0) {
        return reject(describe(step, "needs a time from 0 to 60000 ms"));
      }
      const std::uint32_t milliseconds = static_cast<std::uint32_t>(n[0]);
      actions.push_back([milliseconds] { pros::delay(milliseconds); });
    } else if (command == "wait_load") {
      // wait_load MAX [MIN]: stand at the Loader until the load is inside the
      // intake (autonomous/load_wait.hpp), for no less than MIN and no more
      // than MAX ms.
      if ((count != 1 && count != 2) || !read_numbers(step, 0, count, n) ||
          n[0] < 200.0 || n[0] > 10000.0 ||
          (count == 2 && (n[1] < 0.0 || n[1] > n[0]))) {
        return reject(describe(
            step,
            "needs the longest wait in ms (200 to 10000), optionally the shortest"));
      }
      const std::uint32_t longest = static_cast<std::uint32_t>(n[0]);
      const std::uint32_t shortest =
          count == 2 ? static_cast<std::uint32_t>(n[1]) : 0;
      actions.push_back([longest, shortest] { wait_for_load(longest, shortest); });
    } else if (command == "intake") {
      if (count != 1) {
        return reject(describe(step, "needs in, out or stop"));
      }
      const std::string& mode = step.args[0];
      if (mode == "in") {
        actions.push_back([intake] { intake->in(); });
      } else if (mode == "out") {
        actions.push_back([intake] { intake->out(); });
      } else if (mode == "stop") {
        actions.push_back([intake] { intake->stop(); });
      } else {
        return reject(describe(step, "needs in, out or stop"));
      }
    } else if (command == "toggle") {
      // toggle [QUARTERS]: that many quarter turns of the flippers in one move
      double quarters = 1.0;
      if (count > 1 || (count == 1 && (!to_number(step.args[0], quarters) ||
                                       quarters < 1.0 || quarters > 8.0 ||
                                       quarters != std::floor(quarters)))) {
        return reject(describe(
            step, "takes nothing, or a number of quarter turns from 1 to 8"));
      }
      const int turns = static_cast<int>(quarters);
      actions.push_back([intake, turns] {
        intake->toggle(robot::skills_toggle_direction, turns);
      });
    } else if (command == "rollers") {
      if (count == 0) {
        return reject(describe(
            step, "needs in, out, stop, hold SPEED, release or out_for SPEED MS"));
      }
      const std::string& mode = step.args[0];
      if (mode == "in" && count == 1) {
        actions.push_back([roller] { roller->intake(); });
      } else if (mode == "out" && count == 1) {
        actions.push_back([roller] { roller->outtake(); });
      } else if (mode == "stop" && count == 1) {
        actions.push_back([roller] { roller->stopr(); });
      } else if (mode == "release" && count == 1) {
        actions.push_back([roller] { roller->stop_persistent_intake(); });
      } else if (mode == "hold" && count == 2 && read_numbers(step, 1, 1, n) &&
                 n[0] >= 0.0) {
        const double speed = n[0];
        actions.push_back(
            [roller, speed] { roller->start_persistent_intake(speed); });
      } else if (mode == "out_for" && count == 3 &&
                 read_numbers(step, 1, 2, n) && n[0] >= 0.0 && n[1] >= 0.0 &&
                 n[1] <= 60000.0) {
        const double speed = n[0];
        const std::uint32_t milliseconds = static_cast<std::uint32_t>(n[1]);
        actions.push_back([roller, speed, milliseconds] {
          roller->outtake_for(speed, milliseconds);
        });
      } else {
        return reject(describe(
            step, "needs in, out, stop, hold SPEED, release or out_for SPEED MS"));
      }
    } else if (command == "claw") {
      // claw up | claw wait | claw DEGREES [nowait]
      const bool nowait = count == 2 && step.args[1] == "nowait";
      if (count == 1 && step.args[0] == "up") {
        actions.push_back([roller] { roller->up_async(); });
      } else if (count == 1 && step.args[0] == "wait") {
        actions.push_back([] {
          while (claw_busy.load()) {
            pros::delay(10);
          }
        });
      } else if ((count == 1 || nowait) && read_numbers(step, 0, 1, n) &&
                 n[0] >= 0.0 && n[0] <= 120.0) {
        const double angle = n[0];
        if (nowait) {
          actions.push_back([roller, angle] {
            claw_busy.store(true);
            pros::Task::create(
                [roller, angle]() {
                  roller->spin_to(127, angle);
                  claw_busy.store(false);
                },
                "Route claw");
          });
        } else {
          actions.push_back([roller, angle] { roller->spin_to(127, angle); });
        }
      } else {
        return reject(describe(
            step, "needs up, wait, or an angle from 0 to 120 (then optionally nowait)"));
      }
    } else if (command == "lift") {
      // lift wait | lift POSITION [nowait]
      const bool nowait = count == 2 && step.args[1] == "nowait";
      if (count == 1 && step.args[0] == "wait") {
        actions.push_back([] {
          while (lift_busy.load()) {
            pros::delay(10);
          }
        });
      } else if ((count == 1 || nowait) && read_numbers(step, 0, 1, n) &&
                 n[0] >= 0.0 && n[0] <= 5000.0) {
        const double position = n[0];
        if (nowait) {
          actions.push_back([lift, position] {
            lift_busy.store(true);
            pros::Task::create(
                [lift, position]() {
                  move_lift_to(lift, position);
                  lift_busy.store(false);
                },
                "Route lift");
          });
        } else {
          actions.push_back([lift, position] { move_lift_to(lift, position); });
        }
      } else {
        return reject(describe(
            step, "needs wait, or a position from 0 to 5000 (then optionally nowait)"));
      }
    } else if (command == "load") {
      // What the drive team puts into the Loader from here on (pin, cup or
      // both). It is an instruction to people, so nothing is queued for it;
      // it is only checked.
      if (count != 1 || (step.args[0] != "pin" && step.args[0] != "cup" &&
                         step.args[0] != "both")) {
        return reject(describe(step, "needs pin, cup or both"));
      }
    } else {
      return reject(describe(step, "is not a route command"));
    }
  }

  if (gate_open != no_gate) {
    return reject("a deadline has no resume after it");
  }
  // The steps between a deadline and its resume do nothing while skipping.
  for (std::size_t g = 0; g < gated.size(); ++g) {
    for (std::size_t k = gated[g].first; k < gated[g].second; ++k) {
      const AutonRoutine::Action inner = actions[k];
      actions[k] = [inner] {
        if (!route_skipping.load()) {
          inner();
        }
      };
    }
  }

  return AutonRoutine(std::move(actions));
}

}  // namespace auton
