#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <initializer_list>
#include <memory>
#include <string>
#include <vector>

#include "autonomous/path_parser.hpp"
#include "localization/odometry.hpp"
#include "mathlib/arithmetic/arithmetic.hpp"
#include "mathlib/units/powerunit.hpp"
#include "pros/rtos.hpp"

namespace drive {
class Drivetrain;
}

namespace auton {

/** Motion controller used for generated path points. */
enum class MotionBackend {
    CUSTOM,
    LEMLIB
};

/**
 * @brief Motion settings applied to every pose generated from a path.
 *
 * The defaults mirror drive::Drivetrain::move_to_pose(). A path point's speed
 * is used as the maximum motor command for that point. Zero-speed points (for
 * example the final stop point in a PATH.JERRYIO export) use
 * default_max_speed instead, because a zero command would never reach the
 * target.
 */
struct AutonQueueOptions {
    /** Maximum motor command used when a path point reports zero speed. */
    math::powerunit<math::PowerUnits::RAW_VOLTAGE> default_max_speed = 127.0;
    /** Multiplier applied to each point's speed before it is clamped. */
    double speed_scale = 1.0;

    /** Carrot-point offset control in [0, 1]. */
    double dlead = 0.3;
    /** Position tolerance in inches. */
    math::fieldunit<> position_tolerance = 0.5;
    /** Heading tolerance in radians. */
    math::angle<> heading_tolerance = math::PI / 16.0;
    /** Distance at which to begin the final approach, in inches. */
    math::fieldunit<> close_distance = 0.1;
    /** Maximum movement duration in milliseconds. */
    int timeout = 10000;
    /** Maximum time without odometry progress in milliseconds. */
    int stall_timeout = 750;
    /** Drive toward each target in reverse. */
    bool backwards = false;
    /**
     * Controller used for generated path poses. LemLib requires a configured
     * chassis and uses its native exit conditions instead of heading,
     * close-distance, and stall tolerances above.
     */
    MotionBackend motion_backend = MotionBackend::CUSTOM;
};

/** @brief A callable autonomous step. */
using AutonAction = std::function<void()>;

/**
 * @brief An action inserted at a position in a parsed path.
 *
 * point_index is the zero-based path point that follows the action. An index
 * equal to the path's point count runs the action after the final point.
 */
struct AutonActionAtPathPosition {
    std::size_t point_index = 0;
    AutonAction action;
};

/**
 * @brief A path file, a list of callables, or both.
 *
 * Construct from a path to parse a PATH.JERRYIO export:
 * @code
 * auton::AutonRoutine routine("static/routine.jerry.io.txt");
 * @endcode
 *
 * Or construct from a list of callables to run them as a sequence:
 * @code
 * auton::AutonRoutine routine({
 *     [] { intake.move(127); },
 *     [] { drivetrain->move_to_pose(target); },
 *     [] { intake.move(0); }
 * });
 * @endcode
 *
 * To interleave actions with a parsed path, add them at path positions:
 * @code
 * routine.actions_at_path_positions.push_back(
 *     {2, [] { intake.in(); }});  // Runs before path point 2.
 * @endcode
 *
 * Routines can be concatenated with + or +=. Each part keeps its own path
 * settings and action positions:
 * @code
 * auton::AutonRoutine combined =
 *     auton::AutonRoutine("static/first.txt") +
 *     auton::AutonRoutine("static/second.txt");
 * combined.set_backwards();
 * @endcode
 *
 * Parsed path points use the custom drivetrain controller by default. Set
 * options.motion_backend to MotionBackend::LEMLIB to execute those points with
 * the configured LemLib chassis instead.
 *
 * The actions field, when used with a path, appends callables after the path.
 * Use actions_at_path_positions to run callables between path points.
 */
struct AutonRoutine {
    using Action = AutonAction;

    AutonRoutine() = default;
    explicit AutonRoutine(std::string routine_path);
    explicit AutonRoutine(std::vector<Action> routine_actions);
    AutonRoutine(std::initializer_list<Action> routine_actions);
    /** Build a routine from an in-memory PATH.JERRYIO export. */
    static AutonRoutine from_path_text(std::string routine_text);

    /**
     * Configure this routine and its concatenated parts to drive generated
     * path moves in reverse.
     */
    AutonRoutine& set_backwards(bool backwards = true);

    /** Path to a PATH.JERRYIO export, relative to the PROS project root. */
    std::string path;
    /** In-memory PATH.JERRYIO export, when created with from_path_text(). */
    std::string path_contents;
    bool path_is_text = false;
    /** Optional display name. Defaults to the name parsed from the file. */
    std::string name;
    /** Actions run before the indicated path point (or after the path when
     * point_index equals the number of points). */
    std::vector<AutonActionAtPathPosition> actions_at_path_positions;
    /** Callables appended after the path, or the entire routine when no path
     * is supplied. */
    std::vector<Action> actions;
    /** Heading inference options passed to the parser. */
    path::ParseOptions parse_options;
    /** Motion settings for the generated commands. */
    AutonQueueOptions options;
    /** Subsequent routines to run after this routine. Use operator+ or +=. */
    std::vector<std::shared_ptr<const AutonRoutine>> concatenated_routines;

    AutonRoutine& operator+=(const AutonRoutine& other);
};

/** Concatenate routines in execution order. */
AutonRoutine operator+(AutonRoutine first, const AutonRoutine& second);

/**
 * @brief One queued drive-to-pose request.
 *
 * The fields map directly onto drive::Drivetrain::move_to_pose(); point_index
 * and path_speed are retained for diagnostics and runtime decisions.
 */
struct DriveToPoseCall {
    localization::Pose pose{};
    math::powerunit<math::PowerUnits::RAW_VOLTAGE> max_speed = 127.0;
    double dlead = 0.3;
    math::fieldunit<> position_tolerance = 0.5;
    math::angle<> heading_tolerance = math::PI / 16.0;
    math::fieldunit<> close_distance = 0.1;
    int timeout = 10000;
    int stall_timeout = 750;
    bool backwards = false;
    math::powerunit<math::PowerUnits::RAW_VOLTAGE> speed_override = -1.0;
    MotionBackend motion_backend = MotionBackend::CUSTOM;

    /** Index of the source point in the parsed path. */
    std::size_t point_index = 0;
    /** Speed recorded in the path file, before scaling and clamping. */
    math::powerunit<math::PowerUnits::RAW_VOLTAGE> path_speed = 0.0;

    /** Execute this request on the supplied drivetrain. */
    void drive_to_pose(drive::Drivetrain& drivetrain) const;
};

struct ActionCall {
    AutonAction action;

    ActionCall() = default;
    explicit ActionCall(AutonAction routine_action);

    /** Execute this action. */
    void execute() const;
};

/** @brief One generic item in an AutonQueue: a drive move or a callable. */
struct AutonStep {
    enum class Type {
        DriveToPose,
        Action
    };

    Type type = Type::DriveToPose;
    DriveToPoseCall drive;
    AutonAction action;

    AutonStep() = default;
    explicit AutonStep(const DriveToPoseCall& call);
    explicit AutonStep(AutonAction routine_action);

    /** Run this step. The drivetrain is unused for callable steps. */
    void execute(drive::Drivetrain& drivetrain) const;
};

/**
 * @brief Exposes an autonomous routine as a thread-safe queue of drive-to-pose
 * calls and/or callable steps.
 *
 * Construction parses the routine's path file, when one is supplied. Each
 * parsed point becomes a DriveToPoseCall whose heading is converted from
 * PATH.JERRYIO's clockwise-from-+Y convention to the counterclockwise-from-+X
 * convention used by localization::Pose. Callables can be inserted at path
 * positions or appended after the path.
 *
 * All queue operations are serialized by an internal pros::Mutex, so a producer
 * task may push while the autonomous task pops and executes. The owning object
 * must outlive any task using it. Callers should check valid() after
 * construction; parse failures are reported through parse_error().
 *
 * Example:
 * @code
 * auton::AutonRoutine routine{"static/routine.jerry.io.txt"};
 * auton::AutonQueue queue(routine);
 * if (queue.valid()) {
 *     queue.run_all(*drivetrain);
 * }
 * @endcode
 */
class AutonQueue {
 public:
    /**
     * Load the routine: parse its path when supplied, then append any actions.
     */
    explicit AutonQueue(const AutonRoutine& routine);

    /** True when the routine loaded and produced at least one queued step. */
    bool valid() const;

    /** Parser error details. code is None after a successful parse. */
    const path::ParseError& parse_error() const;

    /** Invalid path-position action configuration, if any. */
    const std::string& configuration_error() const;

    /** Routine name, or the parsed path name when no override was supplied. */
    const std::string& name() const;

    /** Add a drive command to the back of the queue. */
    void push(const DriveToPoseCall& call);

    /** Add a callable step to the back of the queue. */
    void push(AutonAction action);

    /** Remove the next step without blocking. */
    bool try_pop(AutonStep& out);

    /**
     * Wait up to timeout_ms for a step and remove it.
     * A timeout of zero polls once.
     */
    bool wait_pop(AutonStep& out, std::uint32_t timeout_ms);

    /**
     * Remove the next step only when it is a drive command.
     * @return false when the queue is empty or the next step is a callable.
     */
    bool try_pop(DriveToPoseCall& out);

    /**
     * Wait up to timeout_ms for a drive command at the front of the queue.
     * A timeout of zero polls once. Callable steps are not skipped.
     */
    bool wait_pop(DriveToPoseCall& out, std::uint32_t timeout_ms);

    /** Number of steps currently queued. */
    std::size_t size() const;

    /** Whether the queue currently contains no steps. */
    bool empty() const;

    /** Discard all queued steps. */
    void clear();

    /**
     * Pop and execute one step.
     * @return true when a step was executed; false when the queue was empty.
     */
    bool run_next(drive::Drivetrain& drivetrain);

    /**
     * Pop and execute steps until the queue is empty.
     * @return Number of steps executed.
     */
    std::size_t run_all(drive::Drivetrain& drivetrain);

 private:
    mutable pros::Mutex mutex_;
    std::deque<AutonStep> queue_;
    std::string name_;
    path::ParseError parse_error_;
    std::string configuration_error_;
    bool valid_ = false;
};

}  // namespace auton
