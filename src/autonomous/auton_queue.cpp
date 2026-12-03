#include "autonomous/path_parser.hpp"
#include "autonomous/auton_queue.hpp"

#include <cmath>
#include <utility>

#include "drivetrain/drivetrain.hpp"

namespace auton {

namespace {

class ScopedLock {
 public:
    explicit ScopedLock(pros::Mutex& mutex) : mutex_(mutex) { mutex_.take(); }
    ~ScopedLock() { mutex_.give(); }

    ScopedLock(const ScopedLock&) = delete;
    ScopedLock& operator=(const ScopedLock&) = delete;

 private:
    pros::Mutex& mutex_;
};

// PATH.JERRYIO headings are degrees clockwise from +Y (north). Drivetrain
// poses use radians counterclockwise from +X (east), so north is pi/2.
math::angle<> pose_heading_from_path(
    math::angle<math::AngleUnits::DEGREES> path_heading_degrees) {
    double heading =
        math::PI / 2.0 -
        path_heading_degrees.get_value() * math::PI / 180.0;
    heading = std::fmod(heading, math::TAU);
    if (heading < 0.0) heading += math::TAU;
    return math::angle<>(heading);
}

math::powerunit<math::PowerUnits::RAW_VOLTAGE> command_speed_for(
    const path::PathPoint& point, const AutonQueueOptions& options) {
    const double speed =
        point.speed.get_value() > 0.0
            ? point.speed.get_value() * options.speed_scale
            : options.default_max_speed.get_value();
    return math::clamp(speed, 0.0, 127.0);
}

}  // namespace

AutonRoutine::AutonRoutine(std::string routine_path)
    : path(std::move(routine_path)) {}

AutonRoutine::AutonRoutine(std::vector<Action> routine_actions)
    : actions(std::move(routine_actions)) {}

AutonRoutine::AutonRoutine(std::initializer_list<Action> routine_actions)
    : actions(routine_actions) {}

AutonRoutine AutonRoutine::from_path_text(std::string routine_text) {
    AutonRoutine routine;
    routine.path_contents = std::move(routine_text);
    routine.path_is_text = true;
    return routine;
}

AutonRoutine& AutonRoutine::set_backwards(bool backwards) {
    options.backwards = backwards;
    for (std::vector<std::shared_ptr<const AutonRoutine>>::iterator it =
             concatenated_routines.begin();
         it != concatenated_routines.end(); ++it) {
        if (!*it) continue;

        AutonRoutine part = **it;
        part.set_backwards(backwards);
        *it = std::make_shared<const AutonRoutine>(std::move(part));
    }
    return *this;
}

AutonRoutine& AutonRoutine::operator+=(const AutonRoutine& other) {
    concatenated_routines.push_back(
        std::make_shared<const AutonRoutine>(other));
    return *this;
}

AutonRoutine operator+(AutonRoutine first, const AutonRoutine& second) {
    first += second;
    return first;
}

void DriveToPoseCall::drive_to_pose(drive::Drivetrain& drivetrain) const {
    if (motion_backend == MotionBackend::LEMLIB) {
        drivetrain.lemlib_move_to_pose(
            pose, timeout, max_speed, dlead, position_tolerance, backwards,
            speed_override);
        return;
    }

    drivetrain.move_to_pose(pose, dlead, position_tolerance,
                            heading_tolerance, close_distance, timeout,
                            stall_timeout, max_speed, backwards,
                            speed_override);
}

AutonStep::AutonStep(const DriveToPoseCall& call)
    : type(Type::DriveToPose), drive(call) {}

AutonStep::AutonStep(AutonAction routine_action)
    : type(Type::Action), action(std::move(routine_action)) {}

void AutonStep::execute(drive::Drivetrain& drivetrain) const {
    if (type == Type::Action) {
        if (action) action();
        return;
    }

    drive.drive_to_pose(drivetrain);
}

AutonQueue::AutonQueue(const AutonRoutine& routine) : name_(routine.name) {
    bool loaded = false;

    std::function<bool(const AutonRoutine&)> append_routine;
    append_routine = [&](const AutonRoutine& part) {
        path::ParsedPath parsed;
        if (part.path_is_text || !part.path.empty()) {
            const bool path_loaded =
                part.path_is_text
                    ? path::JerryIOPathParser::parse_text(
                          part.path_contents, parsed, &parse_error_,
                          part.parse_options)
                    : path::JerryIOPathParser::parse_file(
                          part.path, parsed, &parse_error_,
                          part.parse_options);
            if (!path_loaded) {
                return false;
            }

            if (name_.empty()) name_ = parsed.name;
        }

        for (std::vector<AutonActionAtPathPosition>::const_iterator it =
                 part.actions_at_path_positions.begin();
             it != part.actions_at_path_positions.end(); ++it) {
            if (it->action && it->point_index > parsed.points.size()) {
                configuration_error_ =
                    "Autonomous action path position is out of range.";
                return false;
            }
        }

        for (std::size_t i = 0; i <= parsed.points.size(); ++i) {
            for (std::vector<AutonActionAtPathPosition>::const_iterator it =
                     part.actions_at_path_positions.begin();
                 it != part.actions_at_path_positions.end(); ++it) {
                if (it->action && it->point_index == i) {
                    queue_.push_back(AutonStep(it->action));
                    loaded = true;
                }
            }

            if (i == parsed.points.size()) break;

            const path::PathPoint& point = parsed.points[i];

            DriveToPoseCall call;
            call.pose.position = math::Point(point.x, point.y);
            call.pose.heading = pose_heading_from_path(point.heading);
            call.max_speed = command_speed_for(point, part.options);
            call.dlead = part.options.dlead;
            call.position_tolerance = part.options.position_tolerance;
            call.heading_tolerance = part.options.heading_tolerance;
            call.close_distance = part.options.close_distance;
            call.timeout = part.options.timeout;
            call.stall_timeout = part.options.stall_timeout;
            call.backwards = part.options.backwards;
            call.speed_override = -1.0;
            call.motion_backend = part.options.motion_backend;
            call.point_index = i;
            call.path_speed = point.speed;

            queue_.push_back(AutonStep(call));
            loaded = true;
        }

        for (std::vector<AutonAction>::const_iterator it = part.actions.begin();
             it != part.actions.end(); ++it) {
            if (!*it) continue;

            queue_.push_back(AutonStep(*it));
            loaded = true;
        }

        for (std::vector<std::shared_ptr<const AutonRoutine>>::const_iterator
                 it = part.concatenated_routines.begin();
             it != part.concatenated_routines.end(); ++it) {
            if (*it && !append_routine(**it)) return false;
        }

        return true;
    };

    if (!append_routine(routine)) {
        queue_.clear();
        return;
    }

    valid_ = loaded && !queue_.empty();
}

bool AutonQueue::valid() const { return valid_; }

const path::ParseError& AutonQueue::parse_error() const {
    return parse_error_;
}

const std::string& AutonQueue::configuration_error() const {
    return configuration_error_;
}

const std::string& AutonQueue::name() const { return name_; }

void AutonQueue::push(const DriveToPoseCall& call) {
    ScopedLock lock(mutex_);
    queue_.push_back(AutonStep(call));
}

void AutonQueue::push(AutonAction action) {
    if (!action) return;

    ScopedLock lock(mutex_);
    queue_.push_back(AutonStep(std::move(action)));
}

bool AutonQueue::try_pop(AutonStep& out) {
    ScopedLock lock(mutex_);
    if (queue_.empty()) return false;

    out = std::move(queue_.front());
    queue_.pop_front();
    return true;
}

bool AutonQueue::wait_pop(AutonStep& out, std::uint32_t timeout_ms) {
    const std::uint32_t start = pros::millis();

    for (;;) {
        if (try_pop(out)) return true;
        if (timeout_ms == 0) return false;

        const std::uint32_t elapsed = pros::millis() - start;
        if (elapsed >= timeout_ms) return false;

        pros::delay(1);
    }
}

bool AutonQueue::try_pop(DriveToPoseCall& out) {
    ScopedLock lock(mutex_);
    if (queue_.empty() ||
        queue_.front().type != AutonStep::Type::DriveToPose) {
        return false;
    }

    out = queue_.front().drive;
    queue_.pop_front();
    return true;
}

bool AutonQueue::wait_pop(DriveToPoseCall& out, std::uint32_t timeout_ms) {
    const std::uint32_t start = pros::millis();

    for (;;) {
        if (try_pop(out)) return true;
        if (timeout_ms == 0) return false;

        const std::uint32_t elapsed = pros::millis() - start;
        if (elapsed >= timeout_ms) return false;

        pros::delay(1);
    }
}

std::size_t AutonQueue::size() const {
    ScopedLock lock(mutex_);
    return queue_.size();
}

bool AutonQueue::empty() const {
    ScopedLock lock(mutex_);
    return queue_.empty();
}

void AutonQueue::clear() {
    ScopedLock lock(mutex_);
    queue_.clear();
}

bool AutonQueue::run_next(drive::Drivetrain& drivetrain) {
    AutonStep step;
    if (!try_pop(step)) return false;

    step.execute(drivetrain);
    return true;
}

std::size_t AutonQueue::run_all(drive::Drivetrain& drivetrain) {
    std::size_t executed = 0;
    while (run_next(drivetrain)) ++executed;
    return executed;
}

}  // namespace auton
