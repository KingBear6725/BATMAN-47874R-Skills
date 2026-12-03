#include "controller/controller.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <set>

#include "gui/log.hpp"
#include "mathlib/arithmetic/arithmetic.hpp"

namespace controller {

namespace {

const int kMinOutput = 20;
const int kMaxOutput = 127;
const double kSmoothingCurve = 0.0;

}  // namespace

Controller::Controller(pros::Controller& input, Drivetrain& drivetrain,
                       int deadzone,
                       pros::controller_analog_e_t forward_axis,
                       pros::controller_analog_e_t rotation_axis)
    : input_(input),
      drivetrain_(drivetrain),
      deadzone_(std::max(0, std::min(deadzone, kMaxOutput - 1))),
      frozen_(false),
      forward_(0),
      rotation_(0),
      steering_weight_(0.5),
      forward_axis_(forward_axis),
      rotation_axis_(rotation_axis),
      button_down_(),
      button_up_(),
      button_states_(),
      async_button_down_(),
      async_cancelled_(),
      async_running_(),
      async_toggles_(),
      async_button_press_(),
      async_press_running_(),
      async_press_group_(),
      async_press_groups_(),
      prev_time_(pros::millis()) {}

void Controller::on_button_down(pros::controller_digital_e_t button,
                                const std::function<void()>& callback) {
  cancel_async_button(button);
  remove_toggle(button);
  cancel_press_button(button);
  button_down_[button] = callback;
}

void Controller::on_button_down_async(
    pros::controller_digital_e_t button,
    const std::function<void(const std::atomic<bool>&)>& callback) {
  cancel_async_button(button);
  remove_toggle(button);
  cancel_press_button(button);
  button_down_.erase(button);
  async_button_down_[button] = callback;
  async_cancelled_[button] = std::make_shared<std::atomic<bool> >(false);
  async_running_[button] = std::make_shared<std::atomic<bool> >(false);
}

void Controller::on_button_toggle_async(
    pros::controller_digital_e_t button,
    const std::function<void(const std::atomic<bool>&)>& callback,
    const std::function<void()>& stop_callback) {
  cancel_async_button(button);
  remove_toggle(button);
  cancel_press_button(button);
  button_down_.erase(button);
  button_up_.erase(button);
  async_toggles_[button] =
      std::make_shared<AsyncToggleState>(callback, stop_callback);
}

void Controller::on_button_press_async(
    pros::controller_digital_e_t button,
    const std::function<void(const std::atomic<bool>&)>& callback, int group) {
  cancel_async_button(button);
  remove_toggle(button);
  cancel_press_button(button);
  button_down_.erase(button);
  button_up_.erase(button);
  async_button_press_[button] = callback;
  async_press_running_[button] =
      std::make_shared<std::atomic<bool> >(false);
  async_press_group_[button] = group;
  if (async_press_groups_.find(group) == async_press_groups_.end()) {
    async_press_groups_[group] =
        std::make_shared<AsyncPressGroupState>();
  }
}

void Controller::on_button_up(pros::controller_digital_e_t button,
                              const std::function<void()>& callback) {
  remove_toggle(button);
  cancel_press_button(button);
  button_up_[button] = callback;
}

void Controller::bind_robot_controls(robot::RobotOneControls& controls) {
  on_button_down(pros::E_CONTROLLER_DIGITAL_R1, [&controls]() {
    if (controls.stop_persistent_intake) {
      controls.stop_persistent_intake();
    }
    if (controls.intake_in) {
      controls.intake_in();
    }
  });
  on_button_up(pros::E_CONTROLLER_DIGITAL_R1, [&controls]() {
    if (controls.intake_stop) {
      controls.intake_stop();
    }
    if (controls.start_persistent_intake) {
      controls.start_persistent_intake();
    }
  });

  on_button_down(pros::E_CONTROLLER_DIGITAL_R2, [&controls]() {
    if (controls.stop_persistent_intake) {
      controls.stop_persistent_intake();
    }
    if (controls.intake_out) {
      controls.intake_out();
    }
  });
  on_button_up(pros::E_CONTROLLER_DIGITAL_R2, [&controls]() {
    if (controls.intake_stop) {
      controls.intake_stop();
    }
  });

  on_button_down(pros::E_CONTROLLER_DIGITAL_L1, [&controls]() {
    if (controls.lift_up) {
      controls.lift_up();
    }
  });
  on_button_up(pros::E_CONTROLLER_DIGITAL_L1, [&controls]() {
    if (controls.lift_stop) {
      controls.lift_stop();
    }
  });

  on_button_down(pros::E_CONTROLLER_DIGITAL_L2, [&controls]() {
    if (controls.lift_down) {
      controls.lift_down();
    }
  });
  on_button_up(pros::E_CONTROLLER_DIGITAL_L2, [&controls]() {
    if (controls.lift_stop) {
      controls.lift_stop();
    }
  });

  on_button_toggle_async(
      pros::E_CONTROLLER_DIGITAL_UP,
      [&controls](const std::atomic<bool>& cancelled) {
        if (controls.roller_up2) {
          controls.roller_up2(cancelled);
        }
      },
      [&controls]() {
        if (controls.roller_up2_stop) {
          controls.roller_up2_stop();
        }
      });

  on_button_toggle_async(
      pros::E_CONTROLLER_DIGITAL_RIGHT,
      [&controls](const std::atomic<bool>& cancelled) {
        if (controls.roller_up) {
          controls.roller_up(cancelled);
        }
      },
      [&controls]() {
        if (controls.roller_stop) {
          controls.roller_stop();
        }
      });

  on_button_toggle_async(
      pros::E_CONTROLLER_DIGITAL_DOWN,
      [&controls](const std::atomic<bool>&) {
        if (controls.roller_down) {
          controls.roller_down();
        }
      },
      [&controls]() {
        if (controls.roller_stop) {
          controls.roller_stop();
        }
      });

  on_button_down(pros::E_CONTROLLER_DIGITAL_B, [&controls]() {
    if (controls.disengage_stack) {
      controls.disengage_stack();
    }
  });
  on_button_up(pros::E_CONTROLLER_DIGITAL_B, [&controls]() {
    if (controls.stop_disengage_stack) {
      controls.stop_disengage_stack();
    }
  });
  on_button_press_async(
      pros::E_CONTROLLER_DIGITAL_Y,
      [&controls](const std::atomic<bool>& cancelled) {
        if (controls.pickup_stand) {
          controls.pickup_stand(cancelled);
        }
      });
}

void Controller::bind_robot_controls(robot::RobotTwoControls& controls) {
  // R1 opens the claw fully and R2 closes it fully. Both actions share a
  // group, so pressing one cancels the other. Releasing a button does not
  // cancel the move.
  constexpr int kClawActionGroup = 1;
  on_button_press_async(
      pros::E_CONTROLLER_DIGITAL_R1,
      [&controls](const std::atomic<bool>& cancelled) {
        if (controls.claw_open) {
          controls.claw_open(cancelled);
        }
      },
      kClawActionGroup);
  on_button_press_async(
      pros::E_CONTROLLER_DIGITAL_R2,
      [&controls](const std::atomic<bool>& cancelled) {
        if (controls.claw_close) {
          controls.claw_close(cancelled);
        }
      },
      kClawActionGroup);

  on_button_down(pros::E_CONTROLLER_DIGITAL_L1, [&controls]() {
    if (controls.arm_up) {
      controls.arm_up();
    }
  });
  on_button_up(pros::E_CONTROLLER_DIGITAL_L1, [&controls]() {
    if (controls.arm_stop) {
      controls.arm_stop();
    }
  });

  on_button_down(pros::E_CONTROLLER_DIGITAL_L2, [&controls]() {
    if (controls.arm_down) {
      controls.arm_down();
    }
  });
  on_button_up(pros::E_CONTROLLER_DIGITAL_L2, [&controls]() {
    if (controls.arm_stop) {
      controls.arm_stop();
    }
  });

  on_button_down(pros::E_CONTROLLER_DIGITAL_RIGHT, [&controls]() {
    if (controls.lift_up) {
      controls.lift_up();
    }
  });
  on_button_up(pros::E_CONTROLLER_DIGITAL_RIGHT, [&controls]() {
    if (controls.lift_stop) {
      controls.lift_stop();
    }
  });

  on_button_down(pros::E_CONTROLLER_DIGITAL_DOWN, [&controls]() {
    if (controls.lift_down) {
      controls.lift_down();
    }
  });
  on_button_up(pros::E_CONTROLLER_DIGITAL_DOWN, [&controls]() {
    if (controls.lift_stop) {
      controls.lift_stop();
    }
  });
  on_button_down(pros::E_CONTROLLER_DIGITAL_Y, [&controls]() {
    controls.diddle();
  });
  on_button_up(pros::E_CONTROLLER_DIGITAL_Y, [&controls]() {
    controls.undiddle();
  });
}

void Controller::poll() {
  if (frozen_) {
    prev_time_ = pros::millis();
    return;
  }

  const std::uint32_t now = pros::millis();
  const double dt = static_cast<double>(now - prev_time_);

  forward_ = smooth_analog_input(input_.get_analog(forward_axis_));
  rotation_ = smooth_analog_input(input_.get_analog(rotation_axis_));

  poll_buttons();

  // A button callback may have frozen the controller. set_frozen() already
  // stopped the drivetrain; do not immediately command it again this poll.
  if (frozen_) {
    prev_time_ = now;
    return;
  }

  const double steering_scale =
      1.0 - steering_weight_ *
                (static_cast<double>(std::abs(rotation_)) / kMaxOutput);
  forward_ = static_cast<int32_t>(static_cast<double>(forward_) *
                                  steering_scale);
  update_drivetrain(dt);
  prev_time_ = now;
}

void Controller::set_frozen(bool frozen) {
  frozen_ = frozen;
  if (frozen_) {
    forward_ = 0;
    rotation_ = 0;
    drivetrain_.stop();

    for (std::map<pros::controller_digital_e_t,
                  std::shared_ptr<std::atomic<bool> > >::iterator it =
             async_cancelled_.begin();
         it != async_cancelled_.end(); ++it) {
      it->second->store(true);
    }

    for (std::map<pros::controller_digital_e_t,
                  std::shared_ptr<AsyncToggleState> >::iterator it =
             async_toggles_.begin();
         it != async_toggles_.end(); ++it) {
      const std::shared_ptr<AsyncToggleState> state = it->second;
      if (state->active.exchange(false)) {
        state->generation.fetch_add(1);
        state->cancelled->store(true);
        if (state->stop_action) {
          state->stop_action();
        }
      }
    }

    for (std::map<int, std::shared_ptr<AsyncPressGroupState> >::iterator it =
             async_press_groups_.begin();
         it != async_press_groups_.end(); ++it) {
      it->second->cancelled->store(true);
    }
  } else {
    // Do not pass the frozen interval to the drivetrain as one huge dt.
    prev_time_ = pros::millis();
  }
}

bool Controller::frozen() const {
  return frozen_;
}

void Controller::set_steering_weight(double weight) {
  steering_weight_ = math::clamp(weight, 0.0, 1.0);
}

void Controller::poll_buttons() {
  std::set<pros::controller_digital_e_t> buttons;
  for (std::map<pros::controller_digital_e_t,
                std::function<void()> >::const_iterator it =
           button_down_.begin();
       it != button_down_.end(); ++it) {
    buttons.insert(it->first);
  }
  for (std::map<pros::controller_digital_e_t,
                std::function<void()> >::const_iterator it = button_up_.begin();
       it != button_up_.end(); ++it) {
    buttons.insert(it->first);
  }
  for (std::map<
           pros::controller_digital_e_t,
           std::function<void(const std::atomic<bool>&)> >::const_iterator it =
           async_button_down_.begin();
       it != async_button_down_.end(); ++it) {
    buttons.insert(it->first);
  }
  for (std::map<pros::controller_digital_e_t,
                std::shared_ptr<AsyncToggleState> >::const_iterator it =
           async_toggles_.begin();
       it != async_toggles_.end(); ++it) {
    buttons.insert(it->first);
  }
  for (std::map<
           pros::controller_digital_e_t,
           std::function<void(const std::atomic<bool>&)> >::const_iterator it =
           async_button_press_.begin();
       it != async_button_press_.end(); ++it) {
    buttons.insert(it->first);
  }

  for (std::set<pros::controller_digital_e_t>::const_iterator it =
           buttons.begin();
       it != buttons.end(); ++it) {
    // A previous callback (or another task) may have frozen the controller.
    // Do not start any new actions until polling resumes.
    if (frozen_) {
      return;
    }

    const pros::controller_digital_e_t button = *it;
    const bool is_pressed = input_.get_digital(button) != 0;
    const bool was_pressed = button_states_[button];

    if (is_pressed) {
      const std::map<pros::controller_digital_e_t,
                     std::shared_ptr<AsyncToggleState> >::const_iterator
          toggle = async_toggles_.find(button);
      if (toggle != async_toggles_.end()) {
        if (!was_pressed) {
          handle_toggle_press(toggle->second);
        }
        button_states_[button] = true;
        continue;
      }

      const std::map<
          pros::controller_digital_e_t,
          std::function<void(const std::atomic<bool>&)> >::const_iterator
          async_callback = async_button_down_.find(button);
      if (async_callback != async_button_down_.end()) {
        if (!was_pressed) {
          start_async_action(button, async_callback->second);
        }
      } else {
        const std::map<
            pros::controller_digital_e_t,
            std::function<void(const std::atomic<bool>&)> >::const_iterator
            press_callback = async_button_press_.find(button);
        if (press_callback != async_button_press_.end()) {
          if (!was_pressed) {
            start_press_action(button, press_callback->second);
          }
        } else {
          const std::map<pros::controller_digital_e_t,
                         std::function<void()> >::const_iterator callback =
              button_down_.find(button);
          if (callback != button_down_.end()) {
            callback->second();
          }
        }
      }
    } else if (was_pressed) {
      const std::map<pros::controller_digital_e_t,
                     std::shared_ptr<std::atomic<bool> > >::const_iterator
          cancellation = async_cancelled_.find(button);
      if (cancellation != async_cancelled_.end()) {
        cancellation->second->store(true);
      }

      const std::map<pros::controller_digital_e_t,
                     std::function<void()> >::const_iterator callback =
          button_up_.find(button);
      if (callback != button_up_.end()) {
        callback->second();
      }
    }

    button_states_[button] = is_pressed;
  }
}

void Controller::cancel_async_button(pros::controller_digital_e_t button) {
  const std::map<pros::controller_digital_e_t,
                 std::shared_ptr<std::atomic<bool> > >::iterator cancellation =
      async_cancelled_.find(button);
  if (cancellation != async_cancelled_.end()) {
    cancellation->second->store(true);
  }
  async_button_down_.erase(button);
  async_cancelled_.erase(button);
  async_running_.erase(button);
}

void Controller::cancel_press_button(pros::controller_digital_e_t button) {
  const std::map<pros::controller_digital_e_t, int>::const_iterator group_id =
      async_press_group_.find(button);
  if (group_id != async_press_group_.end()) {
    const std::map<int, std::shared_ptr<AsyncPressGroupState> >::iterator group =
        async_press_groups_.find(group_id->second);
    if (group != async_press_groups_.end()) {
      group->second->cancelled->store(true);
    }
  }
  async_button_press_.erase(button);
  async_press_running_.erase(button);
  async_press_group_.erase(button);
}

void Controller::remove_toggle(pros::controller_digital_e_t button) {
  const std::map<pros::controller_digital_e_t,
                 std::shared_ptr<AsyncToggleState> >::iterator toggle =
      async_toggles_.find(button);
  if (toggle == async_toggles_.end()) {
    return;
  }

  const std::shared_ptr<AsyncToggleState> state = toggle->second;
  if (state->active.exchange(false)) {
    state->generation.fetch_add(1);
    state->cancelled->store(true);
    if (state->stop_action) {
      state->stop_action();
    }
  }
  async_toggles_.erase(toggle);
}

void Controller::handle_toggle_press(
    const std::shared_ptr<AsyncToggleState>& state) {
  if (state->active.exchange(false)) {
    state->generation.fetch_add(1);
    state->cancelled->store(true);
    if (state->stop_action) {
      state->stop_action();
    }
    return;
  }

  state->generation.fetch_add(1);
  state->active.store(true);

  bool expected = false;
  if (!state->running.compare_exchange_strong(expected, true)) {
    // A task is already winding down. Its loop will observe the active flag
    // and run the action again for this press.
    return;
  }

  const pros::task_t task = pros::Task::create(
      [state]() { run_toggle_task(state); }, "Controller toggle");
  if (task == nullptr) {
    state->active.store(false);
    state->running.store(false);
    debug::log::error("Failed to start asynchronous controller toggle.");
  }
}

void Controller::start_async_action(
    pros::controller_digital_e_t button,
    const std::function<void(const std::atomic<bool>&)>& action) {
  const std::map<pros::controller_digital_e_t,
                 std::shared_ptr<std::atomic<bool> > >::const_iterator
      cancellation = async_cancelled_.find(button);
  const std::map<pros::controller_digital_e_t,
                 std::shared_ptr<std::atomic<bool> > >::const_iterator running =
      async_running_.find(button);
  if (cancellation == async_cancelled_.end() ||
      running == async_running_.end()) {
    debug::log::error("Asynchronous controller action is missing its state.");
    return;
  }

  const std::shared_ptr<std::atomic<bool> > cancelled = cancellation->second;
  const std::shared_ptr<std::atomic<bool> > is_running = running->second;
  bool expected = false;
  if (!is_running->compare_exchange_strong(expected, true)) {
    return;
  }

  cancelled->store(false);
  const pros::task_t task = pros::Task::create(
      [action, cancelled, is_running]() {
        if (action) {
          action(*cancelled);
        }
        is_running->store(false);
      },
      "Controller action");
  if (task == nullptr) {
    is_running->store(false);
    debug::log::error("Failed to start asynchronous controller action.");
  }
}

void Controller::start_press_action(
    pros::controller_digital_e_t button,
    const std::function<void(const std::atomic<bool>&)>& action) {
  const std::map<pros::controller_digital_e_t, int>::const_iterator group_id =
      async_press_group_.find(button);
  if (group_id == async_press_group_.end()) {
    debug::log::error("Asynchronous press action is missing its group.");
    return;
  }

  const std::map<int, std::shared_ptr<AsyncPressGroupState> >::iterator group =
      async_press_groups_.find(group_id->second);
  if (group == async_press_groups_.end()) {
    debug::log::error("Asynchronous press action is missing its state.");
    return;
  }

  const std::map<pros::controller_digital_e_t,
                 std::shared_ptr<std::atomic<bool> > >::const_iterator running =
      async_press_running_.find(button);
  if (running == async_press_running_.end()) {
    debug::log::error(
        "Asynchronous press action is missing its running state.");
    return;
  }

  const std::shared_ptr<std::atomic<bool> > is_running = running->second;
  bool expected = false;
  if (!is_running->compare_exchange_strong(expected, true)) {
    return;
  }

  // Cancel the previous action in this group. Each action gets a fresh token
  // so cancelling the old task cannot cancel the new one.
  group->second->cancelled->store(true);
  const std::shared_ptr<std::atomic<bool> > cancelled =
      std::make_shared<std::atomic<bool> >(false);
  group->second->cancelled = cancelled;

  const pros::task_t task = pros::Task::create(
      [action, cancelled, is_running]() {
        if (action) {
          action(*cancelled);
        }
        is_running->store(false);
      },
      "Controller press");
  if (task == nullptr) {
    is_running->store(false);
    debug::log::error("Failed to start asynchronous controller press action.");
  }
}

void Controller::run_toggle_task(
    const std::shared_ptr<AsyncToggleState>& state) {
  while (true) {
    if (!state->active.load()) {
      if (release_and_reacquire(state)) {
        continue;
      }
      return;
    }

    const std::uint32_t generation = state->generation.load();
    state->cancelled->store(false);
    if (!state->active.load()) {
      if (release_and_reacquire(state)) {
        continue;
      }
      return;
    }

    if (state->action) {
      state->action(*state->cancelled);
    }

    if (!state->active.load()) {
      if (release_and_reacquire(state)) {
        continue;
      }
      return;
    }

    if (generation == state->generation.load() &&
        !state->cancelled->load()) {
      state->running.store(false);
      if (state->active.load() &&
          generation != state->generation.load()) {
        bool expected = false;
        if (state->running.compare_exchange_strong(expected, true)) {
          continue;
        }
      }

      // The action finished on its own, so the toggle is no longer "on".
      // Reset it so the next press runs the action again instead of only
      // switching off an action that already finished.
      state->active.store(false);
      return;
    }
  }
}

bool Controller::release_and_reacquire(
    const std::shared_ptr<AsyncToggleState>& state) {
  state->running.store(false);
  if (!state->active.load()) {
    return false;
  }
  bool expected = false;
  return state->running.compare_exchange_strong(expected, true);
}

void Controller::update_drivetrain(double dt) {
  drivetrain_.drive(math::clamp(static_cast<double>(forward_), -127.0, 127.0),
                    math::clamp(static_cast<double>(rotation_), -127.0, 127.0),
                    dt);
}

int32_t Controller::smooth_analog_input(int32_t input) const {
  const int32_t magnitude = std::abs(input);
  // The deadzone is applied to the raw reading, before the response curve.
  // Applying it afterwards cannot work: the curve maps every non-zero reading
  // to at least kMinOutput, so a stick that is still inside the deadzone would
  // command real power and the robot would creep.
  if (magnitude <= deadzone_) {
    return 0;
  }

  const double range = static_cast<double>(kMaxOutput - deadzone_);
  const double normalized =
      range > 0.0 ? (static_cast<double>(magnitude) - deadzone_) / range : 1.0;
  const double clamped = math::clamp(normalized, 0.0, 1.0);
  const double smoothed =
      kMinOutput +
      (kMaxOutput - kMinOutput) *
          ((1.0 - kSmoothingCurve) * math::sqr(clamped) +
           kSmoothingCurve * clamped);
  return static_cast<int32_t>(math::sign(static_cast<int>(input)) * smoothed);
}

}  // namespace controller
