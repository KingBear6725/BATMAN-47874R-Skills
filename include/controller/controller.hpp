#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>

#include "drivetrain/drivetrain.hpp"
#include "main.h"
#include "robot/controls.hpp"

namespace controller {

using Drivetrain = drive::Drivetrain;

/**
 * @brief Polls a PROS controller and forwards arcade input to a drivetrain.
 *
 * The controller and drivetrain are non-owning references. Button-down
 * callbacks run on every poll while held; button-up callbacks run once on the
 * transition to released. Register all callbacks before the polling task
 * starts; registration is not synchronized with poll().
 *
 * @par Example
 * @code
 * robot::RobotOneControls controls =
 *     robot::make_robot_one_controls(intake, lift, roller);
 *
 * controller::Controller controller(master, drivetrain, deadzone);
 * robot::bind_active_robot_controls(controller, controls);
 *
 * while (true) {
 *   controller.poll();
 *   roller.update();
 *   pros::delay(10);
 * }
 * @endcode
 *
 * For Robot Two, build the table with
 * robot::make_robot_two_controls(claw, arm_motors, lift, diddler) instead. Its
 * claw actions latch: one press of R1 opens fully and one press of R2 closes
 * fully, even after the button is released. Individual callbacks may also be
 * assigned by hand when only part of a robot is built.
 */
class Controller {
 public:
  /**
   * @param input Controller to read.
   * @param drivetrain Drivetrain to command.
   * @param deadzone Analog readings at or below this magnitude are ignored.
   * The deadzone is applied to the raw reading, so a stick resting inside the
   * deadzone commands no power at all.
   * @param forward_axis Analog channel used for forward input.
   * @param rotation_axis Analog channel used for steering input.
   */
  Controller(pros::Controller& input, Drivetrain& drivetrain, int deadzone = 5,
             pros::controller_analog_e_t forward_axis =
                 pros::E_CONTROLLER_ANALOG_LEFT_Y,
             pros::controller_analog_e_t rotation_axis =
                 pros::E_CONTROLLER_ANALOG_RIGHT_X);

  /** Register a callback invoked on each poll while button is held. */
  void on_button_down(pros::controller_digital_e_t button,
                      const std::function<void()>& callback);

  /**
   * Register a blocking action to run in its own PROS task on the press edge.
   * The cancellation flag is set when the button is released.
   */
  void on_button_down_async(
      pros::controller_digital_e_t button,
      const std::function<void(const std::atomic<bool>&)>& callback);

  /**
   * Toggle an asynchronous action on each button press. The stop callback runs
   * when the action is toggled off; releasing the button has no effect. When
   * the action finishes on its own, the toggle resets so the next press runs
   * the action again.
   */
  void on_button_toggle_async(
      pros::controller_digital_e_t button,
      const std::function<void(const std::atomic<bool>&)>& callback,
      const std::function<void()>& stop_callback);

  /**
   * Run a blocking action once on the press edge. Releasing the button does
   * not cancel the action. Repeated presses of the same button are ignored
   * while its action is running. Starting another action in the same group
   * cancels the previous action in that group.
   *
   * @param group Actions with the same group are mutually exclusive.
   */
  void on_button_press_async(
      pros::controller_digital_e_t button,
      const std::function<void(const std::atomic<bool>&)>& callback,
      int group = 0);

  /** Register a callback invoked once when button is released. */
  void on_button_up(pros::controller_digital_e_t button,
                    const std::function<void()>& callback);

  /** Bind Robot One's intake/lift/roller button map. */
  void bind_robot_controls(robot::RobotOneControls& controls);

  /** Bind Robot Two's one-press claw, arm, and lift button map. */
  void bind_robot_controls(robot::RobotTwoControls& controls);

  /**
   * Poll analog axes and buttons, then update drivetrain output. Call this
   * from the operator-control loop, roughly every 10-20 ms.
   */
  void poll();

  /** Stop updating while frozen; entering the frozen state stops the drive. */
  void set_frozen(bool frozen = true);

  /** Whether controller polling is currently frozen. */
  bool frozen() const;

  /** Set the fraction of forward input to reduce while steering. */
  void set_steering_weight(double weight);

 private:
  struct AsyncToggleState {
    AsyncToggleState(
        const std::function<void(const std::atomic<bool>&)>& action_callback,
        const std::function<void()>& stop_action_callback)
        : action(action_callback),
          stop_action(stop_action_callback),
          cancelled(std::make_shared<std::atomic<bool> >(false)),
          active(false),
          running(false),
          generation(0) {}

    std::function<void(const std::atomic<bool>&)> action;
    std::function<void()> stop_action;
    std::shared_ptr<std::atomic<bool> > cancelled;
    std::atomic<bool> active;
    std::atomic<bool> running;
    std::atomic<std::uint32_t> generation;
  };

  struct AsyncPressGroupState {
    AsyncPressGroupState()
        : cancelled(std::make_shared<std::atomic<bool> >(false)) {}

    std::shared_ptr<std::atomic<bool> > cancelled;
  };

  void poll_buttons();
  void update_drivetrain(double dt);
  int32_t smooth_analog_input(int32_t input) const;

  /** Cancel and forget the asynchronous action registered for a button. */
  void cancel_async_button(pros::controller_digital_e_t button);

  /** Stop and forget the toggle registered for a button. */
  void remove_toggle(pros::controller_digital_e_t button);

  /** Cancel and forget the one-shot press action registered for a button. */
  void cancel_press_button(pros::controller_digital_e_t button);

  /** Start a one-shot press action and cancel the previous group action. */
  void start_press_action(
      pros::controller_digital_e_t button,
      const std::function<void(const std::atomic<bool>&)>& action);

  /** Start or stop a toggle on its press edge. */
  void handle_toggle_press(const std::shared_ptr<AsyncToggleState>& state);

  /** Start a one-shot asynchronous action if it is not already running. */
  void start_async_action(
      pros::controller_digital_e_t button,
      const std::function<void(const std::atomic<bool>&)>& action);

  /** Body of the task that keeps a toggle action alive across restarts. */
  static void run_toggle_task(const std::shared_ptr<AsyncToggleState>& state);

  /** Release the running claim and reacquire it if the toggle is still on. */
  static bool release_and_reacquire(
      const std::shared_ptr<AsyncToggleState>& state);

  pros::Controller& input_;
  Drivetrain& drivetrain_;
  int deadzone_;
  bool frozen_;
  int32_t forward_;
  int32_t rotation_;
  double steering_weight_;
  pros::controller_analog_e_t forward_axis_;
  pros::controller_analog_e_t rotation_axis_;
  std::map<pros::controller_digital_e_t, std::function<void()> > button_down_;
  std::map<pros::controller_digital_e_t, std::function<void()> > button_up_;
  std::map<pros::controller_digital_e_t, bool> button_states_;
  std::map<pros::controller_digital_e_t,
           std::function<void(const std::atomic<bool>&)> >
      async_button_down_;
  std::map<pros::controller_digital_e_t, std::shared_ptr<std::atomic<bool> > >
      async_cancelled_;
  std::map<pros::controller_digital_e_t, std::shared_ptr<std::atomic<bool> > >
      async_running_;
  std::map<pros::controller_digital_e_t,
           std::shared_ptr<AsyncToggleState> >
      async_toggles_;
  std::map<pros::controller_digital_e_t,
           std::function<void(const std::atomic<bool>&)> >
      async_button_press_;
  std::map<pros::controller_digital_e_t, std::shared_ptr<std::atomic<bool> > >
      async_press_running_;
  std::map<pros::controller_digital_e_t, int> async_press_group_;
  std::map<int, std::shared_ptr<AsyncPressGroupState> > async_press_groups_;
  std::uint32_t prev_time_;
};

}  // namespace controller

namespace robot {

/**
 * Bind a controller to the selected robot's intake/lift/roller actions.
 *
 * The default scheme comes from ACTIVE_ROBOT. This overload
 * participates only when Robot One is selected.
 */
template <ControlScheme Scheme = ACTIVE_CONTROL_SCHEME>
void bind_active_robot_controls(controller::Controller& controller,
                                RobotOneControls& controls) {
  static_assert(Scheme == ControlScheme::ROBOT_ONE,
                "RobotOneControls requires ControlScheme::ROBOT_ONE");
  controller.bind_robot_controls(controls);
}

/**
 * Bind a controller to the selected robot's claw/arm/lift actions.
 *
 * The default scheme comes from ACTIVE_ROBOT. This overload
 * participates only when Robot Two is selected.
 */
template <ControlScheme Scheme = ACTIVE_CONTROL_SCHEME>
void bind_active_robot_controls(controller::Controller& controller,
                                RobotTwoControls& controls) {
  static_assert(Scheme == ControlScheme::ROBOT_TWO,
                "RobotTwoControls requires ControlScheme::ROBOT_TWO");
  controller.bind_robot_controls(controls);
}

}  // namespace robot
