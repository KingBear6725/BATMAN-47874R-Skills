#pragma once

#include <atomic>
#include <functional>

#include "robot/robot_mode.hpp"
/**
 * Numeric values used by the build-time robot control selector.
 *
 * Define ACTIVE_ROBOT before including this header to select a
 * robot. The fallback keeps the current BatmanRobotCode build on Robot One.
 */
#define ROBOT_CONTROL_SCHEME_ONE 1
#define ROBOT_CONTROL_SCHEME_TWO 2

#ifndef ACTIVE_ROBOT
#define ACTIVE_ROBOT ROBOT_CONTROL_SCHEME_ONE
#endif

namespace hardware {
class MotorGroup;
}  // namespace hardware

namespace robot {

class Claw;
class Diddler;
class Intake;
class Lift;
class RollerClaw;

/** Preset controller mappings for the two Batman robots. */
enum class ControlScheme {
  ROBOT_ONE = ROBOT_CONTROL_SCHEME_ONE,
  ROBOT_TWO = ROBOT_CONTROL_SCHEME_TWO
};

/** Control scheme selected by the build configuration. */
static const ControlScheme ACTIVE_CONTROL_SCHEME =
    static_cast<ControlScheme>(ACTIVE_ROBOT);

/**
 * @brief Robot One's operator actions.
 *
 * This is a small callback table rather than a mechanism implementation. Wire
 * each action to the project's intake, lift, and roller objects before the
 * controller starts polling. An empty callback is simply ignored, which lets a
 * partially built robot use the controls it has.
 *
 * The controller owns no part of these callbacks; the object supplied to
 * bind_robot_controls() must outlive the controller.
 */
struct RobotOneControls {
  /** Run the intake inward. */
  std::function<void()> intake_in;
  /** Run the intake outward. */
  std::function<void()> intake_out;
  /** Stop the intake. */
  std::function<void()> intake_stop;

  /** Raise the lift. */
  std::function<void()> lift_up;
  /** Lower the lift. */
  std::function<void()> lift_down;
  /** Stop the lift. */
  std::function<void()> lift_stop;

  /** Move the roller to the UP2 position in a cancellable task. */
  std::function<void(const std::atomic<bool>&)> roller_up2;
  /** Stop the UP2 lift/roller movement. */
  std::function<void()> roller_up2_stop;

  /** Move the roller to the UP position in a cancellable task. */
  std::function<void(const std::atomic<bool>&)> roller_up;
  /** Move the roller to the DOWN position. */
  std::function<void()> roller_down;
  /** Stop the roller angle motor. */
  std::function<void()> roller_stop;

  /** Disengage the claw from the stack while held. */
  std::function<void()> disengage_stack;
  /** Stop the disengage-stack action on release. */
  std::function<void()> stop_disengage_stack;

  /** Start the persistent intake command. */
  std::function<void()> start_persistent_intake;
  /** Stop the persistent intake command. */
  std::function<void()> stop_persistent_intake;
  /**
   * Toggle the standing-pin roller position: first press primes engagement,
   * and the next press lowers the roller.
   */
  std::function<void(const std::atomic<bool>&)> pickup_stand;
};

/**
 * @brief Robot Two's operator actions.
 *
 * Like RobotOneControls, this is a callback table. The claw actions receive
 * the controller's cancellation flag so a new action can cancel the previous
 * one. A single press starts the move and it continues after the button is
 * released.
 */
struct RobotTwoControls {
  /** Open the claw fully in a cancellable task. */
  std::function<void(const std::atomic<bool>&)> claw_open;
  /** Close the claw fully in a cancellable task. */
  std::function<void(const std::atomic<bool>&)> claw_close;
  /** Stop the claw in its hold brake mode. */
  std::function<void()> claw_stop;

  /** Raise the arm. */
  std::function<void()> arm_up;
  /** Lower the arm. */
  std::function<void()> arm_down;
  /** Stop the arm in its hold brake mode. */
  std::function<void()> arm_stop;

  /** Raise the lift. */
  std::function<void()> lift_up;
  /** Lower the lift. */
  std::function<void()> lift_down;
  /** Stop the lift. */
  std::function<void()> lift_stop;
  /** Extends the diddler piston */
  std::function<void()> diddle;
  /** Retracts the diddler piston */
  std::function<void()> undiddle;
};

/**
 * @brief Build Robot One's control table from the project's mechanisms.
 *
 * The returned callbacks reference the supplied objects, which must outlive
 * the control table and any controller bound to it.
 */
RobotOneControls make_robot_one_controls(Intake& intake, Lift& lift,
                                         RollerClaw& roller);



RobotTwoControls make_robot_two_controls(Claw& claw,
                                         hardware::MotorGroup& arm,
                                         Lift& lift, Diddler& diddy);

}  // namespace robot
