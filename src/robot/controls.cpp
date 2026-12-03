#include "robot/controls.hpp"

#include <cstdint>
#include <memory>

#include "pros/motors.h"
#include "hardware/motor.hpp"
#include "gui/log.hpp"
#include "robot/claw.hpp"
#include "robot/intake.hpp"
#include "robot/lift.hpp"
#include "robot/diddler.hpp"

namespace robot {

namespace {

/** Lift travel at which a downward move flips the roller out of the way. */
const double kLiftFlipTriggerTravel = 75.0;

/** Lift height used before the roller moves to an up position. */
const double kRollerLiftClearance = 200.0;

/** Speed used by the roller positioning moves. */
const double kRollerSpeed = 100.0;

/** Intake speed while holding a standing pin. */
const double kPickupStandIntakeSpeed = 100.0;

/** Speed used by the claw's encoder-targeted open/close moves. */
const double kClawSpeed = 50.0;

/** Fully raised roller angle used by the standing-pin pickup. */
const double kRollerUpPosition = 117.5;

/** Drop from the raised position that engages the top of a standing pin. */
const double kRollerEngageHeight = 112.5;

const double kRollerGripPosition = 62.5;

/** Arm command used while the arm button is held. */
const double kArmSpeed = 100.0;

bool lock_pickup_stand(std::atomic_flag& lock,
                       const std::atomic<bool>& cancelled) {
  while (lock.test_and_set(std::memory_order_acquire)) {
    if (cancelled.load()) {
      return false;
    }
    pros::delay(1);
  }
  return true;
}

class PickupStandLock {
 public:
  explicit PickupStandLock(std::atomic_flag& lock) : lock_(lock), owns_(false) {}

  ~PickupStandLock() {
    if (owns_) {
      lock_.clear(std::memory_order_release);
    }
  }

  bool acquire(const std::atomic<bool>& cancelled) {
    owns_ = lock_pickup_stand(lock_, cancelled);
    return owns_;
  }

 private:
  std::atomic_flag& lock_;
  bool owns_;
};

void run_pickup_stand(RollerClaw& roller, bool& primed,
                      const std::atomic<bool>& cancelled) {
  if (cancelled.load()) {
    return;
  }

  if (primed) {
    if (roller.spin_to(127, kRollerGripPosition, cancelled)) {
      if (cancelled.load()) {
        return;
      }

      roller.stop_persistent_intake();
      roller.intake(127);
      const std::uint32_t intake_start = pros::millis();
      while (pros::millis() - intake_start < 500 && !cancelled.load()) {
        pros::delay(10);
      }
      if (cancelled.load()) {
        roller.stopr();
        roller.start_persistent_intake(30);
        return;
      }

      roller.stopr();
      roller.start_persistent_intake();
      if (roller.spin_to(127, 90, cancelled)) {
        if (!cancelled.load()) {
          primed = false;
        }
      } else if (!cancelled.load()) {
        debug::log::warn(
            "Standing-pin pickup did not reach its return height.");
      }
    } else if (!cancelled.load()) {
      debug::log::warn("Standing-pin pickup did not reach its grip height.");
    }
  } else {
    if (roller.spin_to(127, kRollerEngageHeight, cancelled)) {
      if (!cancelled.load()) {
        roller.start_persistent_intake(20);
        primed = true;
        debug::log::print(
            "Standing-pin engagement reached; persistent intake started.");
      }
    } else if (!cancelled.load()) {
      debug::log::warn(
          "Standing-pin pickup did not reach its engagement height.");
    }
  }
}

}  // namespace

RobotOneControls make_robot_one_controls(Intake& intake, Lift& lift,
                                         RollerClaw& roller) {
  RobotOneControls controls;
  const std::shared_ptr<bool> lift_flip_armed =
      std::make_shared<bool>(false);
  const std::shared_ptr<bool> pickup_stand_primed =
      std::make_shared<bool>(false);
  const std::shared_ptr<std::atomic_flag> pickup_stand_lock =
      std::make_shared<std::atomic_flag>();

  controls.intake_in = [&intake, &roller]() {
    intake.in();
    roller.intake();
  };
  controls.intake_out = [&intake, &roller]() {
    intake.out();
    roller.outtake();
  };
  controls.intake_stop = [&intake, &roller]() {
    intake.stop();
    roller.stopr();
  };

  controls.lift_up = [&lift, lift_flip_armed]() {
    lift.up();
    if (lift.position_from_start() > kLiftFlipTriggerTravel) {
      *lift_flip_armed = true;
    }
  };
  controls.lift_down = [&lift, &roller, lift_flip_armed]() {
    lift.down();
    /*
    if (*lift_flip_armed &&
        lift.position_from_start() <= kLiftFlipTriggerTravel) {
      roller.flip_up_then_down();
      *lift_flip_armed = false;
    }
    */
  };
  controls.lift_stop = [&lift]() { lift.stop(); };

  controls.roller_up2 = [&lift, &roller](const std::atomic<bool>& cancelled) {
    if (cancelled.load()) {
      return;
    }
    if (lift.pos() < kRollerLiftClearance &&
        !lift.up_to(kRollerLiftClearance, kRollerSpeed, 10000, 500,
                    &cancelled)) {
      return;
    }
    if (!cancelled.load()) {
      roller.upf(kRollerSpeed, cancelled);
    }
  };
  controls.roller_up2_stop = [&lift, &roller]() {
    lift.stop();
    roller.stopa();
  };

  controls.roller_up = [&lift, &roller](const std::atomic<bool>& cancelled) {
    if (cancelled.load()) {
      return;
    }
    if (lift.pos() < kRollerLiftClearance &&
        !lift.up_to(kRollerLiftClearance, kRollerSpeed, 10000, 500,
                    &cancelled)) {
      return;
    }
    if (!cancelled.load()) {
      roller.up(kRollerSpeed, cancelled);
    }
  };
  controls.roller_down = [&roller]() { roller.down(kRollerSpeed); };
  controls.roller_stop = [&roller]() { roller.stopa(); };

  controls.disengage_stack = [&lift, &roller]() {
    roller.stop_persistent_intake();
    roller.outtake();
    lift.up();
  };
  controls.stop_disengage_stack = [&lift, &roller]() {
    roller.stopr();
    lift.stop();
  };

  controls.start_persistent_intake = [&roller]() {
    roller.start_persistent_intake();
  };
  controls.stop_persistent_intake = [&roller]() {
    roller.stop_persistent_intake();
  };

  controls.pickup_stand =
      [&roller, pickup_stand_primed, pickup_stand_lock](
          const std::atomic<bool>& cancelled) {
    PickupStandLock lock(*pickup_stand_lock);
    if (!lock.acquire(cancelled)) {
      return;
    }
    run_pickup_stand(roller, *pickup_stand_primed, cancelled);
  };

  return controls;
}

RobotTwoControls make_robot_two_controls(Claw& claw,
                                         hardware::MotorGroup& arm,
                                         Lift& lift, Diddler& diddy) {
  RobotTwoControls controls;

  controls.claw_open = [&claw](const std::atomic<bool>& cancelled) {
    claw.openf(kClawSpeed, &cancelled);
  };
  controls.claw_close = [&claw](const std::atomic<bool>& cancelled) {
    claw.closef(kClawSpeed, &cancelled);
  };
  controls.claw_stop = [&claw]() { claw.stop(); };

  controls.arm_up = [&arm]() {
    arm.start();
    arm.spin(kArmSpeed);
  };
  controls.arm_down = [&arm]() {
    arm.start();
    arm.spin(-kArmSpeed);
  };
  controls.arm_stop = [&arm]() { arm.stop(pros::E_MOTOR_BRAKE_HOLD); };

  controls.lift_up = [&lift]() { lift.up(); };
  controls.lift_down = [&lift]() { lift.down(); };
  controls.lift_stop = [&lift]() { lift.stop(); };
  controls.diddle = [&diddy]() { diddy.extend(); };
  controls.undiddle = [&diddy]() { diddy.retract(); };

  return controls;
}

}  // namespace robot
