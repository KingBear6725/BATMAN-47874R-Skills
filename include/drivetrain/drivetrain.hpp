#pragma once

#include "hardware/motor.hpp"
#include "localization/odometry.hpp"
#include "mathlib/arithmetic/arithmetic.hpp"
#include "mathlib/units/powerunit.hpp"

namespace lemlib {
class Chassis;
}

namespace drive {

using DrivePower = math::powerunit<math::PowerUnits::RAW_VOLTAGE>;

/** Supported drivetrain layouts. */
enum class DriveMode {
  TANK,
  HOLONOMIC
};

/**
 * @brief Differential drivetrain abstraction.
 *
 * Odometry and motor groups are non-owning references. The tank drive command
 * preserves the original forward-plus-rotation mixing. Holonomic output is
 * intentionally left as an extension point until its wheel layout is defined.
 */
class Drivetrain {
 public:
  Drivetrain(localization::Odometry& odometry,
             hardware::MotorGroup& left_motors,
             hardware::MotorGroup& right_motors,
             DriveMode mode = DriveMode::TANK);
  Drivetrain(localization::Odometry& odometry,
             hardware::MotorGroup& left_motors,
             hardware::MotorGroup& right_motors,
             lemlib::Chassis& lemlib_chassis,
             DriveMode mode = DriveMode::TANK);

  /** Drive using forward and rotation commands. */
  void drive(DrivePower forward, DrivePower rotation, double dt);

  /** Drive using major, minor, and rotation commands on a holonomic base. */
  void drive(DrivePower major, DrivePower minor, DrivePower rotation,
             double dt);

  /** Direct tank mix helper. */
  void drive_tank(DrivePower forward, DrivePower rotation, double dt);

  /** Stop both motor groups using their default coast behavior. */
  void stop(pros::motor_brake_mode_e_t brake_mode = pros::E_MOTOR_BRAKE_COAST);

  /**
   * Drive to a pose, stopping on success, timeout, or stalled odometry.
   * @param pose Target counterclockwise heading in radians and position.
   * @param dlead Carrot-point offset control in [0, 1].
   * @param dtol Position tolerance in inches.
   * @param htol Heading tolerance in radians.
   * @param close_dist Distance at which to begin the final approach.
   * @param timeout Maximum movement duration in milliseconds.
   * @param stall_timeout Maximum time without odometry progress.
   * @param max_speed Maximum forward command in the range [0, 127].
   * @param backwards Drive toward the target in reverse while keeping pose's
   * heading as the final heading.
   * @param speed_override Fixed forward command in [0, max_speed], suppressed
   * while the robot is pointed more than 90 degrees away from travel; negative
   * disables the override.
   */
  void move_to_pose(localization::Pose pose, double dlead = 0.3,
                    math::fieldunit<> dtol = 0.5,
                    math::angle<> htol = math::PI / 16,
                    math::fieldunit<> close_dist = 0.1,
                    int timeout = 10000, int stall_timeout = 750,
                    DrivePower max_speed = 127, bool backwards = false,
                    DrivePower speed_override = -1);

  /**
   * LemLib controller counterpart to move_to_pose(). LemLib uses its own
   * controller exit conditions; the custom close-distance and stall timeout
   * controls are not part of its pose API.
   */
  void lemlib_move_to_pose(localization::Pose pose, int timeout = 10000,
                           DrivePower max_speed = 127, double lead = 0.3,
                           math::fieldunit<> position_tolerance = 0.5,
                           bool backwards = false,
                           DrivePower speed_override = -1);

  /**
   * Rotate to a counterclockwise heading.
   * @param theta Target heading in radians.
   * @param speed Maximum motor command in the range [0, 127].
   * @param threshold Heading tolerance in radians.
   */
  void rot_in_place(math::angle<> theta, DrivePower speed = 127,
                    math::angle<> threshold = math::PI / 90);

  void lemlib_rot_in_place(math::angle<> theta, DrivePower speed = 127,
                    math::angle<> threshold = math::PI / 90);

  /**
   * Reverse straight at a set motor command until something stops the robot
   * (a Goal in the aligner): the odometry shows no travel for 80 ms. Gives up
   * after max_distance inches or timeout ms, whichever comes first.
   */
  void back_until_stopped(math::fieldunit<> max_distance,
                          DrivePower speed = 45, int timeout = 1500);

  /**
   * Turn using LemLib's chassis heading controller.
   * @param finish_on_sensor After LemLib's turn, hold the brakes until the
   *     robot is at rest and, if the inertial sensor still reads outside the
   *     threshold, turn slowly toward the target until it reads inside.
   * @param direction 0 turns the short way. +1 turns left (counter-clockwise
   *     seen from above) and -1 turns right, even when that is the long way.
   */
  void lemlib_turn_to_heading(math::angle<> theta, DrivePower speed = 127,
                              math::angle<> threshold = math::PI / 90,
                              int timeout = 10000,
                              bool finish_on_sensor = false,
                              int direction = 0);

  /**
   * Drive a signed distance along the starting heading. Negative distances
   * command reverse travel; speed is the maximum motor command.
   */
  void drive_fwd(math::fieldunit<> dist, DrivePower speed = 127,
                 math::fieldunit<> threshold = 0.3);

  /** Signed-distance move using LemLib's point controller. */
  void lemlib_drive_fwd(math::fieldunit<> dist, DrivePower speed = 127,
                        math::fieldunit<> threshold = 0.3,
                        int timeout = 10000);

  void drive_to_pt(math::Point pt);

  /** Point move using LemLib's point controller. */
  void lemlib_drive_to_pt(math::Point pt, DrivePower speed = 127,
                          math::fieldunit<> threshold = 0.5,
                          int timeout = 10000, bool backwards = false);


  /** Access the associated odometry estimator. */
  localization::Odometry& odometry();

 private:
  localization::Odometry& odometry_;
  hardware::MotorGroup& left_motors_;
  hardware::MotorGroup& right_motors_;
  DriveMode mode_;
  lemlib::Chassis* lemlib_chassis_ = nullptr;
  DrivePower prev_left = 0;
  DrivePower prev_right = 0;

  bool prepare_lemlib();
};

}  // namespace drive
