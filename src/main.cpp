#include "controller/controller.hpp"
#include "drivetrain/drivetrain.hpp"
#include "gui/log.hpp"
#include "hardware/imu.hpp"
#include "hardware/motor.hpp"
#include "hardware/color_sensor.hpp"
#include "localization/odometry.hpp"
#include "localization/tracking_wheel.hpp"
#include "localization/field_config.hpp"
#include "robot/claw.hpp"
#include "robot/controls.hpp"
#include "robot/diddler.hpp"
#include "robot/intake.hpp"
#include "robot/lift.hpp"
#include "utils/timer.hpp"
#include "autonomous/auton_queue.hpp"
#include "autonomous/skills_route.hpp"
#include "gui/log.hpp"
#include "gui/screen.hpp"

#include "robot/robot_mode.hpp"

#include "lemlib/asset.hpp"
#include "lemlib/api.hpp"
#include "lemlib/pid.hpp"

#include <array>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <vector>


ASSET(routine_jerry_io_txt);
ASSET(test_path_txt);
// The Skills route, shared with the simulator: static/skills_route.txt.
ASSET(skills_route_txt);

#define quadrant 2

// robot-copy: routine 6 is the Skills run written out in C++ (own_skills_routine
// below); routine 5 runs the same steps by reading the shared route file.
// Routines 1-4 are the hand-written ones from the reference project, unchanged.
inline constexpr int robot_one_routine_number = 6;
inline constexpr int robot_two_routine_number = 1;

inline constexpr double b_gain = 2.0;
inline constexpr double damping_ratio = 0.7;
inline constexpr double track_width = 10.5;
// Match this to the installed drive motor cartridge.
inline constexpr float drive_motor_rpm = 600.0f;
// Set true to select the parallel LemLib example routine below.
inline constexpr bool use_lemlib_autonomous = true;
inline constexpr double auton_max_speed = 12.0;
inline constexpr double auton_max_accel = 10.0;
inline constexpr double auton_curve_accel = 36.0;

inline constexpr double point_Q = 0.05;
inline constexpr double point_R = 0.2;
inline constexpr double heading_Q = 0.01;
inline constexpr double heading_R = 0.1;
inline constexpr double tracking_Q = 0.05;
inline constexpr double tracking_R = 0.2;

inline const hardware::RGB target_toggle_color = hardware::Color::BLUE;


#if ACTIVE_ROBOT == 1
inline constexpr int inertial_port = 7;
#else
inline constexpr int inertial_port = 10;
#endif
inline constexpr int vision_port = 2;
inline constexpr double focal_length = 1.0;
inline constexpr int deadzone = 5;
inline constexpr double action_tolerance = 1.0;

inline constexpr hardware::InertialMounting inertial_mounting =
    hardware::InertialMounting::UPRIGHT;

math::real test_value = 5.0;

inline constexpr double wheel_diameter = 2.757;
inline constexpr double wheel_radius = wheel_diameter / 2.0;
inline constexpr double wheel_base = track_width;

inline constexpr int tracking_wheel_port = 12;
// Effective radius calibrated to correct the observed 2:1 travel mismatch.
inline constexpr double tracking_wheel_radius = 1.0;

// Distance from the robot's centerline to the tracking wheel, positive to the left.
// Zero for a wheel mounted in the middle of the robot.
inline constexpr double tracking_wheel_lateral_offset = 0.0;

// Configure ports and full robot-center-relative sensor positions. Offsets
// are inches in the robot frame (x forward, y left); mounting angles are
// radians.
inline constexpr int distance_sensor_x_left_port = 13;
inline constexpr int distance_sensor_x_right_port = 19;
inline constexpr int distance_sensor_y_forward_port = 18;
inline constexpr int distance_sensor_y_backward_port = 16;
inline constexpr double distance_sensor_x_left_offset_x = 0.0;
inline constexpr double distance_sensor_x_left_offset_y = 0.0;
inline constexpr double distance_sensor_x_right_offset_x = 0.0;
inline constexpr double distance_sensor_x_right_offset_y = 0.0;
inline constexpr double distance_sensor_y_forward_offset_x = 7.878;
inline constexpr double distance_sensor_y_forward_offset_y = 0.0;
inline constexpr double distance_sensor_y_backward_offset_x = 7;
inline constexpr double distance_sensor_y_backward_offset_y = 3.;
// Set false to disable all four sensors without changing their port settings.
inline constexpr bool use_distance_sensors = false;

// Direct sensor access for autonomous routines that need a live distance
// reading without going through odometry.
inline pros::Distance distance_sensor_y_forward(distance_sensor_y_forward_port);

// 0 builds normal autonomous; pass -DDISTANCE_SENSOR_CALIBRATION_MODE=1 to
// calibrate distance-sensor offsets during Driver Control.
#ifndef DISTANCE_SENSOR_CALIBRATION_MODE
#define DISTANCE_SENSOR_CALIBRATION_MODE 0
#endif
#if DISTANCE_SENSOR_CALIBRATION_MODE != 0 && \
    DISTANCE_SENSOR_CALIBRATION_MODE != 1
#error "DISTANCE_SENSOR_CALIBRATION_MODE must be 0 or 1"
#endif
inline constexpr bool calibrate_distance_sensor_offsets =
    DISTANCE_SENSOR_CALIBRATION_MODE == 1;

// Hardware Component Initialization
inline hardware::Motor drive_motor_1(
#if ACTIVE_ROBOT == 1
    -20
#else
    4
#endif
);

inline hardware::Motor drive_motor_2(
#if ACTIVE_ROBOT == 1
    -3
#else
    -11
#endif
);

inline hardware::Motor drive_motor_3(
#if ACTIVE_ROBOT == 1
    9
#else
    -6
#endif
);

inline hardware::Motor drive_motor_4(
#if ACTIVE_ROBOT == 1
    1
#else
    5
#endif
);

// Drivetrain configuration mapping
inline constexpr bool swap_drive_sides = false;

inline const std::vector<hardware::Motor*> drive_motor_1_and_2 = { &drive_motor_1, &drive_motor_2 };
inline const std::vector<hardware::Motor*> drive_motor_3_and_4 = { &drive_motor_3, &drive_motor_4 };

inline const std::vector<hardware::Motor*>& left_motor_ptrs  = swap_drive_sides ? drive_motor_3_and_4 : drive_motor_1_and_2;
inline const std::vector<hardware::Motor*>& right_motor_ptrs = swap_drive_sides ? drive_motor_1_and_2 : drive_motor_3_and_4;

inline hardware::MotorGroup left_motors(left_motor_ptrs);
inline hardware::MotorGroup right_motors(right_motor_ptrs);

// Conditional Architecture Setup: Robot One vs Robot Two
#if ACTIVE_ROBOT == 1

inline localization::TrackingWheel tracking_wheel(
    tracking_wheel_port,
    true,
    tracking_wheel_radius,
    tracking_wheel_lateral_offset
);
inline lemlib::TrackingWheel lemlib_tracking_wheel(
    &tracking_wheel.pros_sensor(),
    static_cast<float>(tracking_wheel_radius * 2.0),
    static_cast<float>(-tracking_wheel_lateral_offset)
);

inline robot::Intake intake(10);
inline util::Timer timer;

inline hardware::Motor lift_motor_1(-8);
inline hardware::Motor lift_motor_2(11);
inline hardware::RotationSensor roller_claw_rot_sensor(21);
inline const std::vector<hardware::Motor*> lift_motor_ptrs = { &lift_motor_1, &lift_motor_2 };
inline hardware::MotorGroup lift_motors(lift_motor_ptrs);
inline robot::Lift lift(lift_motors);
inline double roller_gear_ratio = 0.25;
inline constexpr int color_sensor_port = 2;
inline hardware::ColorSensor color_sensor(color_sensor_port);

inline robot::RollerClaw roller(14, 6, roller_gear_ratio,
                                &roller_claw_rot_sensor);

inline robot::RobotOneControls operator_controls;

void configure_operator_controls() {
    operator_controls = robot::make_robot_one_controls(intake, lift, roller);
}

#else // Robot Two Layout

inline hardware::Motor lift_motor_1(14);
inline hardware::Motor lift_motor_2(-20);
inline const std::vector<hardware::Motor*> lift_motor_ptrs = { &lift_motor_1, &lift_motor_2 };
inline hardware::MotorGroup lift_motors(lift_motor_ptrs);
inline robot::Lift lift(lift_motors);

inline hardware::Motor arm_motor_1(7);
inline hardware::Motor arm_motor_2(-3);
inline const std::vector<hardware::Motor*> arm_motor_ptrs = { &arm_motor_1, &arm_motor_2 };
inline hardware::MotorGroup arm_motors(arm_motor_ptrs);
robot::Diddler diddler(1);

inline robot::Claw claw(8);

inline robot::RobotTwoControls operator_controls;

void configure_operator_controls() {
    operator_controls = robot::make_robot_two_controls(claw, arm_motors, lift, diddler);
}

#endif

inline pros::Controller* master = nullptr;
inline hardware::InertialSensor* inertial_sensor = nullptr;
inline localization::Odometry* odometry = nullptr;
inline drive::Drivetrain* drivetrain = nullptr;
inline lemlib::Chassis* lemlib_chassis = nullptr;
inline controller::Controller* operator_controller = nullptr;
inline debug::Screen* debug_screen = nullptr;
inline auton::AutonQueue* auton_queue = nullptr;


void odometry_task(void*) {
    bool calibration_reported = false;
    while (true) {
        if (odometry != nullptr) {
            odometry->update();
            if (!calibration_reported &&
                odometry->distance_sensor_calibration_complete()) {
                const std::array<math::Point, 4> offsets =
                    odometry->distance_sensor_offsets();
                const char* sensor_names[] = {
                    "y-forward", "y-backward", "x-left", "x-right"};
                for (std::size_t i = 0; i < offsets.size(); ++i) {
                    debug::log::print(
                        std::string("Calibrated ") + sensor_names[i] +
                        " offset: x=" +
                        std::to_string(offsets[i].x.get_value()) +
                        " in, y=" +
                        std::to_string(offsets[i].y.get_value()) + " in");
                }
                calibration_reported = true;
            }
        }
        pros::delay(10);
    }
}

#if ACTIVE_ROBOT == 1
void roller_update_task(void*) {
    while (true) {
        if (!pros::competition::is_disabled()) {
            roller.update();
        }
        pros::delay(10);
    }
}

// Used by own_skills_routine (in initialize() below). The lift and the claw
// pivot can move while the robot drives: these start the move in a task of its
// own and return at once, the same way RollerClaw::up_async does, and the
// skills_wait_for_... calls hold the routine until that move has finished.
inline std::atomic<bool> skills_lift_busy{false};
inline std::atomic<bool> skills_claw_busy{false};

// `deadline SECONDS ... resume` in the route file: a stretch of the route that
// is only worth starting on time. The route's first step notes when the run
// began; a deadline step sets skills_skipping when more than its SECONDS have
// gone by, and every step up to the resume then does nothing.
inline std::atomic<bool> skills_skipping{false};
inline std::uint32_t skills_run_started_ms = 0;
double skills_seconds_gone() {
    return (pros::millis() - skills_run_started_ms) / 1000.0;
}

void skills_lift_to_async(double position) {
    skills_lift_busy.store(true);
    pros::Task::create(
        [position]() {
            if (lift.pos() < position) {
                lift.up_to(position);
            } else {
                lift.down_to(position);
            }
            skills_lift_busy.store(false);
        },
        "Skills lift");
}

void skills_wait_for_lift() {
    while (skills_lift_busy.load()) {
        pros::delay(10);
    }
}

void skills_claw_to_async(double angle) {
    skills_claw_busy.store(true);
    pros::Task::create(
        [angle]() {
            roller.spin_to(127, angle);
            skills_claw_busy.store(false);
        },
        "Skills claw");
}

void skills_wait_for_claw() {
    while (skills_claw_busy.load()) {
        pros::delay(10);
    }
}

// Used by own_skills_routine right after the robot has backed onto a Goal.
// The goal aligner holds that Goal's axis `behind` inches behind the robot's
// centre, so the robot's position is known from where the Goal stands and
// the heading it has now. Setting the odometry to it stops small errors from
// adding up over the run. The aligner does not square the robot to the Goal,
// so the heading is left as it is.
void skills_seated_on_goal(double goal_x, double goal_y, double behind) {
    if (drivetrain == nullptr) {
        return;
    }
    const double heading = drivetrain->odometry().heading();
    drivetrain->odometry().reset_pose(goal_x + behind * std::cos(heading),
                                      goal_y + behind * std::sin(heading),
                                      heading);
}

// Used by own_skills_routine right after the second ram of a Toggle. With
// both flipper bumpers against the Toggle the robot is square to that wall,
// so the odometry is told which way it faces. The position is left as it is.
void skills_squared_to(double heading_degrees) {
    if (drivetrain == nullptr) {
        return;
    }
    const math::Point position = drivetrain->odometry().position();
    drivetrain->odometry().reset_pose(
        position.x, position.y,
        math::angle<math::AngleUnits::DEGREES>(heading_degrees));
}
#endif

void initialize() {
    if (operator_controller != nullptr) {
        return;
    }

    left_motors.set_side(hardware::MotorSide::LEFT);
    right_motors.set_side(hardware::MotorSide::RIGHT);

    inertial_sensor =
        new hardware::InertialSensor(inertial_port, inertial_mounting);
    if (!inertial_sensor->calibrated()) {
        debug::log::warn("Inertial sensor initialization failed.");
    }

    lemlib::Drivetrain lemlib_drivetrain(
        &left_motors, &right_motors, static_cast<float>(track_width),
        static_cast<float>(wheel_diameter), drive_motor_rpm, 2.0f);
    lemlib::ControllerSettings lemlib_linear_controller(
        10.0f, 0.0f, 3.0f, 0.0f, 1.0f, 50.0f, 3.0f, 200.0f, 0.0f);
    lemlib::ControllerSettings lemlib_angular_controller(
        3.0f, 0.0f, 20.0f, 0.0f, 1.0f, 50.0f, 3.0f, 200.0f, 0.0f);
#if ACTIVE_ROBOT == 1
    lemlib::OdomSensors lemlib_sensors(
        &lemlib_tracking_wheel, nullptr, nullptr, nullptr,
        &inertial_sensor->pros_sensor());
#else
    lemlib::OdomSensors lemlib_sensors(
        nullptr, nullptr, nullptr, nullptr, &inertial_sensor->pros_sensor());
#endif
    lemlib_chassis = new lemlib::Chassis(
        lemlib_drivetrain, lemlib_linear_controller,
        lemlib_angular_controller, lemlib_sensors);
    lemlib_chassis->calibrate(true);

    localization::OdometryConfig odometry_config;
    odometry_config.wheel_radius = wheel_radius;
    odometry_config.wheel_base = wheel_base;
    odometry_config.start_heading = localization::start_heading;
    odometry_config.distance_sensors = {{
        {distance_sensor_y_forward_port,
         math::Point(distance_sensor_y_forward_offset_x,
                     distance_sensor_y_forward_offset_y),
         0.0},
        {distance_sensor_y_backward_port,
         math::Point(distance_sensor_y_backward_offset_x,
                     distance_sensor_y_backward_offset_y),
         math::PI},
        {distance_sensor_x_left_port,
         math::Point(distance_sensor_x_left_offset_x,
                     distance_sensor_x_left_offset_y),
         math::PI / 2.0},
        {distance_sensor_x_right_port,
         math::Point(distance_sensor_x_right_offset_x,
                     distance_sensor_x_right_offset_y),
         -math::PI / 2.0},
    }};
    odometry_config.use_distance_sensors = use_distance_sensors;
    odometry_config.calibrate_distance_sensor_offsets =
        calibrate_distance_sensor_offsets && use_distance_sensors;
    if (calibrate_distance_sensor_offsets && use_distance_sensors) {
        debug::log::print(
            "Distance sensor calibration enabled for Driver Control. Start "
            "at the configured pose, visit multiple walls, and vary heading.");
    }
#if ACTIVE_ROBOT == 1
    odometry_config.encoder_distance_sigma = 1.0;
    odometry_config.tracking_wheel_sigma = 0.002;
    odometry = new localization::Odometry(
        left_motors, right_motors, *inertial_sensor, tracking_wheel,
        localization::LocalizationMode::GAUSSIAN_MIXTURE_MODEL,
        math::Point(localization::start_position_x,
                    localization::start_position_y),
        odometry_config);
#else
    odometry = new localization::Odometry(
        left_motors, right_motors, *inertial_sensor,
        localization::LocalizationMode::KALMAN_FILTER,
        math::Point(localization::start_position_x,
                    localization::start_position_y),
        odometry_config);
#endif

    drivetrain = new drive::Drivetrain(*odometry, left_motors, right_motors,
                                       *lemlib_chassis);
    
    
#if !DISTANCE_SENSOR_CALIBRATION_MODE
#if ACTIVE_ROBOT == 1
    auton::AutonRoutine toggle{
        [] {
            drivetrain->lemlib_drive_fwd(2.5);
            intake.toggle();     // start spinning
            pros::delay(2400);    // spin time in ms, adjust to taste
            intake.toggle();     // stop
            intake.toggle();     // start spinning
            pros::delay(2400);    // spin time in ms, adjust to taste
            intake.toggle();     // stop
            drivetrain->lemlib_drive_fwd(-2);
            }
        };
    
    auton::AutonRoutine blank_routine{};
    auton::AutonRoutine full_points_routine{
        [] { drivetrain->lemlib_drive_fwd(-10); },
#if quadrant == 1
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits
                 ::DEGREES>(-80)); },
#else
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits
                 ::DEGREES>(80)); },
#endif
        [] { roller.intake(); },
        [] { roller.start_persistent_intake(30); },
        [] { roller.up_async(); },
        [] { drivetrain->lemlib_drive_fwd(-15); },
        [] { pros::delay(100); },
        [] { roller.stop_persistent_intake(); },
        [] { roller.outtake_for(127, 100); },
        [] { pros::delay(200); },
        [] { roller.spin_to(127, 118); },
        [] { drivetrain->lemlib_drive_fwd(14.5); },
        [] { pros::delay(100); },
/*#if quadrant == 1
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(316.5)); },
#else
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(360 - 316.5)); },
#endif
        [] { pros::delay(100); },
        [] { roller.start_persistent_intake(127); },
        [] { drivetrain->lemlib_drive_fwd(-26); },
        [] {pros::delay(100); },
#if quadrant == 1
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(316.5)); },
#else
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(360 - 316.5)); },
#endif

        [] { pros::delay(250); },
        [] { roller.spin_to(127, 62.5); },
        [] { roller.intake(); },
        [] { roller.up_async(); },
        [] { lift.up_to(330); },
        [] { drivetrain->lemlib_drive_fwd(12); },
        [] { pros::delay(50); },
#if quadrant == 1
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(255)); },
#else
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(360 - 255)); },
#endif
        [] { pros::delay(50); },
        [] { drivetrain->lemlib_drive_fwd(-14); },
        [] { lift.down_to(200); },
                [] { roller.stop_persistent_intake(); },
        [] { roller.outtake(); },
        [] { lift.up_to(420); },
        /*
        [] { drivetrain->lemlib_drive_fwd(10); },
        [] { lift.down_to(0); },
        [] { roller.spin_to(127, 118); },
        [] { pros::delay(100); },
        // First turn to last pin
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(282)); },
        [] { pros::delay(100); },
        [] { roller.start_persistent_intake(127); },
        [] { drivetrain->lemlib_drive_fwd(-22); },
        [] { pros::delay(250); },
        [] { roller.spin_to(127, 62.5); },
        [] { roller.intake(); },
        [] { roller.up_async(); },
        [] { lift.up_to(600); },
        // Change heading
        [] { drivetrain->lemlib_turn_to_heading(math::angle<math::AngleUnits::DEGREES>(242));},
        // change distance
        [] { drivetrain->lemlib_drive_fwd(-10); },
        [] { lift.down_to(450); },
        [] { roller.outtake_for(127, 250); },
        [] { lift.up_to(650); }
        */
    };

    auton::AutonRoutine skills_routine{
        [] { drivetrain->lemlib_drive_fwd(-10); },
#if quadrant == 1
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits
                 ::DEGREES>(-80)); },
#else
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits
                 ::DEGREES>(80)); },       
#endif    
        [] { roller.intake(); },
        [] { roller.start_persistent_intake(30); },
        [] { roller.up_async(); },
        [] { drivetrain->lemlib_drive_fwd(-15); },
        [] { pros::delay(100); },
        [] { roller.stop_persistent_intake(); },
        [] { roller.outtake_for(127, 100); },
        [] { pros::delay(200); },
        [] { roller.spin_to(127, 118); },
        [] { drivetrain->lemlib_drive_fwd(14); },
        [] { pros::delay(100); },
#if quadrant == 1
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(316.5)); },
#else
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(360 - 316.5)); },
#endif
        [] { pros::delay(100); },
        [] { roller.start_persistent_intake(127); },
        [] { drivetrain->lemlib_drive_fwd(-27); },
        [] {pros::delay(100); },
#if quadrant == 1
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(320)); },
#else
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(360 - 320)); },
#endif
        [] { pros::delay(250); },
        [] { roller.spin_to(127, 62.5); },
        [] { roller.intake(); },
        [] { roller.up_async(); },
        [] { lift.up_to(380); },
        [] { drivetrain->lemlib_drive_fwd(12); },
        [] { pros::delay(50); },
#if quadrant == 1
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(255)); },
#else
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(360 - 255)); },
#endif
        [] { pros::delay(50); },
        [] { drivetrain->lemlib_drive_fwd(-14); },
        [] { lift.down_to(200); },
                [] { roller.stop_persistent_intake(); },
        [] { roller.outtake(); },
        [] { lift.up_to(420); },
        [] { drivetrain->lemlib_drive_fwd(25); }
    };

    auton::AutonRoutine single_point_routine{
        [] { drivetrain->lemlib_drive_fwd(-10); },
#if quadrant == 1
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits
                 ::DEGREES>(-80)); },
#else
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits
                 ::DEGREES>(80)); },
#endif
        [] { roller.intake(); },
        [] { roller.start_persistent_intake(30); },
        [] { roller.up_async(); },
        [] { drivetrain->lemlib_drive_fwd(-17); },
        [] { pros::delay(100); },
        [] { roller.stop_persistent_intake(); },
        [] { roller.outtake_for(127, 100); },
        [] { pros::delay(100); },
        [] { drivetrain->lemlib_drive_fwd(10); }
    };

    // BEGIN own_skills_routine
    // Robot One's Skills run, written out step by step like the routines above. It is made from
    // static/skills_route.txt (the file the simulator runs) by tools\route-to-cpp.ps1: change the
    // route there and run that script again, rather than editing between these two marker lines.
    // 240 steps. Distances in inches, headings in degrees, lift positions in motor degrees.
    auton::AutonRoutine own_skills_routine{
        // --- start: Red 1, square to the red Alliance Station's wall, nose toward the Toggle, Preload in the claw.
        //     The flippers are parked upright and nothing touches the Toggle - nothing may touch it at the start -
        //     and the top end of the red ramp touches the inside of the wall. Robot centre 10.25 in from the wall.
        [] { skills_run_started_ms = pros::millis(); skills_skipping.store(false);
             drivetrain->odometry().reset_pose(
                 59.95, 0.0, math::angle<math::AngleUnits::DEGREES>(0.0)); },
        [] { roller.start_persistent_intake(30); },

        // --- Toggle to red: press against it, which squares the robot to the wall and turns nothing (driving into
        //     a Toggle does not turn it), correct the heading, then spin the flippers one
        //     full turn (four quarter-turns: two paddles go past the Toggle, blue then red) and back off.
        //     Three short pushes, not one long one: within one move the robot steers back toward the heading it began
        //     with, which fights the squaring. Three of 0.35 s straighten a robot set down 4 degrees turned to within
        //     0.2 degrees in the simulator; one push of 0.7 s left 2.4 degrees
        [] { drivetrain->lemlib_drive_fwd(6, 70, 0.3, 350); },
        [] { drivetrain->lemlib_drive_fwd(6, 70, 0.3, 350); },
        [] { drivetrain->lemlib_drive_fwd(6, 70, 0.3, 350); },
        [] { pros::delay(100); },
        [] { skills_squared_to(0.0); },
        [] { intake.toggle(); },
        [] { intake.toggle(); },
        [] { intake.toggle(); },
        [] { intake.toggle(); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(56.2, 0.0), 127, 0.5, 2500, true); },

        // --- Preload onto the red Alliance Goal from its north side: claw up, line up square behind the Goal,
        //     back on until the aligner stops the robot, let go
        [] { roller.up_async(); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(47.1, 6.5), 127, 0.5, 3000, true); },
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(-90.0), 127, math::PI / 180, 2000, true); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(47.1, 23.55), 45, 10.5, 1300, true); },
        [] { drivetrain->lemlib_drive_fwd(-3.5, 45, 0.3, 600); },
        [] { skills_seated_on_goal(47.1, 23.55, 8.45); },
        [] { roller.stop_persistent_intake(); },
        [] { roller.outtake_for(127, 150); },
        [] { pros::delay(100); },

        // --- first tape-line stack (the yellow Pin in a Cup east of the Goal), with the claw: off the Goal, and
        //     while turning the back of the robot to the stack the lift goes to 200 and the claw to its highest
        //     angle. Reverse until the claw is over the stack, rollers in, claw down to 90, lift down. Then back
        //     the way it came with the lift already rising, and onto the Goal
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(48.0, 8.1), 70, 0.5, 2500, false); },
        [] { skills_claw_to_async(117.5); },
        [] { skills_lift_to_async(200); },
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(-30.5), 127, math::PI / 180, 2000, true); },
        [] { skills_wait_for_lift(); },
        [] { skills_wait_for_claw(); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(29.7, 20.1), 60, 0.5, 2500, true); },
        [] { roller.intake(); },
        [] { roller.spin_to(127, 90); },
        [] { lift.down_to(0); },
        [] { pros::delay(120); },
        [] { roller.start_persistent_intake(30); },
        [] { skills_lift_to_async(399); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(48.3, 8.3), 70, 0.5, 2500, false); },
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(-90.0), 127, math::PI / 180, 2000, true); },
        [] { skills_wait_for_lift(); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(47.1, 23.55), 45, 10.5, 1300, true); },
        [] { drivetrain->lemlib_drive_fwd(-3.5, 45, 0.3, 600); },
        [] { skills_seated_on_goal(47.1, 23.55, 8.45); },
        [] { roller.stop_persistent_intake(); },
        [] { roller.outtake(); },
        [] { lift.up_to(495); },
        [] { pros::delay(100); },
        [] { roller.stopr(); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(48.0, 8.1), 70, 0.5, 2500, false); },

        // --- second tape-line stack (south of the Goal), with the claw, on the way to the Loader: reverse down the
        //     lane between the Goal and the red wall, turn the back to the stack, reverse over it, pick it up; then
        //     turn the back to the Goal, reverse to its south side, square up, back on, let go. No turn here is more
        //     than 90 degrees, and the robot ends having turned half a circle the same way round as it will turn back.
        [] { skills_lift_to_async(200); },
        [] { skills_claw_to_async(117.5); },
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(-163.0), 127, math::PI / 180, 2000, true); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(52.5, 9.5), 127, 3, 2500, true); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(57.0, 34.7), 127, 3, 2500, true); },
        [] { skills_wait_for_lift(); },
        [] { skills_wait_for_claw(); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(51.3, 41.2), 50, 0.5, 2500, true); },
        [] { roller.intake(); },
        [] { roller.spin_to(127, 90); },
        [] { lift.down_to(0); },
        [] { pros::delay(120); },
        [] { roller.start_persistent_intake(30); },
        [] { skills_lift_to_async(833); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(46.8, 38.8), 127, 0.5, 3000, true); },
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(90.0), 127, math::PI / 180, 2000, true); },
        [] { skills_wait_for_lift(); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(47.1, 23.55), 45, 10.5, 1300, true); },
        [] { drivetrain->lemlib_drive_fwd(-3.5, 45, 0.3, 600); },
        [] { skills_seated_on_goal(47.1, 23.55, 8.45); },
        [] { roller.stop_persistent_intake(); },
        [] { roller.outtake(); },
        [] { lift.up_to(931); },
        [] { pros::delay(100); },
        [] { roller.stopr(); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(47.1, 40.0), 80, 0.5, 2500, false); },

        // --- match load 1: the lift and claw come down on the way; curve in to the lower red Loader through a
        //     pass-through point, square up, straight in under the raised tube, wait for the load. Back out, claw
        //     up and lift part-way up while lining up south of the Goal; finish the lift, back on, let go
        [] { skills_lift_to_async(0); },
        [] { skills_claw_to_async(0); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(48.2, 55.2), 127, 5, 3000, false); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(55.0, 58.3), 127, 0.5, 3000, false); },
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(0.0), 127, math::PI / 180, 2000, true); },
        [] { skills_wait_for_lift(); },
        [] { skills_wait_for_claw(); },
        [] { intake.in(); },
        [] { roller.intake(); },
        [] { drivetrain->lemlib_drive_fwd(8, 60, 0.3, 1300); },
        [] { auton::wait_for_load(3600, 2000); },
        [] { auton::wall_check(*drivetrain, auton::WallSide::FRONT, 3.0, false); },
        [] { auton::wall_check(*drivetrain, auton::WallSide::LEFT, 3.0, false); },
        [] { intake.stop(); },
        [] { roller.start_persistent_intake(30); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(53.6, 58.7), 127, 0.5, 2500, true); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(50.6, 51.5), 127, 3, 3000, true); },
        [] { roller.up_async(); },
        [] { skills_lift_to_async(1268); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(46.6, 42.0), 127, 0.5, 3000, true); },
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(90.0), 127, math::PI / 180, 2000, true); },
        [] { skills_wait_for_lift(); },
        [] { skills_wait_for_claw(); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(47.1, 23.55), 50, 10.5, 1500, true); },
        [] { drivetrain->lemlib_drive_fwd(-3.5, 45, 0.3, 600); },
        [] { skills_seated_on_goal(47.1, 23.55, 8.45); },
        [] { roller.stop_persistent_intake(); },
        [] { roller.outtake(); },
        [] { lift.up_to(1366); },
        [] { pros::delay(100); },
        [] { roller.stopr(); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(47.1, 40.0), 80, 0.5, 2500, false); },

        // --- match load 2: the lift and claw come down on the way; curve in to the lower red Loader through a
        //     pass-through point, square up, straight in under the raised tube, wait for the load. Back out, claw
        //     up and lift part-way up while lining up south of the Goal; finish the lift, back on, let go
        [] { skills_lift_to_async(0); },
        [] { skills_claw_to_async(0); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(48.2, 55.2), 127, 5, 3000, false); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(55.0, 58.3), 127, 0.5, 3000, false); },
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(0.0), 127, math::PI / 180, 2000, true); },
        [] { skills_wait_for_lift(); },
        [] { skills_wait_for_claw(); },
        [] { intake.in(); },
        [] { roller.intake(); },
        [] { drivetrain->lemlib_drive_fwd(8, 60, 0.3, 1300); },
        [] { auton::wait_for_load(3600, 2000); },
        [] { auton::wall_check(*drivetrain, auton::WallSide::FRONT, 3.0, false); },
        [] { auton::wall_check(*drivetrain, auton::WallSide::LEFT, 3.0, false); },
        [] { intake.stop(); },
        [] { roller.start_persistent_intake(30); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(53.6, 58.7), 127, 0.5, 2500, true); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(50.6, 51.5), 127, 3, 3000, true); },
        [] { roller.up_async(); },
        [] { skills_lift_to_async(1704); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(46.6, 42.0), 127, 0.5, 3000, true); },
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(90.0), 127, math::PI / 180, 2000, true); },
        [] { skills_wait_for_lift(); },
        [] { skills_wait_for_claw(); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(47.1, 23.55), 50, 10.5, 1500, true); },
        [] { drivetrain->lemlib_drive_fwd(-3.5, 45, 0.3, 600); },
        [] { skills_seated_on_goal(47.1, 23.55, 8.45); },
        [] { roller.stop_persistent_intake(); },
        [] { roller.outtake(); },
        [] { lift.up_to(1801); },
        [] { pros::delay(100); },
        [] { roller.stopr(); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(47.1, 40.0), 80, 0.5, 2500, false); },

        // --- now the second red Alliance Goal (the one toward the audience wall). The first holds five Pins, which
        //     is as tall as a stack is to go. A Goal can only be started by a Pin with no Cup under it, so the drive
        //     team loads a Pin only. The Goal is behind the robot as it leaves the Loader: reverse to a point west of
        //     it, square up, back on until the aligner stops the robot, let go
        // DRIVE TEAM: from here on, load a Pin only at the Loader
        [] { skills_lift_to_async(0); },
        [] { skills_claw_to_async(0); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(48.2, 55.2), 127, 5, 3000, false); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(55.0, 58.3), 127, 0.5, 3000, false); },
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(0.0), 127, math::PI / 180, 2000, true); },
        [] { skills_wait_for_claw(); },
        [] { intake.in(); },
        [] { roller.intake(); },
        [] { drivetrain->lemlib_drive_fwd(8, 60, 0.3, 1300); },
        [] { skills_wait_for_lift(); },
        [] { auton::wait_for_load(3600, 2000); },
        [] { auton::wall_check(*drivetrain, auton::WallSide::FRONT, 3.0, false); },
        [] { auton::wall_check(*drivetrain, auton::WallSide::LEFT, 3.0, false); },
        [] { intake.stop(); },
        [] { roller.start_persistent_intake(30); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(53.6, 58.7), 127, 0.5, 2500, true); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(44.0, 51.3), 127, 3, 3000, true); },
        [] { roller.up_async(); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(38.7, 47.1), 127, 0.5, 3000, true); },
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(0.0), 127, math::PI / 180, 2000, true); },
        [] { skills_wait_for_claw(); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(23.55, 47.1), 45, 10.5, 1400, true); },
        [] { drivetrain->lemlib_drive_fwd(-3.5, 45, 0.3, 600); },
        [] { skills_seated_on_goal(23.55, 47.1, 8.45); },
        [] { roller.stop_persistent_intake(); },
        [] { roller.outtake_for(127, 150); },
        [] { pros::delay(100); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(39.9, 48.8), 80, 0.5, 2500, false); },

        // --- second Goal, Pin 2: a Pin with its Cup again. Curve back in to the Loader, load, reverse to the Goal
        //     with the lift rising, square up, back on, let go
        // DRIVE TEAM: from here on, load a Pin and a Cup at the Loader
        [] { skills_lift_to_async(0); },
        [] { skills_claw_to_async(0); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(48.2, 56.7), 127, 5, 3000, false); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(55.0, 57.9), 127, 0.5, 3000, false); },
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(0.0), 127, math::PI / 180, 2000, true); },
        [] { skills_wait_for_lift(); },
        [] { skills_wait_for_claw(); },
        [] { intake.in(); },
        [] { roller.intake(); },
        [] { drivetrain->lemlib_drive_fwd(8, 60, 0.3, 1300); },
        [] { auton::wait_for_load(3600, 2000); },
        [] { auton::wall_check(*drivetrain, auton::WallSide::FRONT, 3.0, false); },
        [] { auton::wall_check(*drivetrain, auton::WallSide::LEFT, 3.0, false); },
        [] { intake.stop(); },
        [] { roller.start_persistent_intake(30); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(53.2, 58.7), 127, 0.5, 2500, true); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(46.0, 52.9), 127, 3, 3000, true); },
        [] { roller.up_async(); },
        [] { skills_lift_to_async(399); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(38.7, 47.1), 127, 0.5, 3000, true); },
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(0.0), 127, math::PI / 180, 2000, true); },
        [] { skills_wait_for_lift(); },
        [] { skills_wait_for_claw(); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(23.55, 47.1), 45, 10.5, 1400, true); },
        [] { drivetrain->lemlib_drive_fwd(-3.5, 45, 0.3, 600); },
        [] { skills_seated_on_goal(23.55, 47.1, 8.45); },
        [] { roller.stop_persistent_intake(); },
        [] { roller.outtake(); },
        [] { lift.up_to(495); },
        [] { pros::delay(100); },
        [] { roller.stopr(); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(39.9, 48.8), 80, 0.5, 2500, false); },

        // --- second Goal, Pin 3: a Pin with its Cup again. Curve back in to the Loader, load, reverse to the Goal
        //     with the lift rising, square up, back on, let go
        [] { skills_lift_to_async(0); },
        [] { skills_claw_to_async(0); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(48.2, 56.7), 127, 5, 3000, false); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(55.0, 57.9), 127, 0.5, 3000, false); },
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(0.0), 127, math::PI / 180, 2000, true); },
        [] { skills_wait_for_lift(); },
        [] { skills_wait_for_claw(); },
        [] { intake.in(); },
        [] { roller.intake(); },
        [] { drivetrain->lemlib_drive_fwd(8, 60, 0.3, 1300); },
        [] { auton::wait_for_load(3600, 2000); },
        [] { auton::wall_check(*drivetrain, auton::WallSide::FRONT, 3.0, false); },
        [] { auton::wall_check(*drivetrain, auton::WallSide::LEFT, 3.0, false); },
        [] { intake.stop(); },
        [] { roller.start_persistent_intake(30); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(53.2, 58.7), 127, 0.5, 2500, true); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(46.0, 52.9), 127, 3, 3000, true); },
        [] { roller.up_async(); },
        [] { skills_lift_to_async(833); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(38.7, 47.1), 127, 0.5, 3000, true); },
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(0.0), 127, math::PI / 180, 2000, true); },
        [] { skills_wait_for_lift(); },
        [] { skills_wait_for_claw(); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(23.55, 47.1), 45, 10.5, 1400, true); },
        [] { drivetrain->lemlib_drive_fwd(-3.5, 45, 0.3, 600); },
        [] { skills_seated_on_goal(23.55, 47.1, 8.45); },
        [] { roller.stop_persistent_intake(); },
        [] { roller.outtake(); },
        [] { lift.up_to(931); },
        [] { pros::delay(100); },
        [] { roller.stopr(); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(39.9, 48.8), 80, 0.5, 2500, false); },

        // --- the audience-side Toggle, so the yellow halves on the second Goal count: lift down on the way, round
        //     the field side of that Goal (the lane between it and the wall is only as wide as the robot, and the
        //     wall stack stands in it), turn to face the Toggle, drive into it (aimed about 2 in past contact, so the
        //     move ends on its time limit) and spin the flippers one full turn while pressed against it
        [] { skills_lift_to_async(0); },
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(-134.0), 127, math::PI / 180, 2000, true); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(28.2, 31.2), 127, 5, 3000, false); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(10.2, 39.2), 127, 5, 3000, false); },
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(0.0, 53.2), 127, 0.5, 3000, false); },
        [] { drivetrain->lemlib_turn_to_heading(
                 math::angle<math::AngleUnits::DEGREES>(90.0), 127, math::PI / 180, 2000, true); },
        [] { drivetrain->lemlib_drive_fwd(12, 70, 0.3, 650); },
        [] { intake.toggle(); },
        [] { intake.toggle(); },
        [] { intake.toggle(); },
        [] { intake.toggle(); },

        // --- finish in the Midfield: straight back from the Toggle, which is the shortest way in
        [] { drivetrain->lemlib_drive_to_pt(
                 math::Point(0.1, 27.0), 127, 0.5, 2500, true); }
    };
    // END own_skills_routine

    auton::AutonRoutine routine;
    switch (robot_one_routine_number) {
        case 1:
            routine = toggle + full_points_routine;
            break;
        case 2:
            routine = toggle + single_point_routine;
            break;
        case 3:
            routine = toggle + skills_routine;
            break;
        case 4:
            routine = toggle;
            break;
        case 5: {
            // Built from static/skills_route.txt so that the robot and the
            // simulator follow the same steps. A file with a mistake in it
            // queues nothing rather than running part of a route.
            std::string route_error;
            routine = auton::build_skills_route(
                std::string(
                    reinterpret_cast<const char*>(skills_route_txt.buf),
                    skills_route_txt.size),
                auton::RouteRobot{drivetrain, &lift, &roller, &intake},
                &route_error);
            if (!route_error.empty()) {
                debug::log::error("Skills route file: " + route_error);
                routine = blank_routine;
            }
            break;
        }
        case 6:
            // The Skills run written out in C++ just above (own_skills_routine).
            // Same steps as case 5, without reading the route file on the robot.
            routine = own_skills_routine;
            break;
        default:
            routine = blank_routine;
            break;
    }
#else
    auton::AutonRoutine diddler_toggle{
        [] {
            drivetrain->lemlib_drive_fwd(-3);
            drivetrain->lemlib_drive_fwd(5);
            drivetrain->lemlib_drive_fwd(-3);
            drivetrain->lemlib_drive_fwd(5);
            drivetrain->lemlib_drive_fwd(-5);
        },
    };

    auton::AutonRoutine routine = diddler_toggle;
#endif
    auton_queue = new auton::AutonQueue(routine);
#if ACTIVE_ROBOT == 1
    // robot-copy: say on the brain screen which routine this build runs in
    // autonomous and how many steps it holds, so that can be checked without
    // the robot moving. Routine 6 is the Skills run (own_skills_routine).
    debug::log::print(
        std::string(robot_one_routine_number == 6
                        ? "AUTO = Skills run (routine 6): "
                        : "AUTO = routine " +
                              std::to_string(robot_one_routine_number) +
                              ", NOT the Skills run: ") +
        std::to_string(auton_queue->size()) + " steps queued.");
#endif
    debug::log::print(use_lemlib_autonomous
                          ? "LemLib autonomous routine selected."
                          : "Custom autonomous routine selected.");
#endif

    configure_operator_controls();

    master = new pros::Controller(pros::E_CONTROLLER_MASTER);
    operator_controller =
        new controller::Controller(*master, *drivetrain, deadzone);
    robot::bind_active_robot_controls(*operator_controller, operator_controls);

    const pros::task_t odometry_task_handle = pros::Task::create(
        []() { odometry_task(nullptr); }, "Odometry");
    if (odometry_task_handle == nullptr) {
        debug::log::error("Failed to start the odometry task.");
    }

#if ACTIVE_ROBOT == 1
    const pros::task_t roller_task_handle = pros::Task::create(
        []() { roller_update_task(nullptr); }, "Roller update");
    if (roller_task_handle == nullptr) {
        debug::log::error("Failed to start the roller update task.");
    }

    for (std::uint8_t port = 1; port <= 21; ++port) {
        if (pros::Device::get_plugged_type(port) ==
            pros::DeviceType::optical) {
            debug::log::print("Optical sensor detected on port " +
                              std::to_string(port));
        }
    }
#endif

    debug_screen = new debug::Screen(*odometry);

    debug::log::print("Robot initialized.");
}

void disabled() {
    if (operator_controller != nullptr) {
        operator_controller->set_frozen(true);
    }
    if (drivetrain != nullptr) {
        drivetrain->stop();
    }
}

void competition_initialize() {}

void autonomous() {
    if (operator_controller == nullptr) {
        initialize();
    }

#if DISTANCE_SENSOR_CALIBRATION_MODE
    if (drivetrain != nullptr) {
        drivetrain->stop();
    }
    if (operator_controller != nullptr) {
        operator_controller->set_frozen(true);
    }
    debug::log::print(
        "Calibration mode is for Driver Control; normal autonomous is "
        "disabled in this build.");
#else
    if (operator_controller != nullptr) {
        operator_controller->set_frozen(true);
    }
    if (drivetrain != nullptr) {
        drivetrain->stop();
    }
    if (drivetrain == nullptr) {
        debug::log::error("Autonomous setup is incomplete.");
        return;
    }
    if (auton_queue == nullptr) {
        debug::log::error("Autonomous routine was not initialized.");
        return;
    }
    if (!auton_queue->valid()) {
        const std::string& configuration_error =
            auton_queue->configuration_error();
        std::string error_message = configuration_error;
        if (error_message.empty()) {
            const path::ParseError& parse_error = auton_queue->parse_error();
            error_message = parse_error.message.empty()
                                ? "Autonomous routine is invalid."
                                : parse_error.message;
            if (parse_error.line > 0) {
                error_message +=
                    " (line " + std::to_string(parse_error.line) + ")";
            }
        }
        debug::log::error(error_message);
        return;
    }
    debug::log::print("Autonomous routine started: " +
                      std::to_string(auton_queue->size()) + " queued steps.");
    const std::size_t executed_steps = auton_queue->run_all(*drivetrain);
    debug::log::print("Autonomous routine completed: " +
                      std::to_string(executed_steps) + " steps.");
#endif
}

void opcontrol() {
    if (operator_controller == nullptr) {
        initialize();
    }

    operator_controller->set_frozen(false);

    while (true) {
        operator_controller->poll();
        pros::delay(10);
    }
}
