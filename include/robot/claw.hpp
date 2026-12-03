#pragma once

#include <atomic>
#include <cstdint>

#include "hardware/motor.hpp"
#include "hardware/rotation_sensor.hpp"
#include "mathlib/mathlib.hpp"


using real = math::real;

namespace robot {

/** Single-motor claw with continuous and encoder-targeted movement. */
class Claw {
 public:
  explicit Claw(int motor_port);

  /** Open the claw continuously. */
  void open(double speed = 100.0);

  /** Close the claw continuously. */
  void close(double speed = 100.0);

  /** Stop the claw using the PROS hold brake mode. */
  void stop();

  /** Move toward the open position and hold it. */
  void openf(double speed = 100.0,
             const std::atomic<bool>* cancelled = nullptr);

  /** Move to the zero-degree closed position and hold it. */
  void closef(double speed = 100.0,
              const std::atomic<bool>* cancelled = nullptr);

 private:
  hardware::Motor motor_;
};

enum RollerPos {
  UP,
  UP2,
  DOWN
};

class RollerClaw {
public:
    bool is_up;
    explicit RollerClaw(int angle_port, int roller_port, real gear_ratio = 1.0,
                        hardware::RotationSensor* angle_sensor = nullptr);

    void up(double speed = 127);
    /** Start a profiled raise without waiting for the angle motor to finish. */
    bool up_async(double speed = 127);
    bool up(double speed, const std::atomic<bool>& cancelled);
    void ups(double speed = 100);
    void upf(double speed = 100);
    bool upf(double speed, const std::atomic<bool>& cancelled);
    /**
     * Move the roller to an absolute encoder angle and hold it there.
     * @return true if the target was reached; false if cancelled, stalled,
     *         timed out, or another command took over the motor.
     */
    bool spin_to(double speed, double angle);
    bool spin_to(double speed, double angle, const std::atomic<bool>& cancelled);
    void down(double speed = 100);
    void stopa();

    /** Run the roller at the requested speed in RPM. */
    void intake(double speed = 100);
    /** Run the roller in reverse at the requested speed in RPM. */
    void outtake(double speed = 100);
    /** Run the roller inward for a duration in milliseconds, then stop it. */
    void intake_for(double speed, std::uint32_t duration_ms);
    /** Run the roller outward for a duration in milliseconds, then stop it. */
    void outtake_for(double speed, std::uint32_t duration_ms);
    void stopr();

    /** Start a persistent intake command, maintained by update(). */
    void start_persistent_intake(double speed = 30);

    /** Stop a persistent intake command and brake the roller motor. */
    void stop_persistent_intake();

    /** Reapply the persistent intake command, if enabled. */
    void update();

    /** Start a non-blocking flip up followed by a return to the down position. */
    void flip_up_then_down(double speed = 100);

private:
    enum class FlipState {
        IDLE,
        RAISING,
        LOWERING
    };

    /**
     * Move the angle motor to an absolute position and brake to hold.
     *
     * The move stops itself with the hold brake mode, including when it is
     * cancelled, stalls, or times out. A move that was superseded by another
     * command does not touch the motor, so it cannot cancel the newer command.
     */
    bool move_to(double angle, double speed, bool is_up_target,
                 const std::atomic<bool>* cancelled);
    double fused_angle_position();
    double rotation_sensor_position();
    void synchronize_angle_position(double position);
    void lock_angle_motion();
    void unlock_angle_motion();

    hardware::Motor angle_motor;
    hardware::Motor roller_motor;
    hardware::RotationSensor* angle_sensor_;
    std::atomic_flag angle_filter_lock_ = ATOMIC_FLAG_INIT;
    double rotation_sensor_offset_;
    bool rotation_sensor_offset_initialized_;
    double angle_estimate_;
    double angle_estimate_variance_;
    bool angle_estimate_initialized_;
    bool rotation_sensor_failure_reported_;
    bool persistent_intake_;
    double persistent_intake_speed_;
    std::atomic_flag angle_motion_lock_ = ATOMIC_FLAG_INIT;
    unsigned int active_angle_moves_;
    FlipState flip_state_;
    double flip_speed_;
    real gear_ratio_;
};


}  // namespace robot
