#include "autonomous/load_wait.hpp"

#include <algorithm>
#include <cstdio>

#include "gui/log.hpp"
#include "pros/motors.hpp"
#include "pros/rtos.hpp"

// The route step `wait_load MAX [MIN]`. In the simulator the step ends when
// the load is off the ramp and in the rollers (model-3d/src/main.js). Here the
// only thing that can tell is the intake motor, which works harder while a
// Pin or Cup goes through.
//
// NOT TUNED ON THE ROBOT. The three numbers below are guesses: how much the
// current rises, and for how long, when a load goes through. Run the routine
// once and read the "[load]" lines in the brain log: each gives the current
// with the intake running free (baseline) and the highest current seen during
// the wait (peak). Set kRise and kStepMa so the threshold sits about half way
// between the two.

namespace auton {
namespace {

// The intake motor's port, as in main.cpp (`robot::Intake intake(10)`).
constexpr std::int8_t kIntakePort = 10;

// The first part of the wait measures the current with the intake running
// free. No load can arrive this early: a person needs about 2 s.
constexpr std::uint32_t kBaselineMs = 300;

// The load is "seen" when the current stays above
//   baseline * kRise + kStepMa
// for kHoldMs.
constexpr double kRise = 1.5;
constexpr double kStepMa = 250.0;
constexpr std::uint32_t kHoldMs = 60;

// What the route waited before this step existed. Used for the rest of the
// run once a visit has gone by with nothing seen.
constexpr std::uint32_t kFixedWaitMs = 2300;

// A call this long after the last one belongs to a new run: trust the
// detector again.
constexpr std::uint32_t kNewRunMs = 20000;

bool detector_works = true;
std::uint32_t last_call_ms = 0;

void report(const char* what, std::uint32_t waited_ms, double baseline,
            double peak, double threshold) {
  char message[debug::log::MAX_TEXT + 1];
  std::snprintf(message, sizeof(message),
                "[load] %s after %u ms: baseline %.0f mA, peak %.0f mA, "
                "threshold %.0f mA",
                what, static_cast<unsigned>(waited_ms), baseline, peak,
                threshold);
  debug::log::print(message);
}

}  // namespace

bool wait_for_load(std::uint32_t max_ms, std::uint32_t min_ms) {
  const std::uint32_t start = pros::millis();
  if (last_call_ms != 0 && start - last_call_ms > kNewRunMs) {
    detector_works = true;
  }
  last_call_ms = start;

  if (!detector_works) {
    const std::uint32_t fixed = std::max(kFixedWaitMs, min_ms);
    pros::delay(fixed);
    report("detector off, fixed wait", fixed, 0.0, 0.0, 0.0);
    return false;
  }

  pros::Motor motor(kIntakePort);
  double baseline_sum = 0.0;
  int baseline_count = 0;
  double baseline = 0.0;
  double threshold = 0.0;
  double peak = 0.0;
  std::uint32_t above_since = 0;
  bool above = false;
  bool seen = false;

  while (true) {
    const std::uint32_t waited = pros::millis() - start;
    const std::int32_t reading = motor.get_current_draw();
    // A failed read comes back as a huge number; ignore it.
    const bool valid = reading >= 0 && reading < 10000;
    const double current = valid ? static_cast<double>(reading) : 0.0;

    if (waited < kBaselineMs) {
      if (valid) {
        baseline_sum += current;
        ++baseline_count;
      }
    } else {
      if (threshold == 0.0) {
        baseline = baseline_count > 0 ? baseline_sum / baseline_count : 0.0;
        threshold = baseline * kRise + kStepMa;
      }
      peak = std::max(peak, current);
      if (valid && current > threshold) {
        if (!above) {
          above = true;
          above_since = waited;
        }
        if (waited - above_since >= kHoldMs) {
          seen = true;
        }
      } else {
        above = false;
      }
    }

    if (seen && waited >= min_ms) {
      report("load seen", waited, baseline, peak, threshold);
      return true;
    }
    if (waited >= max_ms) {
      // Nothing seen in a whole visit: either no load came, or the thresholds
      // are wrong for this robot. Do not wait this long again in this run.
      detector_works = false;
      report("NO LOAD SEEN, detector off for the rest of the run", waited,
             baseline, peak, threshold);
      return false;
    }
    pros::delay(10);
  }
}

}  // namespace auton
