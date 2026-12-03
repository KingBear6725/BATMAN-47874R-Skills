#pragma once

#include <cstdint>

namespace auton {

/**
 * @brief Stand at the Loader until the match load is inside the intake. The
 *        route step `wait_load MAX [MIN]`.
 *
 * The route used to wait a fixed 2.3 s, and a load put in a little late was
 * left behind. This waits for the load itself: the intake motor draws more
 * current while a Pin or Cup goes through the rollers. It returns when that
 * has been seen, but never before `min_ms`, and gives up after `max_ms`.
 *
 * Call it with the intake already running and the robot standing still.
 *
 * If a whole visit goes by with nothing seen, the detector is taken not to
 * work on this robot and every later visit in the run waits the old fixed
 * time instead, so a detector that never fires costs one long wait, not five.
 * Every call writes one line to the brain log with the currents it measured,
 * which is what to tune the thresholds in load_wait.cpp from.
 *
 * @return true when the load was seen.
 */
bool wait_for_load(std::uint32_t max_ms, std::uint32_t min_ms = 0);

}  // namespace auton
