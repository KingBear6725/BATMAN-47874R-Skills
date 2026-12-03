#pragma once

#include <cstdint>

#include "main.h"

namespace util {

/** Units accepted by Timer::elapsed(). */
enum class TimeUnit {
  MILLISECONDS,
  SECONDS
};

/**
 * @brief Measures elapsed PROS system time.
 *
 * Timer values use the PROS millisecond clock and naturally wrap with its
 * underlying 32-bit counter.
 */
class Timer {
 public:
  Timer();

  /** Reset elapsed time to zero. */
  void reset();

  /** Return elapsed time in the requested unit. */
  double elapsed(TimeUnit unit = TimeUnit::MILLISECONDS) const;

 private:
  std::uint32_t start_time_;
};

}  // namespace util
