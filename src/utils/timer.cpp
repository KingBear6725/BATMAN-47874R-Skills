#include "utils/timer.hpp"

namespace util {

Timer::Timer() : start_time_(pros::millis()) {}

void Timer::reset() {
  start_time_ = pros::millis();
}

double Timer::elapsed(TimeUnit unit) const {
  const std::uint32_t milliseconds = pros::millis() - start_time_;
  if (unit == TimeUnit::SECONDS) {
    return static_cast<double>(milliseconds) / 1000.0;
  }
  return static_cast<double>(milliseconds);
}

}  // namespace util
