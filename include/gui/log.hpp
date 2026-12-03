#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace debug {
namespace log {

/** Severity associated with a buffered diagnostic message. */
enum class Level : std::uint8_t {
  INFO,
  WARNING,
  ERROR,
  PANIC
};

/** One timestamped message in the debug console. */
struct Message {
  std::uint32_t timestamp;
  Level level;
  std::string text;
};

/** Maximum number of characters retained in a single message. */
static const std::size_t MAX_TEXT = 200;
/** Maximum number of pending messages retained before overflow drops oldest. */
static const std::size_t MAX_PENDING = 128;

/** Queue an informational message. */
void print(const std::string& message);
/** Queue a warning message. */
void warn(const std::string& message);
/** Queue an error message. */
void error(const std::string& message);
/** Queue a panic message and latch the panic state. */
void panic(const std::string& message);

/** Queue a message at an explicit severity. */
void write(Level level, std::string text);

/** Drop pending messages, clear panic state, and request history removal. */
void clear();

/** Return the current panic latch state. */
bool is_panicked();

/** Clear the panic latch without clearing buffered messages. */
void clear_panic();

/** Result populated by poll(). */
struct Update {
  Update();

  std::vector<Message> messages;
  bool cleared;
  bool panicked;
  std::uint32_t dropped;
};

/**
 * Retrieve buffered messages if the queue revision changed.
 *
 * Returns false without taking the mutex when no update is pending. Messages
 * are returned oldest-first.
 */
bool poll(std::uint32_t& last_revision, Update& update);

}  // namespace log
}  // namespace debug
