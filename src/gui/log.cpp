#include "gui/log.hpp"

#include <atomic>
#include <deque>
#include <iterator>

#include "pros/rtos.hpp"

namespace debug {
namespace log {

namespace {

struct State {
    pros::Mutex mutex;
    std::deque<Message> pending;
    bool clear_pending = false;
    std::uint32_t dropped = 0;
    std::atomic<std::uint32_t> revision{0};
    std::atomic<bool> panicked{false};
};

// Function-local static: constructed on first use, so logging is safe
// regardless of static-initialization order.
State& state() {
    static State s;
    return s;
}

class Lock {
public:
    explicit Lock(pros::Mutex& m) : m_(m) { m_.take(); }
    ~Lock() { m_.give(); }
    Lock(const Lock&) = delete;
    Lock& operator=(const Lock&) = delete;

private:
    pros::Mutex& m_;
};

}  // namespace

void write(Level level, std::string text) {
    if (text.size() > MAX_TEXT) text.resize(MAX_TEXT);

    State& s = state();
    Lock lock(s.mutex);

    s.pending.push_back(Message{pros::millis(), level, std::move(text)});

    while (s.pending.size() > MAX_PENDING) {
        s.pending.pop_front();
        ++s.dropped;
    }

    if (level == Level::PANIC) s.panicked.store(true);
    s.revision.fetch_add(1);
}

void print(const std::string& message) { write(Level::INFO, message); }
void warn(const std::string& message) { write(Level::WARNING, message); }
void error(const std::string& message) { write(Level::ERROR, message); }
void panic(const std::string& message) { write(Level::PANIC, message); }

void clear() {
    State& s = state();
    Lock lock(s.mutex);
    s.pending.clear();
    s.dropped = 0;
    s.clear_pending = true;
    s.panicked.store(false);
    s.revision.fetch_add(1);
}

bool is_panicked() { return state().panicked.load(); }

void clear_panic() {
    State& s = state();
    Lock lock(s.mutex);
    s.panicked.store(false);
    s.revision.fetch_add(1);
}

bool poll(std::uint32_t& last_revision, Update& out) {
    State& s = state();

    // Fast path: nothing new, no mutex.
    const std::uint32_t revision = s.revision.load();
    if (revision == last_revision) return false;

    Lock lock(s.mutex);

    out.messages.assign(
        std::make_move_iterator(s.pending.begin()),
        std::make_move_iterator(s.pending.end()));
    s.pending.clear();

    out.cleared = s.clear_pending;
    out.dropped = s.dropped;
    out.panicked = s.panicked.load();

    s.clear_pending = false;
    s.dropped = 0;

    last_revision = s.revision.load();
    return true;
}

Update::Update() : cleared(false), panicked(false), dropped(0) {}

}  // namespace log
}  // namespace debug
