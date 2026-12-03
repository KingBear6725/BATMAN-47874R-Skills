#pragma once

#include <array>
#include <atomic>
#include <cstdint>

#include "gui/log.hpp"
#include "localization/odometry.hpp"
#include "liblvgl/lvgl.h"
#include "main.h"
#include "pros/apix.h"

namespace debug {

/**
 * @brief Live odometry dashboard and log console for the V5 Brain.
 *
 * Startup presents a Matrix animation and bat signal before the log console.
 * Logging is queued by log::* and drained on the LVGL timer, so UI operations
 * remain on the LVGL task. Public methods serialize access to LVGL state.
 *
 * Create one Screen after LVGL initialization. If a monospace font is wanted,
 * define MONO_FONT to an LVGL font pointer before including this header.
 */
class Screen {
 public:
  static const std::size_t MAX_MESSAGES = 64;

  explicit Screen(localization::Odometry& odometry);
  ~Screen();

  Screen(const Screen&) = delete;
  Screen& operator=(const Screen&) = delete;

  /** Skip the splash sequence and show the console. */
  void show_log();

  /** Scroll the console upward by one configured step. */
  void scroll_up();

  /** Scroll the console downward by one configured step. */
  void scroll_down();

  /** Scroll to the newest message and resume auto-follow. */
  void scroll_to_latest();

  /** Clear console history and the panic latch. */
  void clear();

  /** Return whether the splash screen is currently active. */
  bool is_showing_splash() const;

 private:
  static const int MATRIX_COLUMNS = 24;
  static const int MATRIX_ROWS = 16;
  static const std::uint32_t MATRIX_INTERVAL = 75;
  static const std::uint32_t MATRIX_DURATION = 2800;
  static const std::uint32_t LOG_POLL_INTERVAL = 50;
  static const std::int32_t SCROLL_STEP = 100;
  static const std::int32_t FOLLOW_THRESHOLD = 12;

  enum class Action {
    SCROLL_UP,
    SCROLL_DOWN,
    LATEST,
    CLEAR
  };

  struct ButtonContext {
    ButtonContext();
    Screen* screen;
    Action action;
  };

  struct MatrixColumn {
    MatrixColumn();
    lv_obj_t* label;
    char text[MATRIX_ROWS * 2];
    int head;
    int trail;
    int speed;
  };

  void init_splash();
  void init_log_ui();
  lv_obj_t* make_button(lv_obj_t* parent, const char* text, Action action,
                        std::size_t slot);
  void update_matrix();
  void respawn_column(MatrixColumn& column);
  void reveal_signal();
  void start_pulse();
  std::uint32_t next_random();
  void enter_log_screen();
  void stop_splash_animation();
  void pump_log();
  void append_message(const log::Message& message);
  void update_count(std::uint32_t count);
  void update_pose();
  void set_panic_display(bool panicked);

  static void matrix_timer_cb(lv_timer_t* timer);
  static void splash_timer_cb(lv_timer_t* timer);
  static void log_timer_cb(lv_timer_t* timer);
  static void show_log_button_cb(lv_event_t* event);
  static void button_cb(lv_event_t* event);
  static void scroll_end_cb(lv_event_t* event);
  static void pulse_anim_cb(void* variable, std::int32_t value);

  localization::Odometry& odometry_;
  pros::Mutex mutex_;
  std::atomic<bool> showing_splash_;
  std::uint32_t last_revision_;
  std::uint32_t rng_state_;
  std::uint32_t splash_start_time_;
  std::uint32_t displayed_count_;
  bool follow_latest_;
  bool panic_displayed_;

  lv_obj_t* screen_;
  lv_obj_t* header_;
  lv_obj_t* status_label_;
  lv_obj_t* count_label_;
  lv_obj_t* log_container_;
  lv_obj_t* footer_;
  lv_obj_t* splash_screen_;
  lv_obj_t* matrix_layer_;
  lv_obj_t* signal_layer_;
  lv_obj_t* bat_label_;
  lv_obj_t* pose_label_;
  std::array<char, 96> pose_text_;
  std::array<MatrixColumn, MATRIX_COLUMNS> matrix_;
  lv_timer_t* matrix_timer_;
  lv_timer_t* splash_timer_;
  lv_timer_t* log_timer_;
  std::array<ButtonContext, 4> button_contexts_;
};

}  // namespace debug
