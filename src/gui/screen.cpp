#include "gui/screen.hpp"

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "mathlib/arithmetic/arithmetic.hpp"

namespace debug {

using std::int32_t;
using std::size_t;
using std::uint32_t;

namespace {

// ============================================================
// Theme
// ============================================================

namespace color {
constexpr uint32_t SPLASH_BG = 0x000000;
constexpr uint32_t MATRIX = 0x20FF70;
constexpr uint32_t TITLE = 0x39FF88;
constexpr uint32_t SUBTITLE = 0x1DCC5C;
constexpr uint32_t SIGNAL = 0x25FF70;
constexpr uint32_t SPLASH_BTN_BG = 0x12351F;
constexpr uint32_t SPLASH_BTN_TEXT = 0x55FF99;

constexpr uint32_t CONSOLE_BG = 0x0B0D10;
constexpr uint32_t SCREEN_BG = 0x101318;
constexpr uint32_t BAR_BG = 0x1B1F26;
constexpr uint32_t BAR_PANIC_BG = 0x4A1515;
constexpr uint32_t CLEAR_BTN_BG = 0x6B2222;
constexpr uint32_t WHITE = 0xFFFFFF;
constexpr uint32_t ONLINE = 0x55DD88;
constexpr uint32_t PANIC = 0xFF4444;
constexpr uint32_t MUTED = 0x777D88;
}  // namespace color

const char* const BAT_SIGNAL =
    "                  1   1                  \n"
    "     111111       11 11       111111     \n"
    "  111111111       11111       111111111  \n"
    " 11111111111     1111111     11111111111 \n"
    "11111111111111111116711111111111111111111\n"
    " 111111111111111111111111111111111111111 \n"
    "  111111 1111111 1111111 1111111 111111  \n"
    "   111     111     111     111     111   \n"
    "    1       1      111      1       1    \n"
    "                    1                    \n";

const char GLYPHS[] = "01ABCDEFGHIJKLMNOPQRSTUVWXYZ!@#$%^&*+-=<>?/|";
constexpr int GLYPH_COUNT = sizeof(GLYPHS) - 1;

const lv_font_t* mono_font() {
#ifdef MONO_FONT
    return MONO_FONT;
#else
    return nullptr;  // keep LVGL's default font
#endif
}

void apply_mono(lv_obj_t* obj) {
    if (const lv_font_t* font = mono_font()) {
        lv_obj_set_style_text_font(obj, font, LV_PART_MAIN);
    }
}

// ============================================================
// Locking helpers
// ============================================================

class Guard {
public:
    explicit Guard(pros::Mutex& m) : m_(m) { m_.take(); }
    ~Guard() { m_.give(); }
    Guard(const Guard&) = delete;
    Guard& operator=(const Guard&) = delete;

private:
    pros::Mutex& m_;
};

// Never blocks: used by LVGL timer callbacks so the LVGL task can't stall.
class TryGuard {
public:
    explicit TryGuard(pros::Mutex& m) : m_(m), owned_(m.take(0)) {}
    ~TryGuard() {
        if (owned_) m_.give();
    }
    TryGuard(const TryGuard&) = delete;
    TryGuard& operator=(const TryGuard&) = delete;
    explicit operator bool() const { return owned_; }

private:
    pros::Mutex& m_;
    bool owned_;
};

// ============================================================
// Shared per-level label styles (one style, many labels)
// ============================================================

lv_style_t* level_styles() {
    static lv_style_t styles[4];
    static bool ready = false;

    if (!ready) {
        const uint32_t colors[4] = {0xA8B0BD, 0xF2C94C, 0xFF8A65, color::PANIC};
        for (int i = 0; i < 4; ++i) {
            lv_style_init(&styles[i]);
            lv_style_set_text_color(&styles[i], lv_color_hex(colors[i]));
            lv_style_set_width(&styles[i], LV_PCT(100));
            lv_style_set_pad_bottom(&styles[i], 3);
        }
        ready = true;
    }
    return styles;
}

const char* level_name(log::Level level) {
    switch (level) {
        case log::Level::INFO: return "INFO";
        case log::Level::WARNING: return "WARN";
        case log::Level::ERROR: return "ERROR";
        case log::Level::PANIC: return "PANIC";
    }
    return "UNKNOWN";
}

// ============================================================
// Object helpers
// ============================================================

// Flat, borderless, non-scrolling container.
void style_plain(lv_obj_t* obj, uint32_t bg) {
    lv_obj_set_style_pad_all(obj, 0, LV_PART_MAIN);
    lv_obj_set_style_bg_color(obj, lv_color_hex(bg), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(obj, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_width(obj, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(obj, 0, LV_PART_MAIN);
    lv_obj_remove_flag(obj, LV_OBJ_FLAG_SCROLLABLE);
}

// Transparent full-size layer: lets us show/hide a whole group in one call.
lv_obj_t* make_layer(lv_obj_t* parent) {
    lv_obj_t* layer = lv_obj_create(parent);
    lv_obj_set_size(layer, LV_PCT(100), LV_PCT(100));
    style_plain(layer, 0x000000);
    lv_obj_set_style_bg_opa(layer, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_remove_flag(layer, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_pos(layer, 0, 0);
    return layer;
}

}  // namespace

// ============================================================
// Construction / destruction
// ============================================================

const std::size_t Screen::MAX_MESSAGES;

Screen::ButtonContext::ButtonContext()
    : screen(NULL), action(Action::LATEST) {}

Screen::MatrixColumn::MatrixColumn()
    : label(NULL), head(0), trail(0), speed(1) {}

Screen::Screen(localization::Odometry& odometry)
    : odometry_(odometry),
      showing_splash_(true),
      last_revision_(0),
      rng_state_(0x1234ABCDu),
      splash_start_time_(0),
      displayed_count_(0xFFFFFFFFu),
      follow_latest_(true),
      panic_displayed_(false),
      screen_(NULL),
      header_(NULL),
      status_label_(NULL),
      count_label_(NULL),
      log_container_(NULL),
      footer_(NULL),
      splash_screen_(NULL),
      matrix_layer_(NULL),
      signal_layer_(NULL),
      bat_label_(NULL),
      pose_label_(NULL),
      pose_text_(),
      matrix_(),
      matrix_timer_(NULL),
      splash_timer_(NULL),
      log_timer_(NULL),
      button_contexts_() {
    {
        Guard lock(mutex_);

        rng_state_ = (pros::millis() | 1u) ^ 0x9E3779B9u;

        level_styles();  // make sure shared styles exist
        init_splash();
        init_log_ui();

        lv_screen_load(splash_screen_);

        splash_start_time_ = pros::millis();
        showing_splash_.store(true);

        matrix_timer_ = lv_timer_create(matrix_timer_cb, MATRIX_INTERVAL, this);
        splash_timer_ = lv_timer_create(splash_timer_cb, 50, this);
        log_timer_ = lv_timer_create(log_timer_cb, LOG_POLL_INTERVAL, this);
    }

    log::print("Screen initialized");
}

Screen::~Screen() {
    Guard lock(mutex_);

    if (matrix_timer_) lv_timer_delete(matrix_timer_);
    if (splash_timer_) lv_timer_delete(splash_timer_);
    if (log_timer_) lv_timer_delete(log_timer_);
    matrix_timer_ = splash_timer_ = log_timer_ = nullptr;

    lv_anim_delete(this, pulse_anim_cb);

    // Never delete the active screen: swap in a blank one first.
    lv_obj_t* blank = lv_obj_create(nullptr);
    lv_screen_load(blank);

    if (splash_screen_) lv_obj_delete(splash_screen_);
    if (screen_) lv_obj_delete(screen_);
    splash_screen_ = screen_ = nullptr;
}

// ============================================================
// Splash screen
// ============================================================

void Screen::init_splash() {
    splash_screen_ = lv_obj_create(nullptr);
    lv_obj_set_size(splash_screen_, LV_PCT(100), LV_PCT(100));
    style_plain(splash_screen_, color::SPLASH_BG);

    matrix_layer_ = make_layer(splash_screen_);
    signal_layer_ = make_layer(splash_screen_);
    lv_obj_add_flag(signal_layer_, LV_OBJ_FLAG_HIDDEN);

    // ---- Matrix columns ---------------------------------------------
    for (int i = 0; i < MATRIX_COLUMNS; ++i) {
        MatrixColumn& col = matrix_[i];

        for (int row = 0; row < MATRIX_ROWS; ++row) {
            col.text[row * 2] = ' ';
            col.text[row * 2 + 1] = '\n';
        }
        col.text[MATRIX_ROWS * 2 - 1] = '\0';

        col.label = lv_label_create(matrix_layer_);
        // Static text: LVGL reads our buffer directly, so updating the
        // animation never allocates or copies.
        lv_label_set_text_static(col.label, col.text);
        lv_label_set_long_mode(col.label, LV_LABEL_LONG_CLIP);
        lv_obj_set_width(col.label, 18);
        lv_obj_set_pos(col.label, 2 + i * 20, 0);
        lv_obj_set_style_text_align(col.label, LV_TEXT_ALIGN_CENTER, LV_PART_MAIN);
        lv_obj_set_style_text_color(col.label, lv_color_hex(color::MATRIX), LV_PART_MAIN);
        lv_obj_set_style_text_opa(col.label, LV_OPA_80, LV_PART_MAIN);
        apply_mono(col.label);

        respawn_column(col);
        col.head = -static_cast<int>(next_random() % MATRIX_ROWS);  // stagger start
    }

        // ---- Layout: [ bat pane | info column ] ------------------------------
        constexpr int MARGIN = 8;
        constexpr int INFO_W = 176;  // right column width
        constexpr int GAP = 6;

        // ---- Left pane: bat signal -------------------------------------------
        lv_obj_t* bat_pane = lv_obj_create(signal_layer_);
        lv_obj_set_size(bat_pane, LV_PCT(100), LV_PCT(100));
        style_plain(bat_pane, 0x000000);
        lv_obj_set_style_bg_opa(bat_pane, LV_OPA_TRANSP, LV_PART_MAIN);
        lv_obj_remove_flag(bat_pane, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_set_width(bat_pane, 480 - INFO_W - MARGIN * 2);
        lv_obj_align(bat_pane, LV_ALIGN_LEFT_MID, MARGIN, 0);

        bat_label_ = lv_label_create(bat_pane);
        lv_label_set_text_static(bat_label_, BAT_SIGNAL);
        lv_obj_center(bat_label_);
        lv_obj_set_style_text_line_space(bat_label_, 0, LV_PART_MAIN);
        lv_obj_set_style_text_align(bat_label_, LV_TEXT_ALIGN_CENTER, LV_PART_MAIN);
        lv_obj_set_style_text_color(bat_label_, lv_color_hex(color::SIGNAL), LV_PART_MAIN);
        apply_mono(bat_label_);

        // ---- Right pane: flex column (title / team / pose / button) ----------
        lv_obj_t* info = lv_obj_create(signal_layer_);
        lv_obj_set_size(info, INFO_W, LV_PCT(100));
        style_plain(info, 0x000000);
        lv_obj_set_style_bg_opa(info, LV_OPA_TRANSP, LV_PART_MAIN);
        lv_obj_remove_flag(info, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_align(info, LV_ALIGN_RIGHT_MID, -MARGIN, 0);
        lv_obj_set_flex_flow(info, LV_FLEX_FLOW_COLUMN);
        lv_obj_set_flex_align(info, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER,
                            LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_pad_row(info, GAP, LV_PART_MAIN);

        lv_obj_t* title = lv_label_create(info);
        lv_label_set_text(title, "BATMAN");
        lv_obj_set_style_text_color(title, lv_color_hex(color::TITLE), LV_PART_MAIN);

        lv_obj_t* subtitle = lv_label_create(info);
        lv_label_set_text(subtitle, "47874 R");
        lv_obj_set_style_text_color(subtitle, lv_color_hex(color::SUBTITLE), LV_PART_MAIN);

        // Live odometry panel (sizes to its text)
        lv_obj_t* pose_panel = lv_obj_create(info);
        lv_obj_set_size(pose_panel, LV_PCT(100), LV_SIZE_CONTENT);
        lv_obj_set_style_bg_color(pose_panel, lv_color_hex(color::CONSOLE_BG), LV_PART_MAIN);
        lv_obj_set_style_bg_opa(pose_panel, LV_OPA_90, LV_PART_MAIN);
        lv_obj_set_style_border_color(pose_panel, lv_color_hex(color::MATRIX), LV_PART_MAIN);
        lv_obj_set_style_border_width(pose_panel, 1, LV_PART_MAIN);
        lv_obj_set_style_radius(pose_panel, 5, LV_PART_MAIN);
        lv_obj_set_style_pad_all(pose_panel, 6, LV_PART_MAIN);
        lv_obj_remove_flag(pose_panel, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_remove_flag(pose_panel, LV_OBJ_FLAG_CLICKABLE);

        pose_label_ = lv_label_create(pose_panel);
        lv_obj_set_width(pose_label_, LV_PCT(100));
        lv_obj_set_style_text_align(pose_label_, LV_TEXT_ALIGN_LEFT, LV_PART_MAIN);
        lv_obj_set_style_text_color(pose_label_, lv_color_hex(color::WHITE), LV_PART_MAIN);
        apply_mono(pose_label_);

        // Placeholder until the first pose arrives (buffer must outlive the label)
        std::strncpy(pose_text_.data(), "X:  --\nY:  --\nH:  --", pose_text_.size() - 1);
        pose_text_.back() = '\0';
        lv_label_set_text_static(pose_label_, pose_text_.data());
        update_pose();

        // SHOW LOG button
        lv_obj_t* button = lv_button_create(info);
        lv_obj_set_size(button, LV_PCT(100), 40);
        lv_obj_set_style_bg_color(button, lv_color_hex(color::SPLASH_BTN_BG), LV_PART_MAIN);
        lv_obj_set_style_border_color(button, lv_color_hex(color::MATRIX), LV_PART_MAIN);
        lv_obj_set_style_border_width(button, 1, LV_PART_MAIN);
        lv_obj_set_style_radius(button, 5, LV_PART_MAIN);
        lv_obj_add_event_cb(button, show_log_button_cb, LV_EVENT_CLICKED, this);

        lv_obj_t* label = lv_label_create(button);
        lv_label_set_text(label, "SHOW LOG");
        lv_obj_center(label);
        lv_obj_set_style_text_color(label, lv_color_hex(color::SPLASH_BTN_TEXT), LV_PART_MAIN);
}

uint32_t Screen::next_random() {
    // xorshift32: fast, allocation-free, good enough for visuals.
    rng_state_ ^= rng_state_ << 13;
    rng_state_ ^= rng_state_ >> 17;
    rng_state_ ^= rng_state_ << 5;
    return rng_state_;
}

void Screen::respawn_column(MatrixColumn& column) {
    column.head = -static_cast<int>(next_random() % 10);
    column.trail = 4 + static_cast<int>(next_random() % 8);
    column.speed = 1 + static_cast<int>(next_random() % 2);
}

void Screen::update_matrix() {
    for (MatrixColumn& col : matrix_) {
        col.head += col.speed;
        if (col.head - col.trail >= MATRIX_ROWS) respawn_column(col);

        for (int row = 0; row < MATRIX_ROWS; ++row) {
            char& cell = col.text[row * 2];
            const bool lit = row <= col.head && row > col.head - col.trail;

            if (!lit) {
                cell = ' ';
            } else if (row == col.head || cell == ' ' || (next_random() & 7) == 0) {
                // Head always gets a fresh glyph; the trail only mutates
                // occasionally, which looks better and flickers less.
                cell = GLYPHS[next_random() % GLYPH_COUNT];
            }
        }

        lv_obj_invalidate(col.label);  // same size, only redraw this column
    }
}

void Screen::reveal_signal() {
    if (matrix_timer_) {
        lv_timer_delete(matrix_timer_);
        matrix_timer_ = nullptr;
    }

    // Two flag changes swap the whole scene: no per-object staggering.
    lv_obj_add_flag(matrix_layer_, LV_OBJ_FLAG_HIDDEN);
    lv_obj_remove_flag(signal_layer_, LV_OBJ_FLAG_HIDDEN);

    start_pulse();
}

void Screen::start_pulse() {
    lv_anim_t anim;
    lv_anim_init(&anim);
    lv_anim_set_var(&anim, this);
    lv_anim_set_exec_cb(&anim, pulse_anim_cb);
    lv_anim_set_values(&anim, 150, 255);
    lv_anim_set_duration(&anim, 1100);
    lv_anim_set_playback_duration(&anim, 1100);
    lv_anim_set_repeat_count(&anim, LV_ANIM_REPEAT_INFINITE);
    lv_anim_set_path_cb(&anim, lv_anim_path_ease_in_out);
    lv_anim_start(&anim);
}

void Screen::pulse_anim_cb(void* var, int32_t value) {
    Screen* self = static_cast<Screen*>(var);
    if (self && self->bat_label_) {
        lv_obj_set_style_text_opa(self->bat_label_, static_cast<lv_opa_t>(value), LV_PART_MAIN);
    }
}

void Screen::stop_splash_animation() {
    if (matrix_timer_) {
        lv_timer_delete(matrix_timer_);
        matrix_timer_ = nullptr;
    }
    if (splash_timer_) {
        lv_timer_delete(splash_timer_);
        splash_timer_ = nullptr;
    }
    lv_anim_delete(this, pulse_anim_cb);
}

// ============================================================
// Console UI
// ============================================================

lv_obj_t* Screen::make_button(lv_obj_t* parent, const char* text, Action action,
                              size_t slot) {
    button_contexts_[slot].screen = this;
    button_contexts_[slot].action = action;

    lv_obj_t* button = lv_button_create(parent);
    lv_obj_set_size(button, 80, 38);
    lv_obj_add_event_cb(button, button_cb, LV_EVENT_CLICKED, &button_contexts_[slot]);

    if (action == Action::CLEAR) {
        lv_obj_set_style_bg_color(button, lv_color_hex(color::CLEAR_BTN_BG), LV_PART_MAIN);
    }

    lv_obj_t* label = lv_label_create(button);
    lv_label_set_text(label, text);
    lv_obj_center(label);
    return button;
}

void Screen::init_log_ui() {
    // Flex column: header | log (grows) | footer. Nothing overlaps and
    // nothing needs hand-tuned pixel offsets.
    screen_ = lv_obj_create(nullptr);
    lv_obj_set_size(screen_, LV_PCT(100), LV_PCT(100));
    style_plain(screen_, color::SCREEN_BG);
    lv_obj_set_flex_flow(screen_, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(screen_, 0, LV_PART_MAIN);

    // ---- Header ---------------------------------------------------------
    header_ = lv_obj_create(screen_);
    lv_obj_set_size(header_, LV_PCT(100), 36);
    style_plain(header_, color::BAR_BG);
    lv_obj_set_style_pad_hor(header_, 10, LV_PART_MAIN);
    lv_obj_set_flex_flow(header_, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(header_, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER,
                          LV_FLEX_ALIGN_CENTER);

    lv_obj_t* title = lv_label_create(header_);
    lv_label_set_text(title, "BATMAN // DEBUG CONSOLE");
    lv_obj_set_style_text_color(title, lv_color_hex(color::WHITE), LV_PART_MAIN);

    count_label_ = lv_label_create(header_);
    lv_label_set_text(count_label_, "0 messages");
    lv_obj_set_style_text_color(count_label_, lv_color_hex(color::MUTED), LV_PART_MAIN);

    status_label_ = lv_label_create(header_);
    lv_label_set_text(status_label_, "ONLINE");
    lv_obj_set_style_text_color(status_label_, lv_color_hex(color::ONLINE), LV_PART_MAIN);

    // ---- Log container ----------------------------------------------------
    log_container_ = lv_obj_create(screen_);
    lv_obj_set_width(log_container_, LV_PCT(100));
    lv_obj_set_flex_grow(log_container_, 1);
    style_plain(log_container_, color::CONSOLE_BG);
    lv_obj_set_style_pad_hor(log_container_, 8, LV_PART_MAIN);
    lv_obj_set_style_pad_ver(log_container_, 4, LV_PART_MAIN);
    lv_obj_set_style_pad_row(log_container_, 2, LV_PART_MAIN);
    lv_obj_set_flex_flow(log_container_, LV_FLEX_FLOW_COLUMN);
    lv_obj_add_flag(log_container_, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_remove_flag(log_container_, LV_OBJ_FLAG_SCROLL_ELASTIC);  // no rubber-band redraws
    lv_obj_set_scroll_dir(log_container_, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(log_container_, LV_SCROLLBAR_MODE_AUTO);
    lv_obj_add_event_cb(log_container_, scroll_end_cb, LV_EVENT_SCROLL_END, this);

    // ---- Footer -------------------------------------------------------------
    footer_ = lv_obj_create(screen_);
    lv_obj_set_size(footer_, LV_PCT(100), 48);
    style_plain(footer_, color::BAR_BG);
    lv_obj_set_style_pad_all(footer_, 5, LV_PART_MAIN);
    lv_obj_set_flex_flow(footer_, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(footer_, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER,
                          LV_FLEX_ALIGN_CENTER);

    make_button(footer_, "UP", Action::SCROLL_UP, 0);
    make_button(footer_, "DOWN", Action::SCROLL_DOWN, 1);
    make_button(footer_, "LATEST", Action::LATEST, 2);
    make_button(footer_, "CLEAR", Action::CLEAR, 3);
}

// ============================================================
// Log pump: LVGL-side consumer of debug::log
// ============================================================

void Screen::append_message(const log::Message& message) {
    char buffer[log::MAX_TEXT + 32];
    std::snprintf(buffer, sizeof(buffer), "[%lu.%03lu] %-5s %s",
                  static_cast<unsigned long>(message.timestamp / 1000),
                  static_cast<unsigned long>(message.timestamp % 1000),
                  level_name(message.level), message.text.c_str());

    lv_obj_t* label = lv_label_create(log_container_);
    lv_label_set_text(label, buffer);
    lv_label_set_long_mode(label, LV_LABEL_LONG_WRAP);
    lv_obj_add_style(label, &level_styles()[static_cast<size_t>(message.level)], 0);
}

void Screen::update_count(uint32_t count) {
    if (count == displayed_count_) return;  // only touch the label on change
    displayed_count_ = count;

    char buffer[24];
    std::snprintf(buffer, sizeof(buffer), "%u messages", static_cast<unsigned>(count));
    lv_label_set_text(count_label_, buffer);
}

void Screen::update_pose() {
    if (!showing_splash_.load()) return;  // label only visible on splash

    localization::Pose pose;
    if (!odometry_.try_pose(pose)) return;  // never stall the LVGL task

    const double heading_degrees = pose.heading * 180.0 / math::PI;
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer),
                  "X:  %.1f in\nY:  %.1f in\nH:  %.1f deg",
                  pose.position.x.get_value(),
                  pose.position.y.get_value(), heading_degrees);
    if (std::strcmp(pose_text_.data(), buffer) == 0) return;
    std::strncpy(pose_text_.data(), buffer, pose_text_.size() - 1);
    pose_text_.back() = '\0';
    lv_label_set_text_static(pose_label_, pose_text_.data());
    lv_obj_invalidate(pose_label_);
}

void Screen::set_panic_display(bool panicked) {
    if (panicked == panic_displayed_) return;  // no redundant restyling
    panic_displayed_ = panicked;

    lv_obj_set_style_bg_color(header_, lv_color_hex(panicked ? color::BAR_PANIC_BG : color::BAR_BG),
                              LV_PART_MAIN);
    lv_label_set_text(status_label_, panicked ? "PANIC" : "ONLINE");
    lv_obj_set_style_text_color(status_label_,
                                lv_color_hex(panicked ? color::PANIC : color::ONLINE),
                                LV_PART_MAIN);

    // A panic should never be hidden behind the splash.
    if (panicked) enter_log_screen();
}

void Screen::pump_log() {
    log::Update update;
    if (!log::poll(last_revision_, update)) return;  // nothing changed: ~free

    bool changed = false;

    if (update.cleared) {
        lv_obj_clean(log_container_);
        follow_latest_ = true;
        changed = true;
    }

    // In a burst, only the newest MAX_MESSAGES can survive anyway.
    const size_t total = update.messages.size();
    const size_t first = total > MAX_MESSAGES ? total - MAX_MESSAGES : 0;
    for (size_t i = first; i < total; ++i) {
        append_message(update.messages[i]);
        changed = true;
    }

    const std::uint32_t dropped =
        update.dropped + static_cast<std::uint32_t>(first);
    if (dropped > 0) {
        char note[64];
        std::snprintf(note, sizeof(note), "%u log messages dropped",
                      static_cast<unsigned>(dropped));
        append_message(log::Message{pros::millis(), log::Level::WARNING, note});
        changed = true;
    }

    if (changed) {
        uint32_t count = lv_obj_get_child_count(log_container_);
        while (count > MAX_MESSAGES) {
            lv_obj_delete(lv_obj_get_child(log_container_, 0));
            --count;
        }
        update_count(count);

        if (follow_latest_) {
            lv_obj_update_layout(log_container_);  // one layout pass per batch
            lv_obj_scroll_to_y(log_container_, LV_COORD_MAX, LV_ANIM_OFF);
        }
    }

    set_panic_display(update.panicked);
}

// ============================================================
// Public API
// ============================================================

void Screen::enter_log_screen() {
    if (!showing_splash_.load()) return;
    showing_splash_ = false;

    stop_splash_animation();
    lv_screen_load(screen_);
}

void Screen::show_log() {
    Guard lock(mutex_);
    enter_log_screen();
}

void Screen::scroll_up() {
    Guard lock(mutex_);
    follow_latest_ = false;
    lv_obj_scroll_by(log_container_, 0, SCROLL_STEP, LV_ANIM_ON);
}

void Screen::scroll_down() {
    Guard lock(mutex_);
    lv_obj_scroll_by(log_container_, 0, -SCROLL_STEP, LV_ANIM_ON);
}

void Screen::scroll_to_latest() {
    Guard lock(mutex_);
    follow_latest_ = true;
    lv_obj_scroll_to_y(log_container_, LV_COORD_MAX, LV_ANIM_ON);
}

void Screen::clear() {
    Guard lock(mutex_);
    log::clear();
    pump_log();  // apply immediately instead of waiting for the next tick
}

// ============================================================
// LVGL callbacks
// ============================================================

void Screen::matrix_timer_cb(lv_timer_t* timer) {
    Screen* self = static_cast<Screen*>(lv_timer_get_user_data(timer));
    if (!self) return;

    TryGuard lock(self->mutex_);
    if (!lock || !self->showing_splash_.load()) return;

    self->update_matrix();
}

void Screen::splash_timer_cb(lv_timer_t* timer) {
    Screen* self = static_cast<Screen*>(lv_timer_get_user_data(timer));
    if (!self) return;

    TryGuard lock(self->mutex_);
    if (!lock || !self->showing_splash_.load()) return;

    if (pros::millis() - self->splash_start_time_ < MATRIX_DURATION) return;

    // Runs exactly once: reveal the bat, then retire this timer.
    self->reveal_signal();
    lv_timer_delete(timer);
    self->splash_timer_ = nullptr;
}

void Screen::log_timer_cb(lv_timer_t* timer) {
    Screen* self = static_cast<Screen*>(lv_timer_get_user_data(timer));
    if (!self) return;

    TryGuard lock(self->mutex_);
    if (!lock) return;  // try again next tick

    self->pump_log();
    self->update_pose();
}

void Screen::show_log_button_cb(lv_event_t* event) {
    Screen* self = static_cast<Screen*>(lv_event_get_user_data(event));
    if (self) self->show_log();
}

void Screen::button_cb(lv_event_t* event) {
    ButtonContext* context = static_cast<ButtonContext*>(lv_event_get_user_data(event));
    if (!context || !context->screen) return;

    switch (context->action) {
        case Action::SCROLL_UP: context->screen->scroll_up(); break;
        case Action::SCROLL_DOWN: context->screen->scroll_down(); break;
        case Action::LATEST: context->screen->scroll_to_latest(); break;
        case Action::CLEAR: context->screen->clear(); break;
    }
}

void Screen::scroll_end_cb(lv_event_t* event) {
    Screen* self = static_cast<Screen*>(lv_event_get_user_data(event));
    if (!self || !self->log_container_) return;

    // Auto-follow new messages only while the user is parked at the bottom;
    // if they scroll up to read, new messages stop yanking the view away.
    self->follow_latest_ =
        lv_obj_get_scroll_bottom(self->log_container_) <= FOLLOW_THRESHOLD;
}

bool Screen::is_showing_splash() const {
    return showing_splash_.load();
}

}  // namespace debug
