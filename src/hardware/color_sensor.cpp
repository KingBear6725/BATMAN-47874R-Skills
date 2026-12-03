#include "color_sensor.hpp"

#include <cmath>

namespace hardware {

namespace {

// Readings below this saturation are treated as white/gray instead of being
// forced into the red, yellow, or blue category.
constexpr double min_saturation = 0.15;

struct PaletteEntry {
    double red;
    double green;
    double blue;
    const RGB* color;
    const char* name;
};

// Finds the palette color closest to the given reading. The reading is
// normalized by its largest channel so brightness does not affect the match.
// Only red, yellow, and blue are considered so each category covers a wide
// range of orange, green, or purple tints.
// The caller must guarantee that the color is finite, non-negative, and not
// completely black.
const PaletteEntry* closest_palette_entry(const RGB& color,
                                          double& distance) {
    static const PaletteEntry palette[] = {
        {1.0, 0.0, 0.0, &Color::RED, "red"},
        {1.0, 1.0, 0.0, &Color::YELLOW, "yellow"},
        {0.0, 0.0, 1.0, &Color::BLUE, "blue"},
    };

    const double max_channel =
        std::fmax(color.r(), std::fmax(color.g(), color.b()));
    const double red = color.r() / max_channel;
    const double green = color.g() / max_channel;
    const double blue = color.b() / max_channel;

    const PaletteEntry* closest_color = nullptr;
    distance = INFINITY;
    for (const auto& entry : palette) {
        const double red_delta = red - entry.red;
        const double green_delta = green - entry.green;
        const double blue_delta = blue - entry.blue;
        const double entry_distance = std::sqrt(red_delta * red_delta +
                                                green_delta * green_delta +
                                                blue_delta * blue_delta);
        if (entry_distance < distance) {
            distance = entry_distance;
            closest_color = &entry;
        }
    }

    return closest_color;
}

}  // namespace

ColorSensor::ColorSensor(int port) : sensor_(port) {sensor_.set_led_pwm(100); }

RGB ColorSensor::get_rgb() const {
    auto rgb = sensor_.get_rgb();
    constexpr double channel_scale = 255.0;
    return RGB(rgb.red / channel_scale, rgb.green / channel_scale,
               rgb.blue / channel_scale);
}

RGB ColorSensor::get_color() const {
    const auto reading = sensor_.get_rgb();
    if (!std::isfinite(reading.red) || !std::isfinite(reading.green) ||
        !std::isfinite(reading.blue) || !std::isfinite(reading.brightness) ||
        reading.red < 0.0 || reading.green < 0.0 || reading.blue < 0.0 ||
        reading.brightness < 0.0) {
        return Color::NONE;
    }

    if (reading.brightness <= 0.001) {
        return Color::BLACK;
    }

    const RGB rgb(reading.red, reading.green, reading.blue);
    const double max_channel =
        std::fmax(rgb.r(), std::fmax(rgb.g(), rgb.b()));
    if (max_channel == 0.0) {
        return Color::BLACK;
    }

    const double min_channel =
        std::fmin(rgb.r(), std::fmin(rgb.g(), rgb.b()));
    if ((max_channel - min_channel) / max_channel < min_saturation) {
        return Color::WHITE;
    }

    double distance = 0.0;
    const PaletteEntry* closest_color = closest_palette_entry(rgb, distance);
    return distance <= color_tolerance_ ? *closest_color->color : Color::NONE;
}

const char* color_name(const RGB& color) {
    if (!std::isfinite(color.r()) || !std::isfinite(color.g()) ||
        !std::isfinite(color.b()) || color.r() < 0.0 || color.g() < 0.0 ||
        color.b() < 0.0) {
        return "unknown";
    }

    const double max_channel =
        std::fmax(color.r(), std::fmax(color.g(), color.b()));
    if (max_channel == 0.0) {
        return "black";
    }

    const double min_channel =
        std::fmin(color.r(), std::fmin(color.g(), color.b()));
    if ((max_channel - min_channel) / max_channel < min_saturation) {
        return "white";
    }

    double distance = 0.0;
    return closest_palette_entry(color, distance)->name;
}

bool ColorSensor::set_color_tolerance(double tolerance) {
    constexpr double max_tolerance = 1.7320508075688772;
    if (!std::isfinite(tolerance) || tolerance < 0.0 ||
        tolerance > max_tolerance) {
        return false;
    }

    color_tolerance_ = tolerance;
    return true;
}



}  // namespace hardware
