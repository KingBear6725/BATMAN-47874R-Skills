#pragma once

#include "main.h"

namespace hardware {

class RGB {
 public:
  RGB() = default;
  RGB(double r, double g, double b) : red_(r), green_(g), blue_(b) {}

  double r() const { return red_; }
  double g() const { return green_; }
  double b() const { return blue_; }

  void set_r(double r) { red_ = r; }
  void set_g(double g) { green_ = g; }
  void set_b(double b) { blue_ = b; }

  bool operator==(const RGB& other) const {
    return red_ == other.red_ && green_ == other.green_ &&
           blue_ == other.blue_;
  }

  bool operator!=(const RGB& other) const { return !(*this == other); }

 private:
  double red_ = 0.0;
  double green_ = 0.0;
  double blue_ = 0.0;
};

struct Color {
    inline static const RGB RED    {1.0, 0.0, 0.0};
    inline static const RGB GREEN  {0.0, 1.0, 0.0};
    inline static const RGB BLUE   {0.0, 0.0, 1.0};
    inline static const RGB YELLOW {1.0, 1.0, 0.0};
    inline static const RGB ORANGE {1.0, 0.5, 0.0};
    inline static const RGB PURPLE {0.5, 0.0, 0.5};
    inline static const RGB WHITE  {1.0, 1.0, 1.0};
    inline static const RGB BLACK  {0.0, 0.0, 0.0};
    inline static const RGB NONE   {-1.0, -1.0, -1.0};
};

// Returns a human-readable name for a color. Readings are matched to the
// closest of the broad red, yellow, or blue categories. Low-saturation
// readings return "white", no light returns "black", and invalid readings
// (including Color::NONE) return "unknown".
const char* color_name(const RGB& color);

class ColorSensor {
 public:
  explicit ColorSensor(int port);

  // Returns PROS RGB channels normalized from 0-255 to 0-1.
  RGB get_rgb() const;

  // Returns the closest of red, yellow, or blue. Readings with too little
  // color (white/gray) and no light (black) are also reported.
  RGB get_color() const;

  // Tolerance is Euclidean distance from the normalized palette color.
  // The default is deliberately wide so red, yellow, and blue still match
  // under different lighting and sensor readings.
  // Returns false if tolerance is outside the range [0, sqrt(3)].
  bool set_color_tolerance(double tolerance);
  double get_color_tolerance() const { return color_tolerance_; }

  double get_distance();
     
 private:
  mutable pros::Optical sensor_;
  // Larger than the furthest possible normalized reading (~1.118) from the
  // closest red/yellow/blue palette entry, so saturated colors always match.
  double color_tolerance_ = 1.2;
};

}  // namespace hardware