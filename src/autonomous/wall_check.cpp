#include "autonomous/wall_check.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>

#include "gui/log.hpp"
#include "pros/distance.hpp"

// The route step `wall SIDE [LIMIT]`: one distance sensor, one wall, one
// correction to the odometry. The simulator does the same sum in
// model-3d/src/main.js (wallFix); keep the two in step.
//
// MEASURE THESE ON THE ROBOT. The ports and the front and back positions are
// the ones in main.cpp (distance_sensor_..._port and ..._offset_x / _y). There
// the left and right positions are 0, 0 - not filled in - and the back one is
// written as 7 in AHEAD of the centre. Below, the back one is taken as 7 in
// BEHIND and the side ones as 6 in out from the centre line. Until the real
// numbers are in, every correction is off by the error in them.

namespace auton {
namespace {

constexpr double kPi = 3.14159265358979323846;

struct Sensor {
  int port;
  /** Inches ahead of the robot's centre. */
  double ahead;
  /** Inches to the left of the robot's centre. */
  double left;
  /** Which way it looks, radians from straight ahead, counter-clockwise. */
  double mounting;
};

// Order: FRONT, BACK, LEFT, RIGHT (the order of WallSide).
constexpr Sensor kSensors[4] = {
    {18, 7.878, 0.0, 0.0},
    {16, -7.0, 3.0, kPi},
    {13, 0.0, 6.0, kPi / 2.0},
    {19, 0.0, -6.0, -kPi / 2.0},
};
const char* const kNames[4] = {"front", "back", "left", "right"};

// Half the distance between opposite walls, inside face to inside face: the
// game manual gives 140.41 in (p137). The route file's coordinates are measured
// from the centre of the field, so the walls are at +/- this on both axes.
constexpr double kHalfField = 70.205;

// V5 Distance Sensor: 20 mm to 2000 mm.
constexpr double kMinReadingMm = 20.0;
constexpr double kMaxReadingMm = 2000.0;

// cos(20 degrees): how square to the wall the line of sight has to be.
constexpr double kSquareEnough = 0.9396926;

pros::Distance& sensor_on(int index) {
  static pros::Distance sensors[4] = {
      pros::Distance(static_cast<std::uint8_t>(kSensors[0].port)),
      pros::Distance(static_cast<std::uint8_t>(kSensors[1].port)),
      pros::Distance(static_cast<std::uint8_t>(kSensors[2].port)),
      pros::Distance(static_cast<std::uint8_t>(kSensors[3].port)),
  };
  return sensors[index];
}

void report(const char* name, const char* what, const WallCheckResult& result) {
  char message[debug::log::MAX_TEXT + 1];
  std::snprintf(message, sizeof(message),
                "[wall %s] %s: read %.1f in, expected %.1f in, moved %.2f in",
                name, what, result.reading, result.expected, result.moved);
  debug::log::print(message);
}

}  // namespace

bool parse_wall_side(const std::string& word, WallSide& side) {
  if (word == "front") {
    side = WallSide::FRONT;
  } else if (word == "back") {
    side = WallSide::BACK;
  } else if (word == "left") {
    side = WallSide::LEFT;
  } else if (word == "right") {
    side = WallSide::RIGHT;
  } else {
    return false;
  }
  return true;
}

WallCheckResult wall_check(drive::Drivetrain& drivetrain, WallSide side,
                           double limit, bool apply) {
  WallCheckResult result;
  const int index = static_cast<int>(side);
  const Sensor& sensor = kSensors[index];
  const char* name = kNames[index];

  const double reading_mm = sensor_on(index).get_distance();
  if (!(reading_mm >= kMinReadingMm && reading_mm <= kMaxReadingMm)) {
    report(name, "nothing in range, not used", result);
    return result;
  }
  result.reading = reading_mm / 25.4;

  const math::Point position = drivetrain.odometry().position();
  const double x = position.x.get_value();
  const double y = position.y.get_value();
  const double heading = drivetrain.odometry().heading();
  const double cosine = std::cos(heading);
  const double sine = std::sin(heading);

  // Where the sensor is and which way it looks, in field coordinates.
  const double sensor_x = x + cosine * sensor.ahead - sine * sensor.left;
  const double sensor_y = y + sine * sensor.ahead + cosine * sensor.left;
  const double ray_x = std::cos(heading + sensor.mounting);
  const double ray_y = std::sin(heading + sensor.mounting);

  // The wall it is looking at, and how far away that wall should be.
  bool along_x = true;
  if (ray_x > kSquareEnough) {
    result.expected = (kHalfField - sensor_x) / ray_x;
  } else if (ray_x < -kSquareEnough) {
    result.expected = (-kHalfField - sensor_x) / ray_x;
  } else if (ray_y > kSquareEnough) {
    along_x = false;
    result.expected = (kHalfField - sensor_y) / ray_y;
  } else if (ray_y < -kSquareEnough) {
    along_x = false;
    result.expected = (-kHalfField - sensor_y) / ray_y;
  } else {
    report(name, "not facing a wall squarely, not used", result);
    return result;
  }

  // Reading shorter than expected: the robot is nearer that wall than it
  // believes, by the difference, measured along the line of sight.
  const double move =
      (result.expected - result.reading) * (along_x ? ray_x : ray_y);
  if (std::fabs(move) > limit) {
    report(name, "too far from what was expected, not used", result);
    return result;
  }

  result.moved = move;
  if (!apply) {
    report(name, "log only, would move", result);
    return result;
  }
  result.used = true;
  drivetrain.odometry().reset_pose(along_x ? x + move : x,
                                   along_x ? y : y + move, heading);
  report(name, "used", result);
  return result;
}

}  // namespace auton
