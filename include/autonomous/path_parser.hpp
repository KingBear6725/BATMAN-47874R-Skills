#pragma once

#include <cstddef>
#include <string>
#include <vector>
#include <map>
#include <functional>

#include "mathlib/units/angleunit.hpp"
#include "mathlib/units/coordinate.hpp"
#include "mathlib/units/powerunit.hpp"

namespace path {

struct PathPoint {
    /** Field coordinates, in inches. */
    math::fieldunit<> x;
    math::fieldunit<> y;
    /** Raw PROS motor command, in the range [0, 127]. */
    math::powerunit<math::PowerUnits::RAW_VOLTAGE> speed;

    // Heading is always populated after successful parsing.
    // Convention: degrees clockwise from +Y (north), matching PATH.JERRYIO.
    math::angle<math::AngleUnits::DEGREES> heading;
    bool heading_was_explicit;

    PathPoint()
        : x(0.0), y(0.0), speed(0.0), heading(0.0),
          heading_was_explicit(false) {}

    PathPoint(double x_value, double y_value, double speed_value)
        : x(x_value), y(y_value), speed(speed_value), heading(0.0),
          heading_was_explicit(false) {}
};

enum class ParseErrorCode {
    None,
    MissingPointsStart,
    NoPoints,
    MalformedPoint,
    InvalidNumber,
    NonFiniteNumber,
    InvalidFieldCount,
    InvalidOption
};

struct ParseError {
    ParseErrorCode code;
    std::size_t line;
    std::string message;

    ParseError() : code(ParseErrorCode::None), line(0), message() {}
};

struct ParseOptions {
    // A one-point path has no direction to infer. Use this heading for that
    // special case; default is 0 degrees.
    math::angle<math::AngleUnits::DEGREES> single_point_heading;

    // If true, headings are inferred from adjacent positions, then explicit
    // headings in the file override inferred values at their respective
    // points. If false, preserve explicit headings and infer only missing ones.
    bool explicit_headings_override_inferred;

    ParseOptions()
        : single_point_heading(0.0),
          explicit_headings_override_inferred(true) {}
};

struct ParsedPath {
    std::string name;
    std::vector<PathPoint> points;
    std::map<PathPoint, std::function<void()>> actions;
};

class JerryIOPathParser {
public:
    // Parses the sampled point section of a PATH.JERRYIO export.
    // Input format:
    //   #PATH-POINTS-START Path
    //   x,y,speed[,heading]
    //   ...
    //   #PATH.JERRYIO-DATA {...}
    //
    // The metadata JSON section is intentionally ignored.
    static bool parse_text(const std::string& text,
                           ParsedPath& output,
                           ParseError* error = 0,
                           const ParseOptions& options = ParseOptions());

    static bool parse_file(const std::string& filename,
                          ParsedPath& output,
                          ParseError* error = 0,
                          const ParseOptions& options = ParseOptions());

private:
    static void set_error(ParseError* error,
                          ParseErrorCode code,
                          std::size_t line,
                          const std::string& message);
};

} // namespace path
