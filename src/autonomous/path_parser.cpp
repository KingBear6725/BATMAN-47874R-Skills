#include "path_parser.hpp"
#include "mathlib/mathlib.hpp"

#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>

namespace path {

namespace {

const double kDuplicateDistanceSquared = 1e-18;

std::string trim(const std::string& value) {
    const std::string::size_type first = value.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) return std::string();
    const std::string::size_type last = value.find_last_not_of(" \t\r\n");
    return value.substr(first, last - first + 1);
}

bool parse_double(const std::string& field, double& result,
                  bool& non_finite) {
    const std::string cleaned = trim(field);
    if (cleaned.empty()) return false;

    char* end = 0;
    errno = 0;
    const double value = std::strtod(cleaned.c_str(), &end);
    if (end == cleaned.c_str() || *end != '\0' || errno == ERANGE) {
        return false;
    }

    if (!std::isfinite(value)) {
        non_finite = true;
        return false;
    }

    result = value;
    return true;
}

double normalize_heading(double heading) {
    heading = std::fmod(heading, 360.0);
    if (heading < 0.0) heading += 360.0;
    // Avoid a negative zero in logs and output.
    if (heading == 0.0) heading = 0.0;
    return heading;
}

// PATH.JERRYIO convention: 0 degrees points +Y/north, 90 points +X/east.
// Thus heading is atan2(dx, dy), not atan2(dy, dx).
math::angle<math::AngleUnits::DEGREES> heading_between(
    const PathPoint& from, const PathPoint& to) {
    const double dx = to.x.get_value() - from.x.get_value();
    const double dy = to.y.get_value() - from.y.get_value();
    return normalize_heading(std::atan2(dx, dy) * 180.0 / math::PI);
}

bool same_position(const PathPoint& a, const PathPoint& b) {
    const double dx = a.x.get_value() - b.x.get_value();
    const double dy = a.y.get_value() - b.y.get_value();
    return dx * dx + dy * dy <= kDuplicateDistanceSquared;
}

bool parse_point_line(const std::string& line,
                      PathPoint& point,
                      ParseErrorCode& code,
                      std::string& message) {
    std::vector<std::string> fields;
    std::string field;
    std::stringstream stream(line);

    while (std::getline(stream, field, ',')) fields.push_back(trim(field));

    if (!line.empty() && line[line.size() - 1] == ',') {
        code = ParseErrorCode::InvalidFieldCount;
        message = "Point has an empty trailing field.";
        return false;
    }

    if (fields.size() != 3 && fields.size() != 4) {
        code = ParseErrorCode::InvalidFieldCount;
        message = "Expected x,y,speed or x,y,speed,heading.";
        return false;
    }

    double values[4] = {0.0, 0.0, 0.0, 0.0};
    for (std::size_t i = 0; i < fields.size(); ++i) {
        bool non_finite = false;
        if (!parse_double(fields[i], values[i], non_finite)) {
            code = non_finite ? ParseErrorCode::NonFiniteNumber
                              : ParseErrorCode::InvalidNumber;
            message = non_finite
                ? "Point contains a non-finite numeric value."
                : "Point contains an invalid numeric field.";
            return false;
        }
    }

    point.x = math::fieldunit<>(values[0]);
    point.y = math::fieldunit<>(values[1]);
    point.speed =
        math::powerunit<math::PowerUnits::RAW_VOLTAGE>(values[2]);
    point.heading_was_explicit = (fields.size() == 4);
    point.heading = math::angle<math::AngleUnits::DEGREES>(
        point.heading_was_explicit ? normalize_heading(values[3]) : 0.0);

    if (point.speed.get_value() < 0.0) {
        code = ParseErrorCode::InvalidNumber;
        message = "Speed cannot be negative.";
        return false;
    }
    return true;
}

// Assign each missing heading from the nearest distinct point in the forward
// direction. At the end of a path, use the nearest distinct point behind it.
// This handles duplicate/stop points without producing atan2(0, 0).
void infer_headings(std::vector<PathPoint>& points,
                    math::angle<math::AngleUnits::DEGREES>
                        single_point_heading) {
    if (points.empty()) return;
    const double fallback_heading = single_point_heading.get_value();

    if (points.size() == 1) {
        if (!points[0].heading_was_explicit) {
            points[0].heading =
                normalize_heading(fallback_heading);
        }
        return;
    }

    for (std::size_t i = 0; i < points.size(); ++i) {
        if (points[i].heading_was_explicit) continue;

        bool found = false;
        double heading = 0.0;

        // Prefer the direction of travel toward the next distinct point.
        for (std::size_t j = i + 1; j < points.size(); ++j) {
            if (!same_position(points[i], points[j])) {
                heading = heading_between(points[i], points[j]);
                found = true;
                break;
            }
        }

        // At a terminal point or within a repeated-position run, look backward.
        if (!found) {
            for (std::size_t j = i; j > 0; --j) {
                if (!same_position(points[i], points[j - 1])) {
                    heading = heading_between(points[j - 1], points[i]);
                    found = true;
                    break;
                }
            }
        }

        // All points may occupy the same position; no geometric heading exists.
        points[i].heading = math::angle<math::AngleUnits::DEGREES>(
            found ? heading : normalize_heading(fallback_heading));
    }
}

} // namespace

void JerryIOPathParser::set_error(ParseError* error,
                                  ParseErrorCode code,
                                  std::size_t line,
                                  const std::string& message) {
    if (error) {
        error->code = code;
        error->line = line;
        error->message = message;
    }
}

bool JerryIOPathParser::parse_text(const std::string& text,
                                   ParsedPath& output,
                                   ParseError* error,
                                   const ParseOptions& options) {
    ParsedPath parsed;
    if (error) *error = ParseError();

    if (!std::isfinite(options.single_point_heading.get_value())) {
        set_error(error, ParseErrorCode::InvalidOption, 0,
                  "single_point_heading must be finite.");
        return false;
    }

    std::istringstream input(text);
    std::string line;
    std::size_t line_number = 0;
    bool found_start = false;

    while (std::getline(input, line)) {
        ++line_number;
        const std::string cleaned = trim(line);

        if (!found_start) {
            const std::string marker = "#PATH-POINTS-START";
            const std::string::size_type marker_pos = cleaned.find(marker);
            if (marker_pos != std::string::npos) {
                found_start = true;
                parsed.name = trim(cleaned.substr(marker_pos + marker.size()));
                if (!parsed.name.empty() && parsed.name[0] == '#') {
                    parsed.name.clear();
                }
            }
            continue;
        }

        if (cleaned.empty()) continue;
        if (cleaned.find("#PATH.JERRYIO-DATA") == 0) break;
        if (cleaned[0] == '#') continue;

        PathPoint point;
        ParseErrorCode code = ParseErrorCode::None;
        std::string message;
        if (!parse_point_line(cleaned, point, code, message)) {
            set_error(error, code, line_number, message);
            return false;
        }
        parsed.points.push_back(point);
    }

    if (!found_start) {
        set_error(error, ParseErrorCode::MissingPointsStart, 0,
                  "Missing #PATH-POINTS-START marker.");
        return false;
    }

    if (parsed.points.empty()) {
        set_error(error, ParseErrorCode::NoPoints, 0,
                  "The point section contains no points.");
        return false;
    }

    infer_headings(parsed.points, options.single_point_heading);

    // Postcondition: every successfully parsed point has finite position,
    // speed, and a finite heading normalized to [0, 360).
    for (std::size_t i = 0; i < parsed.points.size(); ++i) {
        const PathPoint& p = parsed.points[i];
        if (!std::isfinite(p.x.get_value()) ||
            !std::isfinite(p.y.get_value()) ||
            !std::isfinite(p.speed.get_value()) ||
            !std::isfinite(p.heading.get_value())) {
            set_error(error, ParseErrorCode::NonFiniteNumber, 0,
                      "Internal validation failed: point contains non-finite data.");
            return false;
        }
    }

    output = parsed;
    return true;
}

bool JerryIOPathParser::parse_file(const std::string& filename,
                                   ParsedPath& output,
                                   ParseError* error,
                                   const ParseOptions& options) {
    std::ifstream file(filename.c_str(), std::ios::in | std::ios::binary);
    if (!file) {
        set_error(error, ParseErrorCode::MalformedPoint, 0,
                  "Could not open file: " + filename);
        return false;
    }

    std::ostringstream contents;
    contents << file.rdbuf();

    if (file.bad()) {
        set_error(error, ParseErrorCode::MalformedPoint, 0,
                  "Failed while reading file: " + filename);
        return false;
    }

    return parse_text(contents.str(), output, error, options);
}

} // namespace path
