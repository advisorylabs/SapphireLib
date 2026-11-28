#include <algorithm>
#include <cmath>
#include <cstdio>
#include <utility>

#include "sapphirelib/motion/trajectory_path.hpp"
#include "sapphirelib/util/angle.hpp"

namespace sapphirelib::motion {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;

// waypoints closer than this are the same spot
constexpr double kMinChordIn = 1e-6;

// step of the polyline that measures arc length, in inches of chord (as trajectory_path.cpp's)
constexpr double kArcStepIn = 0.05;

struct Vec {
    double x = 0.0;
    double y = 0.0;
};

Vec operator+(Vec a, Vec b) { return {a.x + b.x, a.y + b.y}; }
Vec operator-(Vec a, Vec b) { return {a.x - b.x, a.y - b.y}; }
Vec operator*(double k, Vec a) { return {k * a.x, k * a.y}; }
double dot(Vec a, Vec b) { return a.x * b.x + a.y * b.y; }
double length(Vec a) { return std::hypot(a.x, a.y); }

// a direction in degrees clockwise from +y, as a unit vector
Vec unitAt(double deg) { return {std::sin(deg / kRadToDeg), std::cos(deg / kRadToDeg)}; }

// one segment: c[0] + c[1] u + ... + c[5] u^5 per axis, u from 0 to 1
struct Quintic {
    double x[6];
    double y[6];
};

// the quintic Hermite through p0 and p1 with first derivatives v and second derivatives a (by u)
void fitAxis(double p0, double v0, double a0, double p1, double v1, double a1, double c[6]) {
    c[0] = p0;
    c[1] = v0;
    c[2] = 0.5 * a0;
    c[3] = 0.5 * (20.0 * (p1 - p0) - (8.0 * v1 + 12.0 * v0) - (3.0 * a0 - a1));
    c[4] = 0.5 * (30.0 * (p0 - p1) + (14.0 * v1 + 16.0 * v0) + (3.0 * a0 - 2.0 * a1));
    c[5] = 0.5 * (12.0 * (p1 - p0) - 6.0 * (v1 + v0) - (a0 - a1));
}

struct CurvePoint {
    double x, y, dx, dy, ddx, ddy, dddx, dddy;
};

CurvePoint evaluate(const Quintic& q, double u) {
    const auto axis = [u](const double c[6], double& f, double& df, double& ddf, double& dddf) {
        f = c[0] + u * (c[1] + u * (c[2] + u * (c[3] + u * (c[4] + u * c[5]))));
        df = c[1] + u * (2.0 * c[2] + u * (3.0 * c[3] + u * (4.0 * c[4] + u * 5.0 * c[5])));
        ddf = 2.0 * c[2] + u * (6.0 * c[3] + u * (12.0 * c[4] + u * 20.0 * c[5]));
        dddf = 6.0 * c[3] + u * (24.0 * c[4] + u * 60.0 * c[5]);
    };
    CurvePoint p{};
    axis(q.x, p.x, p.dx, p.ddx, p.dddx);
    axis(q.y, p.y, p.dy, p.ddy, p.dddy);
    return p;
}

// a run of segments between two stops, all driven with one end leading
struct Piece {
    std::vector<Quintic> segments;
    std::size_t firstWaypoint = 0;
    bool reversed = false;
};

SampledPath failure(const char* format, std::size_t a = 0, std::size_t b = 0) {
    char text[160];
    std::snprintf(text, sizeof(text), format, static_cast<unsigned>(a), static_cast<unsigned>(b));
    SampledPath result;
    result.error = text;
    return result;
}

} // namespace

SampledPath sampleTankPath(const std::vector<TrajectorySection>& sections, const PathEnds& ends) {
    // flatten the chain, as samplePath() does
    std::vector<TrajectoryWaypoint> waypoints;
    std::vector<std::size_t> segmentSection;
    std::vector<bool> stopAt;
    std::vector<std::size_t> sectionStartWaypoint;
    for (std::size_t k = 0; k < sections.size(); ++k) {
        if (sections[k].waypoints.empty()) return failure("section %u has no waypoints", k);
        sectionStartWaypoint.push_back(waypoints.empty() ? 0 : waypoints.size() - 1);
        for (const TrajectoryWaypoint& waypoint : sections[k].waypoints) {
            if (!waypoints.empty()) segmentSection.push_back(k);
            waypoints.push_back(waypoint);
            stopAt.push_back(false);
        }
        if (sections[k].stopAtEnd) stopAt.back() = true;
    }
    if (waypoints.size() < 2) return failure("a path needs at least 2 waypoints");
    if (!waypoints.front().headingDeg) {
        return failure("the first waypoint needs a heading (where the robot starts)");
    }
    std::vector<Vec> points;
    for (const TrajectoryWaypoint& waypoint : waypoints)
        points.push_back({waypoint.xIn, waypoint.yIn});
    std::vector<double> chord;
    for (std::size_t j = 0; j + 1 < points.size(); ++j) {
        chord.push_back(length(points[j + 1] - points[j]));
        if (chord.back() < kMinChordIn) {
            return failure("waypoints %u and %u are at the same spot", j, j + 1);
        }
    }
    stopAt.front() = true;
    stopAt.back() = true;

    // one run of quintics per stretch between stops, each driven one way
    std::vector<Piece> pieces;
    // the robot's heading where the next piece starts, unwrapped
    double headingDeg = *waypoints.front().headingDeg;
    std::size_t start = 0;
    for (std::size_t end = 1; end < waypoints.size(); ++end) {
        if (!stopAt[end]) continue;
        Piece piece;
        piece.firstWaypoint = start;

        // which end leads: the sections' own say, or else the one facing the first point
        const TrajectorySection* chosen = nullptr;
        std::size_t chosenIndex = 0;
        for (std::size_t j = start; j < end; ++j) {
            const TrajectorySection& section = sections[segmentSection[j]];
            if (section.direction == DriveDirection::automatic) continue;
            if (chosen != nullptr && section.direction != chosen->direction) {
                return failure("sections %u and %u lead with different ends without a stop "
                               "between them: give the first stopAtEnd",
                               chosenIndex, segmentSection[j]);
            }
            chosen = &section;
            chosenIndex = segmentSection[j];
        }
        const bool movingStart = start == 0 && ends.startTangentDeg.has_value();
        bool reversed = false;
        if (movingStart) {
            reversed = std::cos((*ends.startTangentDeg - headingDeg) / kRadToDeg) < 0.0;
            if (chosen != nullptr && (chosen->direction == DriveDirection::reverse) != reversed) {
                return failure("section %u can't change ends while the robot is still moving: "
                               "end the trajectory it carries on from at rest",
                               chosenIndex);
            }
        } else if (chosen != nullptr) {
            reversed = chosen->direction == DriveDirection::reverse;
        } else {
            const Vec first = points[start + 1] - points[start];
            reversed = dot(first, unitAt(headingDeg)) < 0.0;
        }
        piece.reversed = reversed;
        const double backDeg = reversed ? 180.0 : 0.0;

        // a unit direction of travel at every waypoint: its heading's, or the parabola's through
        // it and its neighbours, or at the end of the run the last one's mirrored about the chord
        std::vector<Vec> tangent(end - start + 1);
        tangent[0] = unitAt(headingDeg + backDeg);
        for (std::size_t i = start + 1; i <= end; ++i) {
            Vec& t = tangent[i - start];
            if (waypoints[i].headingDeg) {
                t = unitAt(*waypoints[i].headingDeg + backDeg);
            } else if (i < end) {
                const double before = chord[i - 1];
                const double after = chord[i];
                const Vec slope =
                    (after / (before + after)) * ((1.0 / before) * (points[i] - points[i - 1])) +
                    (before / (before + after)) * ((1.0 / after) * (points[i + 1] - points[i]));
                const double size = length(slope);
                t = size > 1e-12 ? (1.0 / size) * slope
                                 : (1.0 / chord[i]) * (points[i + 1] - points[i]);
            } else {
                const Vec c = (1.0 / chord[i - 1]) * (points[i] - points[i - 1]);
                const Vec& previous = tangent[i - 1 - start];
                t = (2.0 * dot(c, previous)) * c - previous;
            }
        }

        // second derivatives by chord length: 0 at the ends, and between, each side's cubic
        // Hermite's, weighted to the shorter side
        std::vector<Vec> second(end - start + 1);
        for (std::size_t i = start + 1; i < end; ++i) {
            const double before = chord[i - 1];
            const double after = chord[i];
            const Vec& t0 = tangent[i - 1 - start];
            const Vec& t1 = tangent[i - start];
            const Vec& t2 = tangent[i + 1 - start];
            const Vec left =
                (1.0 / (before * before)) *
                ((-6.0) * (points[i] - points[i - 1]) + (2.0 * before) * t0 + (4.0 * before) * t1);
            const Vec right = (1.0 / (after * after)) * (6.0 * (points[i + 1] - points[i]) -
                                                         (4.0 * after) * t1 - (2.0 * after) * t2);
            second[i - start] =
                (after / (before + after)) * left + (before / (before + after)) * right;
        }

        for (std::size_t i = start; i < end; ++i) {
            const double h = chord[i];
            const Vec& p0 = points[i];
            const Vec& p1 = points[i + 1];
            const Vec v0 = h * tangent[i - start];
            const Vec v1 = h * tangent[i + 1 - start];
            const Vec a0 = (h * h) * second[i - start];
            const Vec a1 = (h * h) * second[i + 1 - start];
            Quintic q{};
            fitAxis(p0.x, v0.x, a0.x, p1.x, v1.x, a1.x, q.x);
            fitAxis(p0.y, v0.y, a0.y, p1.y, v1.y, a1.y, q.y);
            piece.segments.push_back(q);
        }
        const Vec& last = tangent.back();
        const double endDeg = std::atan2(last.x, last.y) * kRadToDeg - backDeg;
        headingDeg += wrapDegrees180(endDeg - headingDeg);
        pieces.push_back(std::move(piece));
        start = end;
    }

    // arc length: a fine polyline over each segment, as samplePath() measures it
    struct ArcTable {
        std::vector<double> u;
        std::vector<double> s;
        std::vector<std::size_t> segment;
    };
    std::vector<ArcTable> tables(pieces.size());
    std::vector<double> waypointS(waypoints.size(), 0.0);
    double pathS = 0.0;
    for (std::size_t p = 0; p < pieces.size(); ++p) {
        const Piece& piece = pieces[p];
        ArcTable& table = tables[p];
        table.u.push_back(0.0);
        table.s.push_back(pathS);
        table.segment.push_back(0);
        for (std::size_t i = 0; i < piece.segments.size(); ++i) {
            const double h = chord[piece.firstWaypoint + i];
            const std::size_t steps =
                std::max<std::size_t>(8, static_cast<std::size_t>(std::ceil(h / kArcStepIn)));
            CurvePoint last = evaluate(piece.segments[i], 0.0);
            for (std::size_t k = 1; k <= steps; ++k) {
                const double u = k == steps ? 1.0 : static_cast<double>(k) / steps;
                const CurvePoint point = evaluate(piece.segments[i], u);
                pathS += std::hypot(point.x - last.x, point.y - last.y);
                last = point;
                table.u.push_back(u);
                table.s.push_back(pathS);
                table.segment.push_back(i);
            }
            waypointS[piece.firstWaypoint + i + 1] = pathS;
        }
    }

    SampledPath result;
    result.lengthIn = pathS;
    for (std::size_t waypoint : sectionStartWaypoint) {
        result.sectionStartIn.push_back(waypointS[waypoint]);
    }
    result.waypointIn = std::move(waypointS);
    double previousHeading = *waypoints.front().headingDeg;
    for (std::size_t p = 0; p < pieces.size(); ++p) {
        const Piece& piece = pieces[p];
        const ArcTable& table = tables[p];
        const double s0 = table.s.front();
        const double span = table.s.back() - s0;
        const std::size_t count = std::max<std::size_t>(
            1, static_cast<std::size_t>(std::ceil(span / kTrajectorySampleSpacingIn - 1e-9)));
        std::size_t fine = 1;
        for (std::size_t k = 0; k <= count; ++k) {
            const double sIn = k == count ? table.s.back() : s0 + span * k / count;
            while (fine + 1 < table.s.size() && table.s[fine] < sIn) ++fine;
            const double ds = table.s[fine] - table.s[fine - 1];
            const double f = ds > 0.0 ? std::clamp((sIn - table.s[fine - 1]) / ds, 0.0, 1.0) : 0.0;
            // a fine step that starts a segment starts at u = 0, not the last segment's 1
            const std::size_t segment = table.segment[fine];
            const double u0 = table.segment[fine - 1] == segment ? table.u[fine - 1] : 0.0;
            const double u = u0 + f * (table.u[fine] - u0);
            const CurvePoint point = evaluate(piece.segments[segment], u);
            const double speed = std::hypot(point.dx, point.dy);

            PathSample sample;
            sample.sIn = sIn;
            sample.xIn = point.x;
            sample.yIn = point.y;
            sample.tangentDeg = std::atan2(point.dx, point.dy) * kRadToDeg;
            if (speed > 1e-9) {
                const double turning = point.dy * point.ddx - point.dx * point.ddy;
                const double along = point.dx * point.ddx + point.dy * point.ddy;
                const double speed3 = speed * speed * speed;
                const double dTurning = point.dy * point.dddx - point.dx * point.dddy;
                sample.curvatureRadPerIn = turning / speed3;
                // d(curvature)/du, then per inch of path
                const double dCurvature =
                    dTurning / speed3 - 3.0 * turning * along / (speed3 * speed * speed);
                sample.headingAccelDegPerIn2 = dCurvature / speed * kRadToDeg;
            }
            sample.headingRateDegPerIn = sample.curvatureRadPerIn * kRadToDeg;
            const double raw = sample.tangentDeg + (piece.reversed ? 180.0 : 0.0);
            sample.headingDeg = previousHeading + wrapDegrees180(raw - previousHeading);
            previousHeading = sample.headingDeg;
            sample.section = segmentSection[piece.firstWaypoint + segment];
            sample.reversed = piece.reversed;
            const bool movingStart = p == 0 && ends.startTangentDeg.has_value();
            const bool movingEnd = p + 1 == pieces.size() && ends.movingAtEnd;
            sample.stop = (k == 0 && !movingStart) || (k == count && !movingEnd);
            result.samples.push_back(sample);
        }
    }
    result.ok = true;
    return result;
}

} // namespace sapphirelib::motion
