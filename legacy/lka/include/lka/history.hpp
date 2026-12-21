#pragma once
#include <cstddef>
#include <functional>
#include <optional>
#include <vector>

namespace lka {
// SI units. Planar world coordinates, counterclockwise yaw and positive left
// lane offset. Recorded steering follows the SDK convention (positive right).
struct Point {
    double x = 0, y = 0;
};
struct Projection {
    double s, d, yaw;
};
class Road {
    std::vector<Point> path_;
    std::vector<double> stations_;

  public:
    explicit Road(std::vector<Point> path);
    Projection project(Point p) const;
    const std::vector<Point>& points() const { return path_; }
    double length() const { return stations_.back(); }
};
constexpr double laneWidth = 3.6;
struct Object {
    Point pos, velocity;
    bool car = true;
};
struct Frame {
    double time = 0;
    Point pos;
    double yaw = 0, speed = 0;
    // Output of the unavailable two-argument helper BEFORE the historical gain.
    double baseSteer = 0;
    bool leftOpen = false, rightOpen = false;
    std::vector<Object> objects;
    bool gpsValid = true, objectsValid = true, mapValid = true;
};
struct RawCommand {
    double throttle, brake, steering;
    int gear, lights;
    bool usedHelper, changing;
    int candidate;
    double candidateGap;
    std::size_t targetPoints;
};
struct Stats {
    std::size_t frames = 0, routeBuilds = 0, laneSamples = 0, noTarget = 0, equalSpeeds = 0;
    bool completed = false;
};
using Reader = std::function<std::optional<Frame>(std::size_t index)>;
using Writer = std::function<void(const Frame&, const RawCommand&)>;
Stats replay(const Road&, const std::vector<Point>& waypoints, const Reader&, const Writer&);
} // namespace lka
