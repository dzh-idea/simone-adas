#pragma once
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

namespace adas {
constexpr double inf = std::numeric_limits<double>::infinity();
constexpr double pi = 3.141592653589793;
struct Vec {
    double x = 0, y = 0;
    Vec operator+(Vec b) const { return {x + b.x, y + b.y}; }
    Vec operator-(Vec b) const { return {x - b.x, y - b.y}; }
    Vec operator*(double k) const { return {x * k, y * k}; }
};
inline double dot(Vec a, Vec b) {
    return a.x * b.x + a.y * b.y;
}
inline double norm(Vec a) {
    return std::hypot(a.x, a.y);
}
inline Vec unit(double yaw) {
    return {std::cos(yaw), std::sin(yaw)};
}
inline Vec left(Vec u) {
    return {-u.y, u.x};
}
inline double wrap(double angle) {
    return std::remainder(angle, 2 * pi);
}

// SI units, positive left, rear axle, signed speed. Object and bay poses are centres.
struct Ego {
    Vec pos;
    double yaw = 0, speed = 0;
};
enum class Kind { Car, Pedestrian, Bicycle, Static };
struct Object {
    Vec pos, vel;
    double yaw = 0, length = 4.5, width = 1.8;
    Kind kind = Kind::Car;
    Vec acc{};
};
struct Bay {
    Vec center;
    double yaw = 0, length = 0, width = 0;
}; // yaw points out / along aisle
struct Config {
    double wheelbase = 2.7, front = 3.6, rear = 0.9, width = 1.8;
    double maxSteer = 0.55, steerRate = 0.75, maxAccel = 2.5, maxBrake = 8.0;
    double cruise = 16.67, headway = 1.9, gap = 0.8, comfort = 2.5, lateral = 2.6;
    double queueGap = 11.3, horizon = 6.0, panicTime = 1.15, mergeTime = 3.5;
    double signalTime = 1.0, lineMargin = 0.24, clearTime = 0.45, lookTime = 0.65;
    double kp = 0.17, ki = 0.012, kd = 0.065, headingGain = 1.25;
    int parkShiftBudget = 2;    // 2 for direct entry/exit, 4 to permit stationary alignment moves
    double parkSearchWindow = 8; // seconds of continuous, valid but infeasible observations
    void validate() const;
    static Config load(const char* path);
};
enum class Gear { Drive, Reverse };
struct Command {
    double throttle = 0, brake = 0, steer = 0; // normalized pedals, front wheel angle (rad)
    Gear gear = Gear::Drive;
    bool left = false, right = false, hazards = false;
};
enum class Light { None, Red, Yellow, Green, Unknown };
struct Road {
    double limit = inf;                            // current m/s
    double signDistance = inf, nextLimit = inf;    // longitudinal from rear axle
    double lineDistance = inf, exitDistance = inf; // from rear axle
    Light light = Light::None;                     // only a signal governing the planned movement
    bool blockedExit = false;
    bool canLeft = false, canRight = false; // legal, same direction, relative to current lane
    double laneWidth = 3.6, laneEnd = inf;
    int merge = 0;    // +1 left, -1 right, 0 none
    double grade = 0; // radians uphill
};
// Coordinates in the rear-axle frame, x forward, y left. Velocity is object
// velocity minus ego translational velocity, expressed in the same axes.
struct Sensors {
    std::vector<Vec> leftLine, rightLine;
    std::vector<Object> camera, radar;
    double yawRate = 0, speed = 0;
    bool cameraOK = true, radarOK = true, imuOK = true;
    double cameraAge = 0, radarAge = 0, imuAge = 0; // s with respect to Frame::time
    // Lines and object detections may be produced by different camera ticks.
    std::optional<double> lineAge; // omitted when sampled with camera objects
};
struct LaneEstimate {
    double lateral = 0, heading = 0, curvature = 0;
    bool valid = false;
};
struct Frame {
    double time = 0; // simulation seconds
    Ego ego;
    std::vector<Object> objects;
    Road road;
    bool gpsOK = true, objectsOK = true, mapOK = true;
    std::vector<Bay> bays;
    std::optional<Ego> parkingExit; // set only on explicit parking mission
    std::optional<Sensors> sensors;
};
} // namespace adas
