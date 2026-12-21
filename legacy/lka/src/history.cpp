// Diagnostic model of the historical competition controller's observable behavior.
// The output contains deliberately unsafe values. This library has no transport.
#include "lka/history.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace lka {
namespace {
constexpr double infinity = std::numeric_limits<double>::infinity();

void expect(bool ok, const char* error) {
    if (!ok)
        throw std::runtime_error(error);
}
double distance(Point a, Point b) { return std::hypot(a.x - b.x, a.y - b.y); }
bool valid(Point p) { return std::abs(p.x) <= 1e7 && std::abs(p.y) <= 1e7; }
long lane(const Projection& p) { return std::lround(p.d / laneWidth); }

void validate(const Frame& f, double previous, std::size_t count) {
    expect(count < 200000 && f.time >= 0 && std::isfinite(f.time) && f.time > previous,
           "frame limit exceeded or timestamp not strictly increasing");
    expect(f.gpsValid && f.objectsValid && f.mapValid, "missing GPS, object list or map");
    expect(valid(f.pos) && std::isfinite(f.yaw) && f.speed >= 0 && f.speed <= 100 &&
           std::abs(f.baseSteer) <= 1 && f.objects.size() <= 255,
           "invalid pose, speed, steering or object count");
    for (const auto& o : f.objects)
        expect(valid(o.pos) && std::hypot(o.velocity.x, o.velocity.y) <= 200, "invalid obstacle");
}

// The nearest object is selected *before* checking its station. A rear object
// can therefore hide a lead vehicle. Preserve this for the comparison tests.
struct Neighbors {
    int same = -1;
    bool ahead = false, car = false;
    double gap = infinity, speed = 0, leftGap = infinity, leftSpeed = 0;
};
Neighbors observe(const Road& road, const Frame& f, Projection pose) {
    Neighbors n;
    for (std::size_t i = 0; i < f.objects.size(); ++i) {
        const Object& o = f.objects[i];
        const auto p = road.project(o.pos);
        const auto delta = lane(p) - lane(pose);
        const double d = distance(f.pos, o.pos);
        const double v = std::hypot(o.velocity.x, o.velocity.y, 0.);
        if (delta == 0 && d < n.gap) {
            n.same = static_cast<int>(i);
            n.ahead = p.s > pose.s;
            n.car = o.car;
            n.gap = d;
            n.speed = v;
        }
        if (f.leftOpen && delta == 1 && o.car && d <= 35 && d < n.leftGap) {
            n.leftSpeed = v;
            n.leftGap = d;
        }
    }
    return n;
}

struct Session {
    Stats stats;
    long previousLane = 0;
    bool changing = false, latched = false;
    std::size_t points = 0;

    void follow(RawCommand& c, const Neighbors& n, double speed, std::size_t count) {
        if (count == 3) {
            if (n.gap <= 11.5) {
                c.brake = 1;
                c.throttle = 0;
            }
            return;
        }
        if (n.gap > 40) {
            if (n.car)
                c.throttle = 0.2f;
            return;
        }
        if (n.gap <= 11.5)
            return;
        const double closing = speed - n.speed;
        if (closing == 0)
            ++stats.equalSpeeds;
        if (closing > 0 && (n.gap - 10) / closing < 3.4) {
            latched = true;
            c.brake = static_cast<float>(speed * 3.6 * 0.65 + 0.2);
        }
        if (latched)
            c.throttle = 0.05f;
        if (n.car && n.speed <= 1 && n.gap <= 25) {
            c.brake = 1;
            c.throttle = 0;
        }
    }

    RawCommand step(const Road& road, const Frame& f, Point end) {
        const auto pose = road.project(f.pos);
        const bool crossed = stats.frames && previousLane != lane(pose);
        previousLane = lane(pose);
        const auto index = stats.frames + 1;
        const auto n = observe(road, f, pose);
        if (n.same < 0)
            ++stats.noTarget;
        RawCommand c{0.12f, 0, 0, 1, 0, false, false, n.same, n.same < 0 ? 0 : n.gap, points};
        // Reconstruct speed with the same precision as the two planar components.
        const double vx = f.speed * std::cos(f.yaw), vy = f.speed * std::sin(f.yaw);
        const double speed = std::hypot(vx, vy, 0.);
        const int direction = f.leftOpen ? -1 : (f.rightOpen ? 1 : 0);
        if (changing) {
            c.throttle = 0;
            if (direction) {
                expect(n.gap >= 1e-5, "zero gap during fixed steering");
                c.lights = direction < 0 ? 2 : 1;
                c.steering = std::clamp((direction * 5.f) / static_cast<float>(n.gap), -0.3f, 0.3f);
            }
            if (crossed) {
                expect(distance(f.pos, end) >= 1e-5, "route failed after lane change");
                ++stats.routeBuilds;
                c.targetPoints = points = 2;
                changing = false;
            }
        } else if (n.ahead) {
            if (direction && index >= 5 && n.speed <= 2 && n.gap <= 40) {
                // The archived reverse branch bypassed steering and left-lane overrides.
                if (n.gap <= 20 && index <= 400) {
                    c.gear = 2;
                    c.brake = index <= 150 ? 1 : 0;
                    return c;
                }
                if (n.gap <= 22) {
                    changing = true;
                } else {
                    const int truncated = static_cast<int>(std::sqrt(static_cast<float>(vx * vx + vy * vy)));
                    c.throttle = truncated >= 3 ? 0 : 0.2f;
                    c.brake = truncated >= 3 ? 0.3f : 0;
                }
            } else {
                follow(c, n, speed, f.objects.size());
            }
        }
        if (std::isfinite(n.leftGap)) {
            const bool yield = speed > n.leftSpeed * 0.5;
            c.throttle = yield ? 0 : 0.2f;
            c.brake = yield ? 0.3f : 0;
        }
        c.changing = changing;
        c.usedHelper = !changing;
        if (c.usedHelper)
            c.steering = static_cast<float>(f.baseSteer) * 1.5f;
        return c;
    }
};
} // namespace

Stats replay(const Road& road, const std::vector<Point>& via, const Reader& read, const Writer& write) {
    if (!read || !write)
        throw std::invalid_argument("reader and observer are required");
    expect(!via.empty() && via.size() <= 100, "expected 1..100 waypoints");
    for (Point p : via)
        expect(valid(p), "invalid waypoint");
    Session state;
    if (via.size() == 1) {
        expect(lane(road.project(via.front())) == 0, "initial route failed");
        state.points = road.points().size();
        ++state.stats.laneSamples;
    } else {
        for (std::size_t i = 1; i < via.size(); ++i)
            expect(distance(via[i - 1], via[i]) >= 1e-5, "route failed");
        state.points = via.size();
        ++state.stats.routeBuilds;
    }
    double previous = -1;
    while (auto f = read(state.stats.frames)) {
        validate(*f, previous, state.stats.frames);
        previous = f->time;
        const auto command = state.step(road, *f, via.back());
        write(*f, command);
        ++state.stats.frames;
    }
    expect(state.stats.frames > 0, "no complete playback frames");
    state.stats.completed = true;
    return state.stats;
}
} // namespace lka
