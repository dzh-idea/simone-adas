#include "lka/history.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace {
using namespace lka;
const std::vector<Point> path{{0, 0}, {30, 0}, {60, 0}, {100, 0}};
const Road road(path);
const double nanValue = std::numeric_limits<double>::quiet_NaN();

void check(bool b, const char* msg) {
    if (!b)
        throw std::runtime_error(msg);
}
void near(double observed, double expected) {
    if (!(std::abs(observed - expected) < 1.e-5))
        throw std::runtime_error(std::to_string(observed) + " != " + std::to_string(expected));
}
template <typename Fn> void rejects(Fn fn, const std::string& reason) {
    try {
        fn();
    } catch (const std::exception& e) {
        if (std::string(e.what()).find(reason) != std::string::npos)
            return;
        throw;
    }
    throw std::runtime_error("unexpected success: " + reason);
}
struct Output {
    Stats stats;
    std::vector<RawCommand> rows;
};
Frame moving() {
    Frame f;
    f.pos = {10, 0};
    f.speed = 10;
    f.baseSteer = 0.125;
    return f;
}
Object target(double gap, double speed = 0, double y = 0) {
    return {{10 + gap, y}, {speed, 0}, true};
}
Output run(const std::vector<Frame>& frames, const std::vector<Point>& via = path) {
    Output out;
    out.stats = replay(road, via, [&](std::size_t i) -> std::optional<Frame> {
        if (i == frames.size())
            return std::nullopt;
        return frames.at(i);
    }, [&](const Frame&, const RawCommand& row) { out.rows.push_back(row); });
    check(out.stats.completed && out.rows.size() == frames.size() && out.stats.frames == frames.size(),
          "offline frame handshake");
    return out;
}
std::vector<Frame> repeated(const Frame& frame, std::size_t n) {
    std::vector<Frame> frames(n, frame);
    for (std::size_t i = 0; i < n; ++i)
        frames[i].time = 0.05 * static_cast<double>(i);
    return frames;
}

void testMap() {
    const Road turned({{10, -20}, {10, -10}, {0, -10}});
    const auto p = turned.project({9, -18});
    near(p.s, 2);
    near(p.d, 1);
    near(p.yaw, std::acos(-1.0) / 2);
    const auto q = turned.project({4, -8});
    near(q.s, 16);
    near(q.d, -2);
    rejects([] { Road line({{0, 0}, {0, 0}}); }, "coincident");
    rejects([] { Road line({{0, 0}, {nanValue, 0}}); }, "invalid road");
    rejects([] { road.project({0, nanValue}); }, "projection");
}
void testInvalid() {
    rejects([] { run({}); }, "no complete");
    rejects([] { run({moving(), moving()}); }, "timestamp");
    for (int i = 0; i < 3; ++i) {
        Frame f = moving();
        f.mapValid = i != 0;
        f.gpsValid = i != 1;
        f.objectsValid = i != 2;
        rejects([&] { run({f}); }, "missing GPS");
    }
    Frame f = moving();
    f.speed = nanValue;
    rejects([&] { run({f}); }, "invalid pose");
    f = moving();
    f.baseSteer = 1.01;
    rejects([&] { run({f}); }, "invalid pose");
    f = moving();
    f.objects.push_back(target(nanValue));
    rejects([&] { run({f}); }, "invalid obstacle");
    f.objects.assign(256, target(30));
    rejects([&] { run({f}); }, "object count");
}
void testRoute() {
    rejects([] { run({moving()}, {}); }, "waypoints");
    rejects([] { run({moving()}, {{0, 0}, {0, 0}}); }, "route failed");
    rejects([] { run({moving()}, {{0, 3.6}}); }, "initial route failed");
    rejects([] { run({moving()}, std::vector<Point>(101, {0, 0})); }, "waypoints");
    const auto a = run({moving()}, {path.back()});
    check(a.stats.laneSamples == 1 && a.stats.routeBuilds == 0 && a.rows[0].targetPoints == 4,
          "single waypoint should load centerline");
    const auto b = run({moving()});
    check(b.stats.laneSamples == 0 && b.stats.routeBuilds == 1 && b.rows[0].targetPoints == 4,
          "multiple waypoints should preserve shape");
}
void testDrive() {
    auto f = moving();
    f.baseSteer = 0.8;
    auto a = run({f});
    const auto& c = a.rows[0];
    check(a.stats.noTarget == 1 && c.candidate == -1 && c.usedHelper && c.gear == 1,
          "no-target normal driving");
    near(c.throttle, 0.12);
    near(c.brake, 0);
    near(c.steering, 1.2); // expose original saturation defect
    f.baseSteer = -0.2;
    near(run({f}).rows[0].steering, -0.3);
}
void testSelection() {
    auto f = moving();
    f.objects = {target(4, 0, -3.6), target(30), target(-7, 10)};
    const auto c = run({f}).rows[0];
    check(c.candidate == 2 && c.brake == 0, "archived nearest same-lane rear selection changed");
    near(c.candidateGap, 7);
    f.objects = {target(4, 0, -3.6)};
    check(run({f}).stats.noTarget == 1, "adjacent-only data must not index past end");
    f.objects.assign(255, target(3, 0, 3.6));
    check(run({f}).stats.noTarget == 1, "full array without a match");
}
void testBrake() {
    auto f = moving();
    f.objects = {target(30)};
    auto series = repeated(f, 2);
    series[1].objects[0].velocity.x = 10;
    auto out = run(series);
    check(out.stats.equalSpeeds == 1, "equal speed guard not reached");
    near(out.rows[0].brake, 23.6);
    near(out.rows[0].throttle, 0.05);
    near(out.rows[1].brake, 0);
    near(out.rows[1].throttle, 0.05); // latched AEB state
    near(run({series[1]}).rows[0].throttle, 0.12); // no leakage to next run
    f.objects = {target(11.5)};
    near(run({f}).rows[0].brake, 0); // original 1-object gap at threshold
    f.objects.push_back(target(30));
    f.objects.push_back(target(40));
    near(run({f}).rows[0].brake, 1);
    f.objects[0] = target(12);
    near(run({f}).rows[0].brake, 0);
}
void testOverride() {
    auto f = moving();
    f.leftOpen = true;
    f.objects = {target(15), target(0, 30, 3.6)};
    auto a = run({f}).rows[0];
    near(a.throttle, 0.2);
    near(a.brake, 0); // left-lane logic overrode full braking
    f.objects[1].car = false;
    near(run({f}).rows[0].brake, 1);
    f.objects[1] = target(0, 4, 3.6);
    near(run({f}).rows[0].brake, 0.3);
    f.objects[1] = target(36, 4, 3.6);
    near(run({f}).rows[0].brake, 1);
}
void testReverse() {
    auto f = moving();
    f.leftOpen = true;
    f.objects = {target(20)};
    const auto rows = run(repeated(f, 401)).rows;
    check(rows[3].gear == 1 && rows[4].gear == 2 && rows[149].gear == 2 && rows[150].gear == 2 &&
              rows[399].gear == 2 && rows[400].gear == 1,
          "original frame-based gear decisions changed");
    near(rows[149].brake, 1);
    near(rows[150].brake, 0);
    check(!rows[149].usedHelper && rows[400].changing, "legacy jump and state transitions");
}
void testChange() {
    for (int side : {-1, 1}) {
        auto f = moving();
        f.leftOpen = side > 0;
        f.rightOpen = true;
        f.objects = {target(21)};
        auto frames = repeated(f, 8);
        frames[6].objects[0] = target(10);
        frames[7].pos.y = side * 3.6;
        auto a = run(frames);
        check(a.rows[4].changing && !a.rows[4].usedHelper && a.rows[5].lights == (side > 0 ? 2 : 1),
              "lane change did not engage on frame 5");
        near(a.rows[4].steering, 0);
        near(a.rows[5].steering, -side * 5. / 21);
        near(a.rows[6].steering, -side * 0.3);
        check(!a.rows[7].changing && a.rows[7].usedHelper && a.rows[7].targetPoints == 2 &&
                  a.stats.routeBuilds == 2, "archive must expose lost intermediate waypoints");
    }
}
void testConflict() {
    auto f = moving();
    f.leftOpen = true;
    f.objects = {target(21)};
    auto frames = repeated(f, 6);
    frames[5].objects[0] = target(0);
    rejects([&] { run(frames); }, "zero gap");
    frames[5].objects.clear();
    near(run(frames).rows.back().steering, 0);
    frames[5].leftOpen = false;
    check(run(frames).rows.back().lights == 0, "lane links reset each frame");
}
} // namespace

int main(int argc, char** argv) {
    try {
        const std::string name = argc > 1 ? argv[1] : "";
        if (name == "map") testMap();
        else if (name == "invalid") testInvalid();
        else if (name == "route") testRoute();
        else if (name == "drive") testDrive();
        else if (name == "selection") testSelection();
        else if (name == "brake") testBrake();
        else if (name == "override") testOverride();
        else if (name == "reverse") testReverse();
        else if (name == "change") testChange();
        else if (name == "conflict") testConflict();
        else throw std::invalid_argument("unknown test");
        std::cout << "PASS historical branch check " << name << '\n';
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
