#include "adas/driver.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

using namespace adas;

namespace {
int failures = 0;

void check(bool ok, const char* label) {
    std::cout << (ok ? "PASS " : "FAIL ") << label << '\n';
    failures += !ok;
}

Driver straight() {
    Driver d;
    if (!d.setRoute({{0, 0}, {200, 0}}))
        throw std::runtime_error("missing test route");
    return d;
}

// The target is in the next lane both now and at t=1.6, but may intercept
// our front bumper in between. Mirror the scene around the lane centre.
void intercept(double side, double gap, double lateral, bool conflict) {
    auto d = straight();
    Frame f;
    f.ego.speed = 17;
    f.objects.push_back({{gap + Config{}.front + 2.25, side * 3.0}, {8., side * lateral}});
    const auto cmd = d.step(f);
    const auto& t = d.telemetry();
    if (conflict) {
        check(t.emergency && cmd.throttle == 0 && cmd.brake == 1 &&
                  std::abs(t.collisionTime - gap / 9) < 1e-9,
              side < 0 ? "right cut-through" : "left cut-through");
    } else {
        check(!t.emergency && cmd.brake < 1, "separated trajectories");
    }
}

void rejectedMeasurement(bool badMap) {
    auto d = straight();
    Frame f;
    f.mapOK = !badMap;
    auto& s = f.sensors.emplace();
    s.speed = 8;
    if (!badMap)
        s.radarOK = s.cameraOK = false;
    for (int x = 0; x < 12; ++x) {
        s.leftLine.push_back({double(x), 2.3});
        s.rightLine.push_back({double(x), -1.3});
    }
    const auto first = d.step(f);
    check(first.brake == 1 && first.hazards, "reject unavailable map or sensors");
    f.mapOK = true;
    f.time += 0.05;
    s.cameraOK = false;
    s.radarOK = true;
    s.leftLine.clear();
    s.rightLine.clear();
    const auto second = d.step(f);
    check(!d.telemetry().cameraLane && std::abs(second.steer) < 1e-10,
          "rejected frame cannot seed the lane predictor");
}

void impossibleParking() {
    Driver d;
    Frame f;
    f.parkingExit = Ego{{25, 0}};
    f.bays.push_back({{10, -4}, pi / 2, 3.9, 1.5});
    Command cmd;
    bool safe = true;
    for (int i = 0; i < 230; ++i) {
        f.time = i * 0.05;
        cmd = d.step(f);
        safe &= cmd.brake == 1 && cmd.throttle == 0 && cmd.hazards && !d.telemetry().done;
    }
    check(safe && std::string(d.telemetry().state) == "park-infeasible",
          "infeasible search reaches a terminal brake state");
    f.bays.front() = {{10, -4}, pi / 2, 6, 3};
    f.time += 0.05;
    cmd = d.step(f);
    check(cmd.brake == 1 && cmd.hazards && std::string(d.telemetry().state) == "park-infeasible",
          "late bay does not rearm a failed mission");
    d.reset();
    f.parkingExit.reset();
    f.time = 0;
    check(d.setRoute({{0, 0}, {100, 0}}) && d.step(f).throttle > 0, "explicit new mission");
}

// A distant incursion should build pressure on the first sample. A second,
// urgent target must still take the full brake immediately, in either order.
void pressureOverride(double side, bool reverseOrder) {
    auto driver = straight();
    Frame f;
    f.ego.speed = 10;
    f.objects.push_back({{50, side * 3.4}, {-10, -side * 1.9}});
    auto u = driver.step(f);
    check(driver.telemetry().emergency && u.brake > 0 && u.brake < 1 && u.throttle == 0,
          "measured build-up for distant opposing traffic");
    f.time = 0.05;
    f.objects.push_back({{8, 0}, {0, 0}});
    if (reverseOrder)
        std::swap(f.objects.front(), f.objects.back());
    u = driver.step(f);
    check(driver.telemetry().emergency && u.brake == 1 && u.throttle == 0,
          "urgent obstacle overrides pressure build-up");
    f.objects.clear();
    f.time += 0.05;
    check(driver.step(f).brake == 1, "do not ramp down after losing a critical target");
}

void leadRelease(double dt) {
    auto driver = straight();
    Frame f;
    f.ego.speed = 6;
    f.road.limit = 12;
    f.objects.push_back({{20, 0}, {6, 0}});
    driver.step(f);
    f.objects.clear();
    bool held = true, smooth = true, resumed = false;
    double last = 0;
    const Config c;
    for (int i = 1; i * dt <= 1.2; ++i) {
        f.time = i * dt;
        const Command u = driver.step(f);
        const double a = c.maxAccel * u.throttle - c.maxBrake * u.brake;
        if (f.time < 0.35)
            held &= u.throttle == 0;
        smooth &= a - last <= 4 * dt + 1e-6;
        resumed |= a > 1;
        f.ego.pos.x += f.ego.speed * dt + 0.5 * a * dt * dt;
        f.ego.speed += a * dt;
        last = a;
    }
    check(held && smooth && resumed, "lost ACC lead transitions to cruise with bounded throttle");
}

void anticipation(double side) {
    Frame f;
    f.ego.speed = 10;
    f.objects.push_back({{60, side * 3.5}, {-9, 0}});
    auto command = [&](const Frame& frame) { return straight().step(frame); };
    check(command(f).brake == 0, "ordinary oncoming traffic");
    f.objects.push_back({{67, side * 6.5}, {-12, 0}});
    check(command(f).brake == 0, "laterally separated pass");
    f.objects.back().pos.y = 6.2 * side; // inner edge overlaps the other lane by 0.10 m
    check(command(f).brake > 0, "lane occupancy accounts for the passing car width");
    f.objects.back().pos.y = 5.4 * side;
    auto u = command(f);
    check(u.brake > 0 && u.throttle == 0, "close opposing pass with no escape");
    auto guarded = straight();
    guarded.step(f);
    check(guarded.telemetry().offset * side < 0, "pre-position inside clear lane");
    for (double velocity : {0., 0.8}) {
        auto blocked = straight();
        const double lateral = velocity ? 3.6 : 2.2;
        f.objects.push_back({{2, -lateral * side}, {6, velocity * side}});
        auto hold = blocked.step(f);
        check(blocked.telemetry().offset == 0 && hold.brake > 0 && hold.throttle == 0,
              "do not pre-position toward a blocked corridor");
        f.objects.pop_back();
    }
    f.objects.back().pos.x = 73.8;
    check(command(f).brake > 0, "same exposure while the two rear corners are passing");
    f.objects.back().pos.x = 74.7;
    check(command(f).brake == 0, "no overlap after the rear corners clear");
    f.objects.back().pos.x = 67;
    std::reverse(f.objects.begin(), f.objects.end());
    check(std::abs(command(f).brake - u.brake) < 1e-6, "opposing vehicles in reversed order");
    f.objects.front().vel.x = -8;
    check(command(f).brake == 0, "outside car is falling behind");
    f.ego.yaw = 0.08;
    check(std::abs(command(f).steer) <= 0.005 * Config{}.steerRate, "initial steering travel");
}

void invalidConfig() {
    for (int i = 0; i < 4; ++i) {
        Config c;
        if (i == 0)
            c.steerRate = -0.1;
        else if (i == 1)
            c.maxBrake = 0;
        else if (i == 2)
            c.kd = NAN;
        else
            c.parkShiftBudget = 3;
        try {
            Driver d(c);
            check(false, "invalid programmatic calibration accepted");
        } catch (const std::invalid_argument&) {
            check(true, "invalid programmatic calibration rejected");
        }
    }
}
} // namespace

int main() {
    for (double side : {-1., 1.}) {
        anticipation(side);
        pressureOverride(side, false);
        pressureOverride(side, true);
        intercept(side, 6, -3.6, true);
        intercept(side, 24, -3.6, false);
        intercept(side, 6, 3.6, false);
    }
    rejectedMeasurement(true);
    rejectedMeasurement(false);
    impossibleParking();
    leadRelease(0.05);
    leadRelease(0.08);
    invalidConfig();
    return failures ? 1 : 0;
}
