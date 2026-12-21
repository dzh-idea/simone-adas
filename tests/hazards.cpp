#include "adas/driver.hpp"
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

void invalidConfig() {
    for (int i = 0; i < 3; ++i) {
        Config c;
        if (i == 0)
            c.steerRate = -0.1;
        else if (i == 1)
            c.maxBrake = 0;
        else
            c.kd = NAN;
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
        intercept(side, 6, -3.6, true);
        intercept(side, 24, -3.6, false);
        intercept(side, 6, 3.6, false);
    }
    rejectedMeasurement(true);
    rejectedMeasurement(false);
    impossibleParking();
    invalidConfig();
    return failures ? 1 : 0;
}
