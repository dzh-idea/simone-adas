#include "world.hpp"

namespace test {
void lateAcceleration(bool occluded) {
    World w(420, 10, 0, nullptr);
    double detected = inf, station = 0;
    bool aborted = false;
    while (w.t() < 20) {
        w.resetFrame();
        auto& r = w.f.road;
        r.canLeft = w.d < 1.8;
        r.canRight = !r.canLeft;
        r.merge = 1;
        if (w.d > 1.9 && !std::isfinite(detected)) {
            detected = w.t();
            station = w.s;
        }
        if (occluded) {
            if (std::isfinite(detected))
                w.add(station - 14 + 21 * (w.t() - detected), 3.6, 21);
        } else {
            double a = std::max(0., w.t() - 2.85);
            w.add(-30 + 10 * w.t() + 2 * a * a, 3.6, 10 + 4 * a, 0, Kind::Car, a > 0 ? 4 : 0);
        }
        w.advance(-1.8, 5.4);
        if (w.t() >= detected && std::string(w.info().state) == "abort")
            aborted = true;
    }
    check(aborted && w.d > 3.4 && w.minGap > 0.25 && w.minEdge > 0, "late gap reassessment");
}
void repeatedMerge(bool obstruction) {
    World w(420, 10, 0, nullptr);
    bool merged = false;
    while (w.t() < 32 && w.s < 275) {
        w.resetFrame();
        auto& r = w.f.road;
        r.canLeft = w.d < 1.8;
        r.canRight = !r.canLeft;
        if (w.s < 55)
            r.laneEnd = 68 - w.s;
        if (obstruction)
            w.add(120, 3.6);
        else if (w.s >= 100)
            r.laneEnd = 165 - w.s;
        if (w.s > 60 && w.s < 70 && w.d > 3.4)
            merged = true;
        w.advance(-1.8, 5.4);
    }
    check(merged && w.s > 260 && std::abs(w.d) < 0.12, "latched lane request");
}
void longBlock() {
    World w(600, 9, 1, nullptr);
    bool warned = false;
    while (w.t() < 96) {
        w.resetFrame();
        if (w.t() < 80)
            w.add(42, 0, 0, 0, Kind::Static);
        auto cmd = w.advance();
        if (w.t() > 10 && w.t() < 80) {
            check(w.f.ego.speed < 0.05 && w.s < 38.2 && !cmd.throttle, "creep through blockage");
            warned |= cmd.hazards;
        }
    }
    check(warned && w.maxStall > 60 && w.s > 150, "did not resume after road cleared");
}
void downhill() {
    for (double grade : {-0.07, 0., 0.07})
        for (double decel : {2.5, 5., 7.}) {
            World w(300, 15, 0, nullptr);
            double line = 15 * 15 / (2 * decel) + w.c.front + 0.24;
            for (int i = 0; i < 200; ++i) {
                w.resetFrame();
                w.f.road.grade = grade;
                w.f.road.light = Light::Red;
                w.f.road.lineDistance = line - w.s;
                w.advance();
                check(w.s + w.c.front <= line, "line overrun on grade");
            }
            check(line - w.c.front - w.s <= 0.5 && w.f.ego.speed < 0.01, "stop too far from line");
        }
}
void bias() {
    for (double error : {-0.30, 0.20, 0.30}) {
        World w(270, 8.333, 0, nullptr);
        w.stripeBias = error;
        while (w.s < 200 && w.t() < 40) {
            w.resetFrame();
            w.advance();
        }
        check(w.s >= 200 && w.peak <= 0.30 && std::sqrt(w.sum2 / w.count) <= 0.15,
              "sustained camera offset");
    }
}
void crossingAgain() {
    World w(260, 8, 0, nullptr);
    bool released = false, rebraked = false;
    // The pedestrian clears the lane, then turns back before the car reaches it.
    while (w.t() < 24 && w.s < 100) {
        w.resetFrame();
        double t = w.t();
        double pos = 1.5 * (t - 4.1);
        if (t > 7.1)
            pos = 4.5 - 1.5 * (t - 7.1);
        w.add(45, pos, 0, t > 7.1 ? -1.5 : 1.5, Kind::Pedestrian);
        w.f.road.lineDistance = 38 - w.s;
        w.f.road.light = Light::Green;
        auto cmd = w.advance();
        if (t > 6 && cmd.throttle > 0)
            released = true;
        if (t >= 7.1 && released && cmd.brake > 0 && w.info().conflict)
            rebraked = true;
    }
    check(released && rebraked && w.s >= 100 && w.minGap > 0.2, "missed return crossing");
}
void emergencyStop() {
    for (int variant : {0, 1}) {
        World w(220, 10, variant, nullptr);
        bool active = false;
        const double x = 16.;
        while (w.t() < 9) {
            w.resetFrame();
            if (w.t() < 5)
                w.add(x);
            w.add(w.s + 5, 3.6, 8);
            const auto cmd = w.advance();
            if (w.info().emergency) {
                active = true;
                check(cmd.brake == 1 && !cmd.throttle, "emergency arbitration");
            }
            if (w.t() > 3 && w.t() < 5)
                check(w.s + w.c.front < x - 2.25 && w.f.ego.speed < 0.04 && !cmd.throttle,
                      "failed emergency hold");
        }
        check(active && w.minGap > 0 && !w.info().emergency && w.f.ego.speed > 4, "emergency release");
    }
}
// Recreate the legacy LKA replay's misleading nearest-object and three-car
// cases. A nearer rear / adjacent vehicle must not displace a frontal risk.
void historicalSelection() {
    for (double front : {30., 12.}) {
        for (bool reversed : {false, true}) {
            Driver driver;
            check(driver.setRoute({{0, 0}, {100, 0}}), "historical route");
            Frame f;
            f.ego.speed = 10;
            f.objects = {{{-7, 0}, {10, 0}}, {{0, 3.6}, {25, 0}}, {{front, 0}, {}}};
            if (front < 15) {
                f.objects.push_back({{18.5, 0}, {}});
                f.objects.push_back({{30, 0}, {}});
            }
            if (reversed)
                std::reverse(f.objects.begin(), f.objects.end());
            auto cmd = driver.step(f);
            const auto& t = driver.telemetry();
            check(std::abs(t.gap - (front - 5.85)) < 1e-6, "rear or adjacent masked lead");
            check(cmd.throttle * cmd.brake == 0 && cmd.brake <= 1 && cmd.throttle <= 1 &&
                      std::abs(cmd.steer) <= Config{}.maxSteer, "historical unbounded command");
            if (front < 15)
                check(t.emergency && cmd.brake == 1 && !cmd.throttle, "lost urgent lead");
            else
                check(!t.emergency, "unnecessary emergency");
            std::cout << "historical front=" << front << " reversed=" << reversed
                      << " gap=" << t.gap << " ttc=" << t.collisionTime << " brake=" << cmd.brake
                      << " throttle=" << cmd.throttle << " steer=" << cmd.steer << '\n';
        }
    }
}
void followingOverride() {
    for (const double dt : {0.05, 0.08}) {
        Driver d;
        check(d.setRoute({{0, 0}, {250, 0}}), "override route");
        Frame f;
        f.ego.speed = 10;
        Command prev;
        // Build up positive acceleration, then replace the moving target with
        // an urgent stationary hazard or a loss of data.
        for (int k = 0; k < 12; ++k) {
            f.time += dt;
            f.ego.pos.x += dt * 10;
            f.objects = {{{f.ego.pos.x + 46, 0}, {12, 0}}};
            prev = d.step(f);
        }
        check(prev.throttle > 0.5 && !prev.brake, "not following before override");
        f.time += dt;
        f.objects = {{{f.ego.pos.x + 13, 0}, {}}};
        const auto stop = d.step(f);
        check(stop.brake == 1 && !stop.throttle && d.telemetry().emergency, "AEB delayed by ACC");
        f.time += dt;
        f.objectsOK = false;
        const auto missing = d.step(f);
        check(missing.brake == 1 && !missing.throttle, "sensor loss delayed by ACC");
    }
}
void controls() {
    World w(320, 8.33, 0, nullptr);
    while (w.s < 120 && w.t() < 20) {
        w.resetFrame();
        w.f.road.light = Light::Green;
        w.f.road.lineDistance = 49 - w.s;
        w.f.road.limit = 8.38;
        // The literal 4 m longitudinal and 25 m lateral reading of the rule.
        w.add(4, -25 + w.t() * 5 / 3.6, 0, 5 / 3.6, Kind::Pedestrian);
        w.advance();
    }
    check(w.s >= 120 && w.emergencies == 0 && w.lowest > 8, "false emergency on clear path");
}
} // namespace test

int main() try {
    using namespace test;
    lateAcceleration(false);
    lateAcceleration(true);
    repeatedMerge(true);
    repeatedMerge(false);
    longBlock();
    downhill();
    bias();
    crossingAgain();
    emergencyStop();
    historicalSelection();
    followingOverride();
    controls();
    return 0;
} catch (const std::exception& e) {
    std::cerr << "FAIL " << e.what() << '\n';
    return 1;
}
