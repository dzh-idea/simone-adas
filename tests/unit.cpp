#include "adas/driver.hpp"
#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <string>

using namespace adas;
int checks = 0;
void require(bool pass, const char* message) {
    ++checks;
    if (!pass)
        throw std::runtime_error(message);
}
int application(int argc, char** argv) try {
    require(argc == 2, "supply config");
    Config c = Config::load(argv[1]);
    require(c.maxBrake > c.comfort && c.gap < 1 && c.parkShiftBudget == 2, "config values");
    Route path;
    require(!path.replace({}) && !path.replace({{1, 2}}) && !path.replace({{1, 1}, {1, 1}}),
            "empty route");
    require(path.replace({{0, 0}, {0, 0}, {20, 0}, {20, 30}, {50, 30}}), "route");
    require(!path.replace({{0, 0}, {NAN, 1}}) && path.length() == 80 && path.at(30).y == 10,
            "transaction");
    require(path.project({-3, 0}).s == -3 && path.project({20, 10}).s == 30, "signed distance");
    require(ttc(4, 1) == 4 && ttc(0, 0) == 0 && ttc(-2, 4) == 0 && ttc(2, -1) == inf &&
                ttc(10, 1e-6) == inf && ttc(3, 0) == inf,
            "ttc");
    Driver d(c);
    {
        Driver reload(c);
        Frame sample;
        require(reload.setRoute({{0, 0}, {200, 0}}), "first route");
        sample.ego.yaw = pi;
        require(reload.step(sample).brake == 1, "wrong-way route accepted");
        sample.ego.yaw = 0;
        sample.road.signDistance = 5;
        sample.road.nextLimit = 4;
        sample.time = .05;
        reload.step(sample);
        sample.road = {};
        sample.ego.pos.x = 2;
        sample.time = .10;
        reload.step(sample);
        require(reload.telemetry().limit == 4, "posted speed not applied");
        require(reload.setRoute({{2, 0}, {200, 1}}), "replacement route");
        sample.time = .15;
        reload.step(sample);
        require(reload.telemetry().limit == inf, "old speed sign carried to replacement route");
    }
    Frame f;
    f.ego.speed = 10;
    require(d.step(f).brake == 1, "missing route");
    d.reset();
    require(d.setRoute({{0, 0}, {40, 0}, {100, 0}}) && !d.setRoute({}), "preserve route");
    auto tick = [&]() {
        f.time += 0.05;
        return d.step(f);
    };
    require(tick().throttle > 0 && d.telemetry().gap == inf, "empty observation");
    Object behind{{-7, 0}, {12, 0}}, beside{{3, 3.6}, {6, 0}}, ahead{{30, 0}, {8, 0}};
    f.objects = {behind, beside};
    require(tick().throttle > 0 && d.telemetry().gap == inf, "rear and adjacent");
    f.objects.push_back(ahead);
    tick();
    double gap = d.telemetry().gap;
    require(std::abs(gap - (30 - c.front - 2.25)) < 1e-6, "closest car is behind");
    std::reverse(f.objects.begin(), f.objects.end());
    tick();
    require(gap == d.telemetry().gap, "permutation");
    f.objects = {{{10, 0}, {0, 0}}, beside, behind};
    auto cmd = tick();
    require(cmd.brake == 1 && cmd.throttle == 0 && d.telemetry().emergency, "AEB priority");
    f.objects.clear();
    require(tick().brake == 1, "no early release");
    for (int i = 0; i < 12; i++)
        cmd = tick();
    require(cmd.throttle > 0 && !d.telemetry().emergency, "brake released");
    for (bool* ok : {&f.gpsOK, &f.objectsOK, &f.mapOK}) {
        *ok = false;
        cmd = tick();
        require(cmd.hazards && cmd.brake == 1 && !cmd.throttle, "lost sensor");
        *ok = true;
    }
    require(d.step(f).brake == 1, "duplicate timestamp");
    f.objects = {{{NAN, 1}, {}}};
    require(tick().brake == 1, "malformed track");
    f.objects.clear();
    f.road.light = Light::Unknown;
    require(tick().brake == 1, "unknown signal without line");
    f.road = {};
    f.road.merge = 1;
    require(!tick().left, "solid or oncoming");
    f.road.canLeft = true;
    require(tick().left, "signal before changing");
    for (int i = 0; i < 23; i++)
        tick();
    require(d.telemetry().changing, "shift");
    f.objects = {{{-17, 3.6}, {19, 0}, 0, 4.5, 1.8, Kind::Car, {3, 0}}};
    tick();
    require(std::string(d.telemetry().state) == "abort", "accelerating rear car");
    d.reset();
    require(tick().brake == 1 && !d.telemetry().changing, "case reset");
    std::cout << checks << " contract checks passed\n";
    return 0;
} catch (const std::exception& e) {
    std::cerr << "check " << checks << ": " << e.what() << '\n';
    return 1;
}
