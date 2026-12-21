#include "adas/parking.hpp"
#include "adas/driver.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
using namespace adas;

void check(bool ok, const char* message) {
    if (!ok)
        throw std::runtime_error(message);
}

using Corners = std::array<Vec, 4>;

Corners corners(Vec center, double yaw, double length, double width) {
    const Vec x = unit(yaw) * (length / 2), y = left(unit(yaw)) * (width / 2);
    return {center + x + y, center - x + y, center - x - y, center + x - y};
}

// Independent vertex projection. Positive values are conservative lower bounds
// on separation, negative or zero means the boxes touch or intersect.
double gap(const Corners& a, const Corners& b) {
    double result = -inf;
    for (const Corners* box : {&a, &b}) {
        for (int i : {0, 1}) {
            const Vec axis = (*box)[i] - (*box)[i + 1];
            double low = inf, high = -inf;
            for (Vec p : a)
                for (Vec q : b) {
                    const double distance = dot(axis, p - q);
                    low = std::min(low, distance);
                    high = std::max(high, distance);
                }
            result = std::max(result, std::max(low, -high) / norm(axis));
        }
    }
    return result;
}

struct Lot {
    Config config;
    Frame f;
    Vec base{38.3, -73.9}, axis, side;
    Bay goal;
    double wall, rearEdge;

    Lot(bool parallel, double yaw, bool mirror, double pitch, bool compact = false) {
        axis = unit(yaw);
        side = left(axis) * (mirror ? 1. : -1.);
        const double depth = parallel ? (compact ? 2.9 : 3.4) : (compact ? 5.1 : 5.9);
        const double bayYaw = yaw + (parallel ? 0. : (mirror ? -pi / 2 : pi / 2));
        goal = {base + side * depth, bayYaw, parallel ? pitch : 5.6, parallel ? 2.5 : pitch};
        f.ego = {base - axis * 19 + side * 0.03, yaw + 0.012};
        f.parkingExit = Ego{base + axis * 26, yaw};
        for (double sign : {-1., 1.}) {
            Bay adj = goal;
            adj.center = adj.center + axis * (sign * pitch);
            f.objects.push_back({adj.center, {}, adj.yaw});
            f.bays.push_back(adj);
        }
        f.bays.push_back(goal);
        wall = compact ? 2.8 : 3.8;
        rearEdge = depth + (parallel ? goal.width : goal.length) / 2;
        for (double d : {-wall, rearEdge}) {
            f.objects.push_back({base + side * d, {}, yaw, 100., 0.05, Kind::Static});
        }
    }
};

// Midpoint bicycle integration. Only the controller can select the driving
// direction. Brakes remove kinetic speed and cannot change its sign.
void integrate(Ego& ego, Command u, double dt, const Config& c) {
    const double sign = u.gear == Gear::Reverse ? -1. : 1.;
    const double v = std::abs(ego.speed);
    const double next = std::max(0., v + dt * (u.throttle * c.maxAccel - u.brake * c.maxBrake));
    const double ds = sign * dt * (v + next) / 2;
    const double angle = ds * std::tan(u.steer) / c.wheelbase;
    ego.pos = ego.pos + unit(ego.yaw + angle / 2) * ds;
    ego.yaw = wrap(ego.yaw + angle);
    ego.speed = sign * next;
}

void blocked(Lot lot) {
    Parking driver(lot.config);
    auto& f = lot.f;
    const auto& b = lot.goal;
    f.objects.push_back({b.center, {}, b.yaw});
    for (int i = 0; i < 8; ++i) {
        const auto u = driver.step(f);
        check(!driver.selected() && u.brake == 1 && u.hazards && u.throttle == 0,
              "occupied lot accepted");
        f.time += 0.05;
    }
    f.objects.pop_back();
    f.bays.back().length = lot.config.front + lot.config.rear - 0.1;
    check(driver.step(f).hazards && !driver.selected(), "short bay accepted");
    f.bays.back() = lot.goal;
    f.objectsOK = false;
    f.time += 0.05;
    check(driver.step(f).hazards && !driver.selected(), "invalid perception accepted");
    f.time += 0.05;
    f.objectsOK = true;
    f.objects.front().vel.x = 1e100;
    check(driver.step(f).hazards && !driver.selected(), "invalid velocity accepted");
    f.objects.front().vel.x = 0;
    f.time += 0.05;
    f.parkingExit.reset();
    const auto u = driver.step(f);
    check(u.brake == 1 && u.gear == Gear::Drive, "reverse without parking request");
}

void interruptedPlan(Lot lot) {
    auto& f = lot.f;
    Parking driver(lot.config);
    Command u;
    for (int i = 0; i < 18; ++i) {
        u = driver.step(f);
        f.time += 0.05;
    }
    check(u.throttle > 0 && u.gear == Gear::Drive, "approach not armed");
    f.ego.speed = -0.35;
    u = driver.step(f);
    check(u.hazards && u.brake == 1 && !u.throttle, "wrong direction applied traction");
    f.ego.speed = 0;
    f.time += 0.05;
    f.parkingExit->pos.x += 4;
    u = driver.step(f);
    check(u.hazards && u.brake == 1 && !u.throttle, "used plan for a different exit");
}

// An idealized pair of virtual sensors, with full surround coverage. Generate
// observations only. The driver must recover the world-frame moving objects.
Frame sensorInput(Frame f) {
    auto& s = f.sensors.emplace();
    const Vec u = unit(f.ego.yaw);
    auto local = [u](Vec v) { return Vec{dot(v, u), dot(v, left(u))}; };
    s.speed = f.ego.speed;
    for (auto object : f.objects) {
        object.pos = local(object.pos - f.ego.pos);
        object.vel = local(object.vel - u * s.speed);
        object.acc = local(object.acc);
        object.yaw = wrap(object.yaw - f.ego.yaw);
        s.camera.push_back(object);
        s.radar.push_back(object);
    }
    std::reverse(s.radar.begin(), s.radar.end());
    f.objects.clear();
    return f;
}

void run(Lot lot, double dt, bool interrupt, bool checkCentering = false) {
    using Phase = Parking::Phase;
    auto& f = lot.f;
    const auto& c = lot.config;
    const auto& bay = lot.goal;
    Parking driver(c);
    Driver integrated(c);
    Gear gear = Gear::Drive;
    double lastSteer = 0;
    double minGap = inf, minEdge = inf, reverse = 0;
    double hold = 0, startHold = inf, startBlock = inf, parkedError = inf;
    bool brakeCheck = false, dropout = false, predicted = false, gpsLoss = false;
    double frontToLine = inf;
    int shifts = 0;
    double bayOffset = inf;
    for (; f.time <= 300 && !driver.done(); f.time += dt) {
        const auto phase = driver.phase();
        if (interrupt && phase == Phase::Enter && gear == Gear::Drive)
            startBlock = std::min(startBlock, f.time);
        const double elapsed = f.time - startBlock;
        const bool block = elapsed >= 0 && elapsed < 1.2;
        const bool crossing = elapsed >= 1.2 && elapsed < 4.2;
        if (block) {
            // Pedestrian appears behind us while stopped, before engaging reverse.
            f.objects.push_back(
                {f.ego.pos - unit(f.ego.yaw) * 1.85, {}, f.ego.yaw, 0.45, 0.45, Kind::Pedestrian});
        }
        if (crossing) {
            // At t=0 the pedestrian is outside the swept area. A current-pose
            // test alone would let the car reverse into the crossing trajectory.
            const Vec lateral = left(unit(f.ego.yaw));
            f.objects.push_back({f.ego.pos - unit(f.ego.yaw) * 1.85 + lateral * (3 - 2 * (elapsed - 1.2)),
                                 lateral * -2, f.ego.yaw, 0.45, 0.45, Kind::Pedestrian});
        }
        if (interrupt && phase == Phase::Hold && f.time - startHold >= 4 && !dropout) {
            f.objectsOK = false;
            dropout = true;
        }
        if (interrupt && phase == Phase::Enter && f.ego.speed < -0.5 && std::abs(lastSteer) > 0.25 &&
            !gpsLoss) {
            f.gpsOK = false;
            gpsLoss = true;
        }
        const auto shadow = driver.step(f);
        const auto u = integrated.step(interrupt ? f : sensorInput(f));
        check(shadow.brake == u.brake && shadow.throttle == u.throttle && shadow.steer == u.steer &&
                  shadow.gear == u.gear && shadow.left == u.left && shadow.right == u.right &&
                  shadow.hazards == u.hazards && driver.done() == integrated.telemetry().done,
              "driver and parking output diverged");
        if (!f.gpsOK) {
            check(u.brake == 1 && u.gear == Gear::Reverse && u.steer == lastSteer && u.hazards,
                  "lost GPS while reversing");
            f.gpsOK = true;
        }
        if (!f.objectsOK) {
            check(u.brake == 1 && u.hazards, "missed perception dropout");
            f.objectsOK = true;
            startHold = inf;
        }
        if (block) {
            check(u.gear == Gear::Drive && u.brake == 1 && u.hazards, "unsafe reverse");
            brakeCheck = true;
        }
        if (crossing) {
            if (elapsed < 1.5) {
                check(u.gear == Gear::Drive && u.brake == 1 && u.hazards, "ignored crossing");
                predicted = true;
            }
        }
        if (u.gear != gear) {
            check(std::abs(f.ego.speed) < 0.01 && u.brake == 1, "shift while moving");
            gear = u.gear;
            ++shifts;
        }
        check(u.throttle >= 0 && u.throttle <= 1 && u.brake >= 0 && u.brake <= 1 &&
                  u.throttle * u.brake == 0,
              "pedal conflict or saturation");
        check(std::abs(u.steer) <= c.maxSteer + 1e-8 &&
                  std::abs(u.steer - lastSteer) <= dt * c.steerRate + 1e-8,
              "steering limits");
        lastSteer = u.steer;
        if (phase == Phase::Hold && driver.phase() == Phase::Depart)
            hold = f.time - startHold;

        for (int i = 0; i < 4; ++i) {
            integrate(f.ego, u, dt / 4, c);
            reverse += std::max(0., -f.ego.speed) * dt / 4;
            const Vec center = f.ego.pos + unit(f.ego.yaw) * ((c.front - c.rear) / 2);
            const auto car = corners(center, f.ego.yaw, c.front + c.rear, c.width);
            for (const auto& o : f.objects) {
                const Vec actual = o.pos + o.vel * ((i + 1) * dt / 4);
                minGap = std::min(minGap, gap(car, corners(actual, o.yaw, o.length, o.width)));
            }
            for (Vec p : car) {
                const double y = dot(p - lot.base, lot.side);
                minEdge = std::min({minEdge, y + lot.wall, lot.rearEdge - y});
                frontToLine =
                    std::min(frontToLine, 0.3 + c.front + dot(f.parkingExit->pos - p, lot.axis));
                if (driver.phase() == Phase::Hold) {
                    const Vec d = p - bay.center;
                    check(std::abs(dot(d, unit(bay.yaw))) <= bay.length / 2 &&
                              std::abs(dot(d, left(unit(bay.yaw)))) <= bay.width / 2,
                          "outside bay");
                }
            }
            if (driver.phase() == Phase::Hold) {
                startHold = std::min(startHold, f.time);
                parkedError = std::abs(wrap(f.ego.yaw - bay.yaw));
                bayOffset = norm(center - bay.center);
                check(std::abs(f.ego.speed) < 0.01 && parkedError < 0.04, "not aligned");
            }
        }
        if (block || crossing)
            f.objects.pop_back();
    }
    const double error = norm(f.ego.pos - f.parkingExit->pos);
    const double exitYaw = std::abs(wrap(f.ego.yaw - f.parkingExit->yaw));
    std::cout << std::fixed << std::setprecision(4) << "dt_s=" << dt << " duration_s=" << f.time
              << " stopped_s=" << hold << " reverse_m=" << reverse << " shifts=" << shifts
              << " min_gap_m=" << minGap << " min_edge_m=" << minEdge
              << " bay_yaw_error_rad=" << parkedError << " final_error_m=" << error
              << " bay_center_error_m=" << bayOffset << " exit_yaw_rad=" << exitYaw
              << " contact=" << (minGap <= 0) << " line_gap_m=" << frontToLine << " sensors=" << !interrupt
              << " obstacle_hold=" << brakeCheck << " predicted=" << predicted << " dropout=" << dropout
              << " gps_loss=" << gpsLoss << " phase=" << static_cast<int>(driver.phase()) << '\n';
    check(exitYaw < 0.04, "exit heading");
    check(driver.done() && f.time <= 300 && shifts == 2 && reverse > 3, "incomplete maneuver");
    check(driver.selected() && norm(driver.selected()->center - bay.center) < 0.001, "wrong bay");
    // An unconstrained stopping pose can pass the body-inside-bay check while
    // ending unnecessarily far back. Test both objectives together.
    if (checkCentering) {
        check(bayOffset < 0.24, "excessive centre offset for a medium parallel bay");
        check(minGap > 0.19, "lost clearance while centring the vehicle");
    }
    check(!interrupt || (brakeCheck && predicted && dropout && gpsLoss), "missing fault injection");
    check(hold >= 10 && std::isfinite(hold), "insufficient uninterrupted dwell");
    check(minGap > 0.08 && minEdge > 0.08, "collision or road edge violation");
    check(error < 0.1 && std::abs(f.ego.speed) < 0.01 && frontToLine > 0, "missed finish");
    check(integrated.step(f).brake == 1, "missing terminal brake");
    integrated.reset();
    f.parkingExit.reset();
    f.time = 0;
    check(integrated.setRoute({f.ego.pos, f.ego.pos + lot.axis * 100}), "route reset");
    check(integrated.step(f).gear == Gear::Drive && !integrated.telemetry().done,
          "parking state leaked into next case");
}
} // namespace

int main(int argc, char** argv) {
    try {
        if (argc == 2 && std::string(argv[1]) == "sweep") {
            for (double pitch : {5.8, 6.0, 6.2, 6.3, 6.4, 6.5, 6.8}) {
                for (bool mirror : {false, true}) {
                    for (double step : {0.02, 0.05, 0.08}) {
                        std::cout << "length_m=" << pitch << " mirror=" << mirror << ' ';
                        run(Lot(true, mirror ? -1.10 : 0.61, mirror, pitch, pitch < 6.), step,
                            false, pitch >= 6.3 && pitch <= 6.4);
                    }
                }
            }
            return 0;
        }
        check(argc == 2 && (std::string(argv[1]) == "07" || std::string(argv[1]) == "08"),
              "usage: parking_tests 07|08|sweep");
        const bool parallel = std::string(argv[1]) == "08";
        const Lot normal(parallel, 0, false, parallel ? 6.5 : 2.7);
        blocked(normal);
        interruptedPlan(normal);
        run(normal, 0.05, false);
        run(Lot(parallel, 2.83, true, parallel ? 6.3 : 2.6), 0.02, true);
        run(Lot(parallel, -1.3, false, parallel ? 6.8 : 2.8), 0.08, false);
        run(Lot(parallel, 0, false, parallel ? 5.8 : 2.4, true), 0.05, false);
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
