#pragma once
#include "adas/driver.hpp"
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

namespace test {
using namespace adas;
inline void check(bool ok, const std::string& what) {
    if (!ok)
        throw std::runtime_error(what);
}
struct Map {
    std::vector<Vec> samples;
    Route path;
    Map(double length, double radius = 0, int variant = 0, bool city = false) {
        double yaw = variant ? 0.54 : 0;
        Vec pos = variant ? Vec{173, -59} : Vec{};
        samples.push_back(pos);
        for (int i = 0; i < static_cast<int>(length * 2); ++i) {
            double s = i * 0.5, k = 0;
            if (radius != 0 && s >= 30 && s < 30 + std::min(std::abs(radius) * 2.45, 110.))
                k = 1 / radius;
            if (city) {
                double station = std::fmod(s, 920.);
                if (station > 145 && station < 235)
                    k = 1. / 90;
                if (station > 360 && station < 450)
                    k = -1. / 90;
                if (station > 580 && station < 660)
                    k = -1. / 65;
                if (station > 740 && station < 820)
                    k = 1. / 65;
            }
            pos = pos + unit(yaw + 0.25 * k) * 0.5;
            yaw += 0.5 * k;
            samples.push_back(pos);
        }
        check(path.replace(samples), "bad test geometry");
    }
    double heading(double s) const {
        Vec t = path.at(s + 0.25) - path.at(s - 0.25);
        return std::atan2(t.y, t.x);
    }
    Object obj(double s, double d = 0, double speed = 0, double vy = 0, Kind kind = Kind::Car,
               double ax = 0) const {
        double yaw = heading(s);
        Vec dir = unit(yaw);
        Vec velocity = dir * speed + left(dir) * vy;
        if (std::abs(vy) > 0.1 || speed < 0)
            yaw += std::atan2(vy, speed);
        double l = 4.5, w = 1.8;
        if (kind == Kind::Pedestrian)
            l = w = 0.6;
        if (kind == Kind::Bicycle) {
            l = 1.8;
            w = 0.65;
        }
        if (kind == Kind::Static)
            l = w = 0.5;
        return {path.at(s, d), velocity, yaw, l, w, kind, dir * ax};
    }
};

// Independent oriented-box separation test, including rear axle to centre shift.
inline double clearance(const Ego& e, const Config& c, const Object& o) {
    Vec a = unit(e.yaw), b = unit(o.yaw);
    Vec delta = o.pos - e.pos - a * (0.5 * (c.front - c.rear));
    double separation = -inf;
    for (Vec u : {a, b, left(a), left(b)}) {
        double sum = std::abs(dot(a, u)) * (c.front + c.rear) + std::abs(dot(left(a), u)) * c.width +
                     std::abs(dot(b, u)) * o.length + std::abs(dot(left(b), u)) * o.width;
        separation = std::max(separation, std::abs(dot(delta, u)) - sum / 2);
    }
    return separation;
}

struct World {
    Config c;
    Map m;
    Frame f;
    Driver driver;
    std::ofstream trace;
    double dt, s = 0, d = 0, peak = 0, sum2 = 0, minGap = inf, lowest = inf, accelPeak = 0, maxStall = 0;
    double firstLeft = inf, firstRight = inf, firstShift = inf, settled = inf, stopAt = inf,
           minEdge = inf;
    double lastSteer = 0, minLead = inf, lastLead = inf, maxLead = 0, stripeBias = 0;
    int count = 0, braking = 0, stops = 0, emergencies = 0, cameraFrames = 0;
    bool stopped = false;
    double brakeAt = inf, aebAt = inf, aebTtc = inf, slew = 0, previousAx = 0, maxJerk = 0;
    int modes = 0, contacts = 0, edgeExits = 0;
    std::string previousState;
    int variant;
    World(double length, double speed, int var, const char* log, double radius = 0, bool city = false)
        : m(length, radius, var, city), driver(c), dt(var ? 0.08 : 0.05), variant(var) {
        check(driver.setRoute(m.samples), "set route");
        f.ego = {m.path.at(0), m.heading(0), speed};
        if (log) {
            const auto path = std::filesystem::u8path(log);
            check(!std::filesystem::exists(path), "trace exists, choose a new file");
            trace.exceptions(std::ios::badbit | std::ios::failbit);
            trace.open(path);
            check(trace.good(), "open trace");
            trace
                << "time,s,d,speed,front_gap,stop_line,steer,throttle,brake,left,right,hazards,conflict,"
                   "offset,mode,camera_lane,control_error_m,control_heading_rad,stalled_s,ttc_s\n";
        }
    }
    double t() const { return f.time; }
    const Telemetry& info() const { return driver.telemetry(); }
    void resetFrame() {
        f.objects.clear();
        f.road = {};
        f.road.limit = 11.15;
    }
    void add(double along, double lateral = 0, double speed = 0, double vy = 0, Kind k = Kind::Car,
             double ax = 0) {
        f.objects.push_back(m.obj(along, lateral, speed, vy, k, ax));
    }
    Command advance(double edgeLo = -1.8, double edgeHi = 1.8) {
        if (variant)
            std::reverse(f.objects.begin(), f.objects.end());
        Ego& e = f.ego;
        // Synthesize body-frame observations from the world. The controller
        // gets no privileged list of world objects on this path.
        Frame measured = f;
        measured.objects.clear();
        auto& sensor = measured.sensors.emplace();
        Vec dir = unit(e.yaw);
        auto body = [&](Vec v) { return Vec{dot(v, dir), dot(v, left(dir))}; };
        sensor.speed = e.speed;
        sensor.yawRate = e.speed * std::tan(lastSteer) / c.wheelbase + 0.0006 * std::cos(t() * 5);
        double center = std::round(d / f.road.laneWidth) * f.road.laneWidth;
        for (int i = -1; i <= 11; ++i) {
            double noise = stripeBias + (variant ? 0.024 : 0.012) * std::sin(3.2 * t() + i * 1.57);
            sensor.leftLine.push_back(body(m.path.at(s + i, center + 1.8 + noise) - e.pos));
            sensor.rightLine.push_back(body(m.path.at(s + i, center - 1.8 + noise) - e.pos));
        }
        for (auto obj : f.objects) {
            obj.pos = body(obj.pos - e.pos);
            obj.yaw = wrap(obj.yaw - e.yaw);
            obj.vel = body(obj.vel - dir * e.speed);
            obj.acc = body(obj.acc);
            sensor.camera.push_back(obj);
            obj.pos.x += 0.014 * std::sin(t() * 2);
            sensor.radar.push_back(obj);
        }
        if (variant && count >= 70 && count <= 71)
            sensor.cameraOK = false;
        const Command cmd = driver.step(measured);
        if (driver.telemetry().cameraLane)
            ++cameraFrames;
        const auto& out = info();
        if (trace.is_open())
            trace << t() << ',' << s << ',' << d << ',' << e.speed << ',' << out.gap << ','
                  << f.road.lineDistance - c.front << ',' << cmd.steer << ',' << cmd.throttle << ','
                  << cmd.brake << ',' << cmd.left << ',' << cmd.right << ',' << cmd.hazards << ','
                  << out.conflict << ',' << out.offset << ',' << out.state << ',' << out.cameraLane << ','
                  << out.controlError << ',' << out.controlHeading << ',' << out.stalled << ','
                  << out.collisionTime << '\n';
        check(cmd.gear == Gear::Drive && cmd.throttle * cmd.brake == 0 && cmd.brake >= 0 &&
                  cmd.throttle >= 0 && cmd.brake <= 1 && cmd.throttle <= 1,
              "pedal/gear violation");
        check(std::abs(cmd.steer) <= c.maxSteer + 1e-6 &&
                  std::abs(cmd.steer - lastSteer) <= dt * c.steerRate + 1e-6,
              "steering violation");
        slew = std::max(slew, std::abs(cmd.steer - lastSteer) / dt);
        lastSteer = cmd.steer;
        if (!previousState.empty() && previousState != out.state)
            ++modes;
        previousState = out.state;
        if (cmd.brake > 0.01)
            brakeAt = std::min(brakeAt, t());
        if (out.emergency && !std::isfinite(aebAt)) {
            aebAt = t();
            aebTtc = out.collisionTime;
        }
        if (cmd.left)
            firstLeft = std::min(firstLeft, t());
        if (cmd.right)
            firstRight = std::min(firstRight, t());
        if (out.changing)
            firstShift = std::min(firstShift, t());
        if (!out.changing && std::abs(d) > 3.4)
            settled = std::min(settled, t());
        if (e.speed < 0.04 && !stopped) {
            ++stops;
            stopAt = t();
        }
        stopped = e.speed < 0.04;
        if (cmd.brake > 0.01)
            ++braking;
        if (out.emergency)
            ++emergencies;
        if (std::isfinite(out.gap)) {
            minLead = std::min(minLead, out.gap);
            maxLead = std::max(maxLead, out.gap);
            lastLead = out.gap;
        }
        maxStall = std::max(maxStall, out.stalled);
        peak = std::max(peak, std::abs(d));
        sum2 += d * d;
        ++count;
        lowest = std::min(lowest, e.speed);
        // Integrate the commanded pedals and wheel angle, never the planner's reference.
        double a = cmd.throttle * c.maxAccel - cmd.brake * c.maxBrake - 9.81 * std::sin(f.road.grade);
        const double realized = std::max(a, -e.speed / dt);
        if (count > 1)
            maxJerk = std::max(maxJerk, std::abs(realized - previousAx) / dt);
        previousAx = realized;
        double step = dt / 4;
        for (int sub = 0; sub <= 4; ++sub) {
            for (auto o : f.objects) {
                o.pos = o.pos + o.vel * (sub * step);
                minGap = std::min(minGap, clearance(e, c, o));
            }
            if (minGap <= 0)
                ++contacts;
            check(minGap > 0, "body collision at " + std::to_string(t()));
            if (sub == 4)
                break;
            double v = std::max(0., e.speed + step * a);
            accelPeak = std::max(accelPeak, std::abs(v - e.speed) / step);
            double dl = 0.5 * (v + e.speed) * step;
            double dyaw = dl * std::tan(cmd.steer) / c.wheelbase;
            e.pos = e.pos + unit(e.yaw + 0.5 * dyaw) * dl;
            e.yaw = wrap(e.yaw + dyaw);
            e.speed = v;
        }
        Projection p = m.path.project(e.pos, s - 2, s + 5);
        s = p.s;
        d = p.d;
        for (double x : {-c.rear, c.front})
            for (double y : {-c.width / 2, c.width / 2}) {
                Vec corner = e.pos + unit(e.yaw) * x + left(unit(e.yaw)) * y;
                double lat = m.path.project(corner, s - 3, s + 6).d;
                minEdge = std::min({minEdge, lat - edgeLo, edgeHi - lat});
            }
        if (minEdge < 0)
            ++edgeExits;
        check(minEdge >= 0, "road boundary at " + std::to_string(t()));
        f.time = count * dt;
        return cmd;
    }
    void summary() const {
        std::cout << std::fixed << std::setprecision(4) << " dt=" << dt << " time=" << t() << " s=" << s
                  << " d=" << d << " peak=" << peak << " rmse=" << std::sqrt(sum2 / std::max(1, count))
                  << " edge=" << minEdge << " clearance=" << minGap << " min_lead=" << minLead
                  << " vmin_kmh=" << lowest * 3.6 << " ax=" << accelPeak << " aeb_samples=" << emergencies
                  << " stops=" << stops << " shift_s=" << firstShift << " centered_s=" << settled
                  << " stall=" << maxStall << " steer_rate=" << slew << " mode_changes=" << modes
                  << " brake_s=" << brakeAt << " aeb_s=" << aebAt << " aeb_ttc_s=" << aebTtc
                  << " peak_jerk=" << maxJerk << " contacts=" << contacts << " edge_exits=" << edgeExits
                  << " state=" << info().state << '\n';
    }
    ~World() { summary(); }
};
} // namespace test
