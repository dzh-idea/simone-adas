#include "adas/driver.hpp"
#include "adas/sensing.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace adas;

void require(bool ok, const char* why) {
    if (!ok)
        throw std::runtime_error(why);
}

// Generate observations from world geometry. No reference errors are passed
// to Sensing or Driver. A biased GPS pose is used in the integration test.
Vec body(Vec displacement, double yaw) {
    const auto axis = unit(yaw);
    return {dot(displacement, axis), dot(displacement, left(axis))};
}

Sensors stripes(Ego pose, double bias = 0) {
    Sensors s;
    s.speed = pose.speed;
    for (int i = 0; i < 16; ++i) {
        s.leftLine.push_back(body(Vec{pose.pos.x + i, 1.8 + bias} - pose.pos, pose.yaw));
        s.rightLine.push_back(body(Vec{pose.pos.x + i, -1.8 + bias} - pose.pos, pose.yaw));
    }
    return s;
}

void lanes() {
    Sensing fusion;
    Frame f;
    f.ego = {{0, 0.34}, 0.045, 8};
    f.sensors = stripes(f.ego);
    auto& s = *f.sensors;
    s.leftLine[2].y -= 5;
    s.rightLine[0].y += 4;
    std::reverse(s.leftLine.begin(), s.leftLine.end());
    const auto both = fusion.update(f);
    require(both.valid && std::abs(both.lateral - 0.34) < 1e-5 && std::abs(both.heading - 0.045) < 1e-5,
            "error sign or outlier rejection");
    s.rightLine.clear();
    const auto single = Sensing{}.update(f);
    require(single.valid && std::abs(single.lateral - both.lateral) < 1e-5, "one-sided normal offset");
    s.leftLine.clear();
    s.yawRate = 0.2;
    f.time = 0.12;
    const auto predicted = fusion.update(f);
    require(predicted.valid && std::abs(predicted.lateral - 0.3947) < 0.001 &&
                std::abs(predicted.heading - 0.069) < 1e-5,
            "inertial prediction");
    f.time = 0.34;
    require(!fusion.update(f).valid, "stale stripe persisted");
    f.time = 1;
    s = stripes(f.ego);
    s.cameraAge = 0.1;
    s.yawRate = -0.1;
    const auto delayed = fusion.update(f);
    require(delayed.valid && std::abs(delayed.heading - 0.035) < 1e-5 &&
                std::abs(delayed.lateral - 0.372) < 0.001,
            "delayed stripe compensation");
    f.time += 0.05;
    s.cameraAge = 0.15;
    for (auto& pt : s.leftLine)
        pt.y += 0.1;
    const auto repeated = fusion.update(f);
    require(repeated.valid && std::abs(repeated.lateral - 0.385) < 0.001, "same exposure consumed twice");
    f.time += 0.6;
    s.leftLine = s.rightLine = {{1, 0}, {1, 0}, {1, 0}};
    require(!fusion.update(f).valid, "singular points or stale filter");
    s.leftLine = {{0, 1.8}, {4, 1.8}};
    s.rightLine = {{0, 1}, {4, 1}};
    require(!Sensing{}.update(f).valid, "contradictory stripes");
    s.leftLine.clear();
    s.rightLine.clear();
    s.cameraAge = s.yawRate = 0;
    for (int i = 0; i <= 12; ++i) {
        const double a = i / 50.;
        s.leftLine.push_back({48.2 * std::sin(a), 50 - 48.2 * std::cos(a)});
        s.rightLine.push_back({51.8 * std::sin(a), 50 - 51.8 * std::cos(a)});
    }
    const auto bend = Sensing{}.update(f);
    require(bend.valid && std::abs(bend.curvature - 0.02) < 0.001 && std::abs(bend.lateral) < 0.01,
            "bend fit");
    std::cout << "lateral_m=" << both.lateral << " heading_rad=" << both.heading
              << " curvature_per_m=" << bend.curvature << " predicted_lateral_m=" << predicted.lateral
              << '\n';
}

void separateExposures() {
    Frame f;
    f.ego = {{0, 0.1}, 0, 0};
    f.time = 1;
    f.sensors = stripes(f.ego);
    f.sensors->lineAge = 0.05;
    Sensing fusion;
    require(fusion.update(f).valid, "independent line measurement");
    f.time += 0.05;
    f.sensors = stripes(f.ego, 0.4);
    f.sensors->lineAge = 0.10;
    auto held = fusion.update(f);
    require(held.valid && std::abs(held.lateral - 0.1) < 1e-6, "reused old lane timestamp");
    f.time += 0.05;
    f.sensors->lineAge = 0.;
    require(fusion.update(f).lateral < -0.1, "new line discarded");
    f.time += 0.05;
    f.sensors->lineAge = 0.16;
    require(!Sensing{}.update(f).valid && f.objectsOK, "expired lines accepted with fresh objects");
}

void noise() {
    Frame f;
    Sensing fusion;
    f.ego = {{0, 0.24}, 0, 10};
    double sum = 0;
    for (int i = 0; i < 80; ++i) {
        f.time = 0.04 * i;
        f.sensors = stripes(f.ego, (i % 2 == 0) ? 0.10 : -0.10);
        const auto lane = fusion.update(f);
        require(lane.valid, "noisy lane dropped");
        const double error = lane.lateral - 0.24;
        if (i >= 10)
            sum += error * error;
    }
    const double rms = std::sqrt(sum / 70);
    require(rms < 0.03, "noise not attenuated");
    std::cout << "alternating_bias_rms_m=0.1 filtered_rms_m=" << rms << '\n';
}

void objects() {
    Sensing fusion;
    Frame f;
    f.ego = {{3, 10}, pi / 2, 99};
    auto& s = f.sensors.emplace();
    s.speed = 8;
    s.camera = {{{20, 1}, {-2, -1}, -0.2}};
    s.radar = {{{19.8, 1.4}, {-3, -1}, -0.2}, {{10, 2}, {-8, 0}}};
    fusion.update(f);
    require(f.objectsOK && f.objects.size() == 2 && f.ego.speed == 8, "fusion count");
    const auto& fused = f.objects.front();
    require(norm(fused.pos - Vec{1.9, 29.85}) < 1e-6 && norm(fused.vel - Vec{1, 5.2}) < 1e-6 &&
                std::abs(fused.yaw - (pi / 2 - 0.2)) < 1e-6,
            "world transform");
    std::reverse(s.radar.begin(), s.radar.end());
    f.time = 0.05;
    fusion.update(f);
    require(norm(f.objects.front().pos - Vec{1.9, 29.85}) < 1e-6, "association order");
    s.radar = {{{14, 0.5}, {-3, -2.6}}};
    s.camera.clear();
    f.time += 0.05;
    fusion.update(f);
    require(f.objects.size() == 1 && std::abs(f.objects[0].vel.x - 2.6) < 1e-6 &&
                std::abs(f.objects[0].pos.x - 2.5) < 1e-6,
            "cut-in suppressed");
    s.camera = {{{14, 1.7}, {-3, 0}}};
    f.time += 0.05;
    fusion.update(f);
    require(f.objects.size() == 2 && std::abs(f.objects.back().vel.x - 2.6) < 1e-6,
            "unmatched intrusion blended into adjacent track");
    f.time += 0.05;
    s.cameraAge = 0.3;
    s.camera = {{{8, 0}, {}}};
    s.radarAge = 0.1;
    s.radar[0].acc = {1, 0};
    fusion.update(f);
    require(f.objectsOK && f.objects.size() == 1 && norm(f.objects[0].pos - Vec{2.76, 23.705}) < 1e-5 &&
                norm(f.objects[0].vel - Vec{2.6, 5.1}) < 1e-5,
            "age compensation");
    f.time += 0.05;
    s.radarAge = 0.4;
    fusion.update(f);
    require(!f.objectsOK && f.objects.empty(), "both streams expired");
    f.time += 0.05;
    s.cameraAge = 0;
    s.camera.clear();
    fusion.update(f);
    require(f.objectsOK && f.objects.empty(), "valid empty frame");
    // The rear axle has swept a 0.1 rad arc on a 10 m radius since capture.
    // A fixed target should remain at exactly its measured world position.
    f.time += 0.05;
    f.ego = {{10 * std::sin(0.1), 10 * (1 - std::cos(0.1))}, 0.1, 10};
    s.speed = 10;
    s.yawRate = 1;
    s.cameraAge = 0.1;
    s.camera = {{{16, -3}, {-10, 0}}};
    fusion.update(f);
    require(f.objects.size() == 1 && norm(f.objects[0].pos - Vec{16, -3}) < 1e-6 &&
                norm(f.objects[0].vel) < 1e-6,
            "turn compensation");
    f.time += 0.05;
    s.imuAge = 0.5;
    fusion.update(f);
    require(!f.objectsOK, "stale IMU accepted");
    s.imuAge = 0;
    fusion.update(f);
    fusion.update(f);
    require(!f.objectsOK, "clock reversal accepted");
    std::cout << "fusion_checks=order,cut-in,age,empty,IMU,clock\n";
}

void integrated() {
    Driver driver;
    require(driver.setRoute({{0, 0}, {300, 0}}), "route");
    Frame f;
    f.ego = {{4, -0.2}, 0, 8}; // lateral GPS bias deliberately gives opposite sign
    f.sensors = stripes({{4, 0.26}, 0.01, 8});
    const auto cmd = driver.step(f);
    require(driver.telemetry().cameraLane && cmd.steer < 0 &&
                std::abs(driver.telemetry().controlError - 0.26) < 1e-4 &&
                std::abs(driver.telemetry().controlHeading - 0.01) < 1e-4,
            "PID ignored lane");
    f.time += 0.05;
    f.sensors->radar = {{{6, 0}, {-8, 0}}};
    const auto emergency = driver.step(f);
    require(emergency.brake == 1 && emergency.throttle == 0 && driver.telemetry().emergency,
            "radar AEB ignored");
    f.time += 0.05;
    f.sensors->cameraOK = f.sensors->radarOK = false;
    const auto invalid = driver.step(f);
    require(invalid.brake == 1 && invalid.hazards && invalid.throttle == 0, "fail-safe");
    std::cout << "sensor_to_PID_steer_rad=" << cmd.steer << " radar_AEB=" << emergency.brake << '\n';
}
} // namespace

int main() {
    try {
        lanes();
        separateExposures();
        noise();
        objects();
        integrated();
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
