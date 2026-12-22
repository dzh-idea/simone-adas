#pragma once
#include "world.hpp"

namespace test {
void leadStop(int id, int var, const char* log) {
    const double initial = 30. / 3.6;
    World w(350, initial, var, log);
    double terminal = inf, dwell = 0;
    while (w.t() < 25) {
        w.resetFrame();
        w.f.road.limit = initial + 0.05;
        double x = var ? 68 : 60, u = 0;
        if (id == 2) {
            double elapsed = std::clamp(w.t() - 3., 0., initial / 2);
            x = (var ? 53 : 50) + initial * std::min(w.t(), 3.) + initial * elapsed - elapsed * elapsed;
            u = initial - 2 * elapsed;
        }
        if (id == 11) {
            x = 150;
            for (double y : {-1.3, 0., 1.3})
                w.add(x, y, 0, 0, Kind::Static);
        } else
            w.add(x, 0, u);
        if (var)
            w.add(w.s - 9, 0, initial);
        auto cmd = w.advance();
        if (w.f.ego.speed < 0.02 && u < 0.02) {
            dwell += w.dt;
            terminal = x - w.s - w.c.front - (id == 11 ? 0.25 : 2.25);
            if (id == 11)
                check(cmd.hazards, "no hazard lights");
        }
    }
    std::cout << " final_gap=" << terminal << " dwell=" << dwell;
    check(dwell >= 1 && terminal > 0 && terminal <= (id == 11 ? 5. : 1.) && w.braking > 0, "lead stop");
}
void laneKeep(int id, int var, const char* log) {
    const double radius = id == 4    ? 0
                          : id == 5  ? (var ? 45 : 50)
                          : id == 19 ? (var ? 32 : 39)
                                     : (var ? 85 : 150);
    const double speed = var ? 9.5 : 30. / 3.6;
    World w(330, speed, var, log, radius);
    w.f.ego.yaw += (id == 6 ? 1 : -1) * 2 * pi / 180;
    if (var) {
        w.f.ego.pos = w.m.path.at(0, -0.115);
        w.d = -0.115;
    }
    double recovery = inf, overshoot = 0;
    while (w.s < 230 && w.t() < 45) {
        w.resetFrame();
        w.f.road.limit = speed + 0.05;
        if (id == 19)
            w.add(170 - 6 * w.t(), 3.6, -6);
        // A brief frame dropout and a second lateral disturbance test the estimator.
        if (var && w.count == 150)
            w.f.ego.yaw += 0.018;
        auto cmd = w.advance();
        check(!cmd.left && !cmd.right, "solid line change");
        if (w.t() > 0.6 && std::abs(w.d) < 0.025)
            recovery = std::min(recovery, w.t());
        if (w.s < 25)
            overshoot = std::max(overshoot, (id == 6 ? -1 : 1) * w.d);
    }
    std::cout << " camera_samples=" << w.cameraFrames << " recovery=" << recovery
              << " overshoot=" << overshoot;
    check(w.s >= 230 && recovery < 5 && w.cameraFrames > 0.95 * w.count, "incomplete lane tracking");
    check(w.peak <= 0.30 && std::sqrt(w.sum2 / w.count) <= 0.15, "PID lateral target");
}
void following(int id, int var, const char* log) {
    double u = 20. / 3.6;
    World w(510, u, var, log, id == 15 ? (var ? 36 : 40) : 0);
    double x = 30, v = u, hold = 0, lateError = 0;
    bool nextLead = false, originalLead = false;
    double maxGapError = 0, gapSum = 0, speedSum = 0;
    int lateSamples = 0;
    double second = 30 + (8 - u) * (9 - (8 - u) / 1.2 + 3.5) + 4.5;
    while (w.t() < 32) {
        w.resetFrame();
        double t = w.t();
        if (id == 22)
            w.f.road.grade = t < 8 ? 0.07 : t < 16 ? -0.07 : 0.;
        if (id == 25) {
            if (t >= 12 && t < 21)
                v = std::max(0., u - 2 * (t - 12));
            if (t >= 21)
                v = std::min(u, 1.8 * (t - 21));
            if (v == 0 && w.f.ego.speed < 0.03)
                hold += w.dt;
        }
        if (id == 23) {
            double offset = std::clamp((t - 9) / 2.4, 0., 1.);
            w.add(x, offset * 3.6, v, offset > 0 && offset < 1 ? 1.5 : 0.);
            w.add(second + u * t, 0, u);
            if (t >= 9 && t < 9 + w.dt) {
                double closingTime = (second + u * t - x - 4.5) / (v - u);
                check(closingTime > 3 && closingTime < 5, "cut-out timing");
            }
        } else
            w.add(x, 0, v);
        if (id == 15)
            w.add(x - 14, 3.6, v);
        if (id == 14 || var)
            w.add(w.s - 8, 0, w.f.ego.speed);
        w.advance();
        if (id == 23 && t >= 8 && t < 9 && std::abs(w.info().gap - (x - w.s - 5.85)) < 1)
            originalLead = true;
        if (id == 23 && t >= 12 && t < 14 && std::abs(w.info().gap - (second + u * t - w.s - 5.85)) < 1)
            nextLead = true;
        if (t >= 28) {
            // Match the pre-integration observation to its lead speed, including cut-out.
            const double leadSpeed = id == 23 ? u : v;
            const double gapError = w.info().gap - (w.c.queueGap + w.c.headway * leadSpeed);
            check(std::isfinite(gapError), "lost lead during steady window");
            gapSum += gapError * gapError;
            maxGapError = std::max(maxGapError, std::abs(gapError));
            const double speedError = w.f.ego.speed - u;
            lateError = std::max(lateError, std::abs(speedError));
            speedSum += speedError * speedError;
            ++lateSamples;
        }
        if (id == 23)
            v = std::min(8., v + 0.6 * w.dt);
        x += v * w.dt;
    }
    check(lateSamples > 0, "empty steady window");
    std::cout << " gap_rmse=" << std::sqrt(gapSum / lateSamples) << " gap_peak=" << maxGapError
              << " speed_rmse=" << std::sqrt(speedSum / lateSamples);
    std::cout << " follow_error=" << lateError << " hold=" << hold << " max_lead=" << w.maxLead;
    check(w.minLead > 10 && w.peak <= 0.3 && lateError < 0.45 && w.s > 120, "unstable following");
    // Local comfort guard for these nominal fixtures only. Emergency control
    // must still be able to demand full braking without a ramp.
    check(w.emergencies == 0 && w.maxJerk <= (id == 25 ? 5.0 : 4.01), "following jerk or false AEB");
    if (id == 25)
        check(hold > 0.5 && w.stops == 1 && w.maxLead <= 50 && w.f.ego.speed > 4, "stop-go");
    else
        check(w.lowest > 10. / 3.6, "below minimum speed");
    if (id == 23)
        check(originalLead && nextLead, "missed lead handover");
}
void incidents(int id, int var, const char* log) {
    World w(260, id == 3 ? 30. / 3.6 : 10, var, log);
    double tConflict = inf, minSpeed = inf;
    while (w.t() < 26 && w.s < 125) {
        w.resetFrame();
        double t = w.t();
        w.f.road.limit = (id == 3 ? 30. / 3.6 : 10.) + 0.05;
        if (id == 3) {
            const double v = 5. / 3.6;
            w.add(25, (var ? 1 : -1) * (4 - v * t), 0, (var ? -1 : 1) * v, Kind::Pedestrian);
        } else if (id == 12) {
            w.add(40, -3.6);
            if (t >= 1)
                w.add(43, -3.5 + 1.15 * (t - 1), 0, 1.15, Kind::Pedestrian);
        } else if (id == 39) {
            w.f.road.canRight = var && w.d > -1.8;
            w.f.road.canLeft = var && !w.f.road.canRight;
            // An oncoming vehicle briefly invades then corrects, while the right side is occupied.
            double u = std::clamp((t - 1.2) / 1.5, 0., 1.) - std::clamp((t - 3.6) / 1.7, 0., 1.);
            double vy = (t >= 1.2 && t < 2.7) ? -2.2 : (t >= 3.6 && t < 5.3) ? 3.3 / 1.7 : 0;
            w.add(70 - 11 * t, 3.6 - 3.3 * u, -11, vy);
            w.add(80 - 14 * t, 5.6, -14);
            w.add(16 + 8 * t, -3.6, 8);
            w.add(15 + 4 * t, -5.5, 4, 0, Kind::Bicycle);
        } else {
            w.add(24 + 9 * t, -1.65, 9);
            if (t > 1.1)
                w.add(27 + (t - 1.1) * 1.1, -6 + (t - 1.1) * 3.6, 1.1, 3.6, Kind::Bicycle);
        }
        auto cmd = w.advance(id == 39 && var ? -5.4 : -1.8, 1.8);
        if (cmd.brake > 0.02 || cmd.right)
            tConflict = std::min(tConflict, t);
        minSpeed = std::min(minSpeed, w.f.ego.speed);
    }
    std::cout << " first_brake=" << tConflict;
    if (id == 39) {
        check(w.minGap >= 0.48 && w.aebAt <= 1.2 + 1e-6, "lost oncoming clearance or brake onset");
        check(w.accelPeak >= 7.99 && w.maxJerk <= 64.01, "oncoming pressure profile");
    }
    if (id == 40)
        check(w.minGap >= 3, "lost margin near obscured cyclist");
    check(tConflict < 5 && (minSpeed < 7.8 || (id == 39 && w.peak > 2 && w.firstRight < 3)) &&
              w.s > 100 && w.minGap > 0,
          "emergency avoidance/resume");
}
} // namespace test
