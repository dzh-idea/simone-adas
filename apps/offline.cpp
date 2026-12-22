// Standalone deterministic plant. No SDK, server or test target is involved.
#include "adas/driver.hpp"
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
using namespace adas;
constexpr double dt = 0.05;

void require(bool condition, const char* message) {
    if (!condition)
        throw std::runtime_error(message);
}

struct Run {
    const Config& c;
    std::ostream* trace;
    const char* task;
    Driver driver;
    Frame f;
    Gear gear = Gear::Drive;
    int shifts = 0, frames = 0;
    double previous = 0, slew = 0, clearance = inf;
    Run(const Config& config, std::ostream* output, const char* name)
        : c(config), trace(output), task(name), driver(c) {}

    // An independent oriented-box overlap check at the end of each substep.
    void checkBodies(double elapsed) {
        const auto& e = f.ego;
        const Vec a = unit(e.yaw);
        for (const auto& o : f.objects) {
            Vec b = unit(o.yaw);
            Vec d = o.pos + o.vel * elapsed - e.pos - a * ((c.front - c.rear) / 2);
            double sep = -inf;
            for (Vec n : {a, left(a), b, left(b)}) {
                double ext = (c.front + c.rear) * std::abs(dot(n, a)) +
                             c.width * std::abs(dot(n, left(a))) + o.length * std::abs(dot(n, b)) +
                             o.width * std::abs(dot(n, left(b)));
                sep = std::max(sep, std::abs(dot(n, d)) - ext / 2);
            }
            clearance = std::min(clearance, sep);
            require(sep > 0, "collision in offline plant");
        }
    }

    Command advance() {
        const Command u = driver.step(f);
        const auto& t = driver.telemetry();
        auto& e = f.ego;
        if (trace)
            *trace << task << ',' << f.time << ',' << e.pos.x << ',' << e.pos.y << ',' << e.yaw << ','
                   << e.speed << ',' << t.state << ',' << t.lateral << ',' << t.gap << ','
                   << t.collisionTime << ',' << u.throttle << ',' << u.brake << ',' << u.steer << ','
                   << (u.gear == Gear::Reverse ? "R" : "D") << ',' << t.done << '\n';
        require(u.throttle >= 0 && u.throttle <= 1 && u.brake >= 0 && u.brake <= 1 &&
                    u.throttle * u.brake == 0 && std::abs(u.steer) <= c.maxSteer + 1e-7,
                "invalid command");
        slew = std::max(slew, std::abs(u.steer - previous) / dt);
        require(slew <= c.steerRate + 1e-7, "steering rate exceeded");
        previous = u.steer;
        if (u.gear != gear) {
            require(std::abs(e.speed) < 0.01 && u.brake == 1, "unsafe direction change");
            ++shifts;
            gear = u.gear;
        }
        const double h = dt / 4, sign = gear == Gear::Reverse ? -1. : 1.;
        for (int i = 1; i <= 4; ++i) {
            double v = std::abs(e.speed);
            double next = std::max(0., v + h * (c.maxAccel * u.throttle - c.maxBrake * u.brake));
            double ds = sign * (v + next) * h / 2, turn = ds * std::tan(u.steer) / c.wheelbase;
            e.pos = e.pos + unit(e.yaw + turn / 2) * ds;
            e.yaw = wrap(e.yaw + turn);
            e.speed = next * sign;
            checkBodies(i * h);
        }
        f.time = ++frames * dt;
        return u;
    }
};

void lane(Run& r) {
    std::vector<Vec> path{{0, 0}};
    double yaw = 0;
    for (int i = 0; i < 400; ++i) {
        double turn = i >= 60 && i < 220 ? 0.5 / 50. : 0.;
        path.push_back(path.back() + unit(yaw + turn / 2) * 0.5);
        yaw += turn;
    }
    Route line;
    require(line.replace(path) && r.driver.setRoute(path), "lane route");
    r.f.ego = {{0, -0.10}, 0.032, 8.33};
    r.f.road.limit = 9.5;
    double sum = 0, peak = 0, station = 0, edge = inf;
    bool done = false;
    while (r.f.time < 60 && !done) {
        const auto u = r.advance();
        const auto& e = r.f.ego;
        const auto p = line.project(e.pos, station - 2, station + 5);
        station = p.s;
        sum += p.d * p.d;
        peak = std::max(peak, std::abs(p.d));
        for (double x : {-r.c.rear, r.c.front})
            for (double y : {-r.c.width / 2, r.c.width / 2}) {
                Vec corner = e.pos + unit(e.yaw) * x + left(unit(e.yaw)) * y;
                edge = std::min(edge, 1.8 - std::abs(line.project(corner, station - 3, station + 6).d));
            }
        done = r.driver.telemetry().done && e.speed < 0.01 && u.brake > 0;
    }
    double rmse = std::sqrt(sum / r.frames);
    std::cout << "lka station_m=" << station << " rmse_m=" << rmse << " peak_m=" << peak
              << " edge_m=" << edge << " max_slew_rad_s=" << r.slew << " stopped=" << done << '\n';
    require(done && std::abs(station - line.length()) <= 0.12 && edge > 0 && peak <= 0.30 &&
                rmse <= 0.15, "incomplete lane tracking");
}

void emergency(Run& r) {
    require(r.driver.setRoute({{0, 0}, {220, 0}}), "emergency route");
    auto& f = r.f;
    f.ego.speed = 10;
    f.road.limit = 10.1;
    double first = inf, ttcAtBrake = inf, hold = 0;
    for (; f.time < 9;) {
        f.objects = {{{5 + 8 * f.time, 3.6}, {8, 0}}};
        if (f.time < 5)
            f.objects.push_back({{16, 0}, {}});
        const double time = f.time;
        const auto u = r.advance();
        const auto& t = r.driver.telemetry();
        if (t.emergency) {
            if (!std::isfinite(first)) {
                first = time;
                ttcAtBrake = t.collisionTime;
            }
            require(u.brake == 1 && !u.throttle, "AEB lost arbitration");
        }
        if (time < 5 && f.ego.speed < 0.04 && !u.throttle)
            hold += dt;
    }
    std::cout << "aeb first_s=" << first << " ttc_s=" << ttcAtBrake << " min_sep_m=" << r.clearance
              << " hold_s=" << hold << " resumed_m_s=" << f.ego.speed << '\n';
    require(first <= 0.1 && hold > 1 && !r.driver.telemetry().emergency && f.ego.speed > 4,
            "incomplete emergency stop or restart");
}

void follow(Run& r) {
    require(r.driver.setRoute({{0, 0}, {520, 0}}), "follow route");
    const double v = 20 / 3.6;
    auto& f = r.f;
    f.ego.speed = v;
    f.road.limit = 11.15;
    double maxSpeed = 0, maxGap = 0;
    while (f.time < 36) {
        f.objects.clear();
        if (f.time < 32)
            f.objects.push_back({{30 + v * f.time, 0}, {v, 0}});
        if (f.time >= 28 && f.time < 32) {
            const double gap = f.objects.front().pos.x - 2.25 - f.ego.pos.x - r.c.front;
            maxSpeed = std::max(maxSpeed, std::abs(f.ego.speed - v));
            maxGap = std::max(maxGap, std::abs(gap - (r.c.queueGap + r.c.headway * v)));
        }
        r.advance();
        require(!r.driver.telemetry().emergency, "unexpected emergency");
    }
    std::cout << "acc late_max_speed_error_m_s=" << maxSpeed << " late_max_gap_error_m=" << maxGap
              << " min_sep_m=" << r.clearance << " after_departure_m_s=" << f.ego.speed << '\n';
    require(maxSpeed < 0.45 && maxGap < 0.5 && r.clearance > 10 && f.ego.speed > v + 1,
            "incomplete following or cruise recovery");
}

void parking(Run& r) {
    auto& f = r.f;
    const bool compact = std::string(r.task) == "compact";
    const Bay goal = compact ? Bay{{0, -2.9}, 0, 5.8, 2.5} : Bay{{0, -5.9}, pi / 2, 5.6, 2.7};
    const double pitch = compact ? goal.length : goal.width;
    f.ego = {{-19, -0.03}, 0.012, 0};
    f.parkingExit = Ego{{26, 0}, 0, 0};
    for (double x : {-pitch, pitch}) {
        f.bays.push_back({{x, goal.center.y}, goal.yaw, goal.length, goal.width});
        f.objects.push_back({{x, goal.center.y}, {}, goal.yaw});
    }
    f.bays.push_back(goal);
    for (double y : {compact ? 2.8 : 3.8, compact ? -4.15 : -8.7})
        f.objects.push_back({{0, y}, {}, 0, 100., 0.05, Kind::Static});
    double dwell = 0, longest = 0, centreError = inf, yawError = inf;
    const bool align = compact && r.c.parkShiftBudget == 4;
    while (f.time < 300 && !r.driver.telemetry().done && !r.driver.telemetry().failed) {
        r.advance();
        const Vec center = f.ego.pos + unit(f.ego.yaw) * ((r.c.front - r.c.rear) / 2);
        const double dx = norm(center - goal.center);
        const double dyaw = std::abs(wrap(f.ego.yaw - goal.yaw));
        const bool inside = std::abs(center.x) + (r.c.front + r.c.rear) / 2 * std::abs(std::cos(f.ego.yaw))
                                + r.c.width / 2 * std::abs(std::sin(f.ego.yaw)) <= pitch / 2 &&
                            std::abs(center.y - goal.center.y) +
                                    (r.c.front + r.c.rear) / 2 * std::abs(std::sin(f.ego.yaw)) +
                                    r.c.width / 2 * std::abs(std::cos(f.ego.yaw)) <=
                                (compact ? goal.width : goal.length) / 2;
        if (std::abs(f.ego.speed) < 0.01 && inside && (compact || dx < 0.5) && dyaw < 0.04) {
            dwell += dt;
            if (dwell > longest) {
                longest = dwell;
                if (std::abs(f.ego.speed) < 1e-8) {
                    centreError = dx;
                    yawError = dyaw;
                }
            }
        } else
            dwell = 0;
    }
    double error = norm(f.ego.pos - f.parkingExit->pos), angle = std::abs(wrap(f.ego.yaw));
    std::cout << r.task << " shifts=" << r.shifts << " dwell_s=" << longest
              << " centre_error_m=" << centreError << " yaw_error_rad=" << yawError
              << " min_sep_m=" << r.clearance
              << " exit_error_m=" << error << " exit_yaw_rad=" << angle << '\n';
    if (align)
        require(centreError < 0.04 && yawError < 0.012, "missed centred pose");
    require(r.driver.telemetry().done && r.shifts == (align ? 4 : 2) && longest >= 10 && r.clearance > 0.08 &&
                error < 0.1 && angle < 0.04 && std::abs(f.ego.speed) < 0.01, "incomplete parking");
}
} // namespace

int application(int argc, char** argv) try {
    std::string choice = "all", config, output;
    for (int i = 1; i < argc; ++i) {
        std::string key = argv[i];
        if (key == "--help") {
            std::cout << "adas_offline [--task all|lka|aeb|acc|apa|compact] [--config FILE] [--trace NEW.csv]\n";
            return 0;
        }
        require(i + 1 < argc && argv[i + 1][0], "missing value, see --help");
        if (key == "--config")
            config = argv[++i];
        else if (key == "--trace")
            output = argv[++i];
        else if (key == "--task")
            choice = argv[++i];
        else
            throw std::invalid_argument("unknown option, see --help");
    }
    require(choice == "lka" || choice == "aeb" || choice == "acc" || choice == "apa" ||
                choice == "compact" || choice == "all",
            "unknown task, see --help");
    Config c = config.empty() ? Config{} : Config::load(config.c_str());
    std::ofstream trace;
    if (!output.empty()) {
        require(!std::filesystem::exists(std::filesystem::u8path(output)), "trace already exists, choose a new file");
        trace.exceptions(std::ios::badbit | std::ios::failbit);
        trace.open(std::filesystem::u8path(output));
        trace << std::setprecision(10)
              << "task,time_s,x_m,y_m,yaw_rad,v_m_s,mode,lateral_m,gap_m,ttc_s,throttle,brake,"
                 "steer_rad,gear,done\n";
    }
    std::cout << std::fixed << std::setprecision(6) << "OFFLINE bicycle, dt=0.05 s, no SimOne\n";
    const auto launch = [&](const char* name, void (*execute)(Run&)) {
        if (choice == "all" || choice == name) {
            Run plant(c, trace.is_open() ? &trace : nullptr, name);
            execute(plant);
        }
    };
    launch("lka", lane);
    launch("aeb", emergency);
    launch("acc", follow);
    launch("apa", parking);
    if (choice == "compact")
        launch("compact", parking);
    if (trace.is_open())
        trace.close();
    return 0;
} catch (const std::exception& e) {
    std::cerr << "offline failure: " << e.what() << '\n';
    return 1;
}
