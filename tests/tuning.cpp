#include "world.hpp"
#include <array>

namespace {
using namespace test;

// Fixed speed isolates steering. Both laws share the plant, including limits.
struct Trial {
    const char* name;
    double radius, kmh, dt;
    bool noisy;
};
constexpr Trial trials[] = {{"straight", 0, 30, 0.05, false},
                            {"left50", 50, 30, 0.05, false},
                            {"straight_noise", 0, 36, 0.08, true},
                            {"right50_noise", 50, 36, 0.08, true}};

// Analytical proxy only, not the missing contest UtilDriver implementation.
// See docs/tuning.md for provenance, normalization and calibration assumptions.
double proxy(const Map& m, const Ego& e, const Config& c, double previous, double dt) {
    auto sq = [&](Vec pt) {
        const auto d = pt - e.pos;
        return dot(d, d);
    };
    auto target =
        std::min_element(m.samples.begin(), m.samples.end(), [&](Vec a, Vec b) { return sq(a) < sq(b); });
    const double ahead = std::max(3., 0.8 * e.speed);
    while (target + 1 != m.samples.end() && sq(*target) < ahead * ahead)
        ++target;
    const double dy = dot(*target - e.pos, left(unit(e.yaw)));
    const double angle = std::atan2(2 * 2.85 * dy, sq(*target));
    const double demand = c.maxSteer * std::clamp(1.5 * 36 / (7 * pi) * angle, -1., 1.);
    return previous + std::clamp(demand - previous, -c.steerRate * dt, c.steerRate * dt);
}

Sensors observe(const Map& m, const Frame& f, double s, double yawRate, bool noisy) {
    const auto& e = f.ego;
    const Vec x = unit(e.yaw);
    const double t = f.time;
    Sensors sensor;
    sensor.speed = e.speed + (noisy ? 0.08 * std::sin(5 * t) : 0);
    sensor.yawRate = yawRate + (noisy ? 0.003 * std::cos(7 * t) : 0);
    sensor.cameraOK = !noisy || t < 7.84 || t >= 8.32;
    if (!sensor.cameraOK)
        return sensor;
    for (int i = -1; i <= 11; ++i) {
        const double noise = noisy ? 0.024 * std::sin(3.2 * t + i * 1.57) + 0.02 * std::sin(1.7 * t) : 0;
        auto body = [&](double d) {
            Vec delta = m.path.at(s + i, d + noise) - e.pos;
            return Vec{dot(delta, x), dot(delta, left(x))};
        };
        sensor.leftLine.push_back(body(1.8));
        sensor.rightLine.push_back(body(-1.8));
    }
    return sensor;
}

struct Metrics {
    double rms = 0, peak = 0, edge = inf, angle = 0, rate = 0;
    double recovery[2] = {inf, inf};
    int fused = 0;
    void steering(double cmd, double previous, double dt, const Config& c) {
        check(std::isfinite(cmd), "non-finite steering");
        angle = std::max(angle, std::abs(cmd));
        rate = std::max(rate, std::abs(cmd - previous) / dt);
        check(angle <= c.maxSteer + 1e-8 && rate <= c.steerRate + 1e-8, "steering limits");
    }
};

Metrics drive(const Trial& tr, const Config& c, bool useProxy) {
    Map m(300, tr.radius, tr.noisy ? 1 : 0);
    if (tr.noisy && tr.radius > 0) {
        for (auto& p : m.samples)
            p.y = -p.y;
        check(m.path.replace(m.samples), "mirrored route");
    }
    Driver driver(c);
    check(driver.setRoute(m.samples), "route");
    Frame f;
    Ego& e = f.ego;
    const double side = tr.noisy ? -1 : 1;
    const double kick = 2 * pi / 180 * side;
    e = {m.path.at(0, 0.12 * side), m.heading(0) + kick, tr.kmh / 3.6};
    Metrics out;
    const int n = static_cast<int>(std::lround(24 / tr.dt));
    const int second = static_cast<int>(std::lround(8 / tr.dt));
    int firstGood = -1;
    bool predicted = false, fallback = false, reacquired = false;
    double previous = 0, s = 0;
    for (int i = 0; i <= n; ++i) {
        f.time = i * tr.dt;
        if (i == second) {
            e.yaw = wrap(e.yaw - kick);
            firstGood = -1;
        }
        const auto p = m.path.project(e.pos, s - 2, s + 5);
        s = p.s;
        out.rms += p.d * p.d;
        out.peak = std::max(out.peak, std::abs(p.d));
        for (double x : {-c.rear, c.front})
            for (double y : {-c.width / 2, c.width / 2}) {
                const auto corner = e.pos + unit(e.yaw) * x + left(unit(e.yaw)) * y;
                out.edge = std::min(out.edge, 1.8 - std::abs(m.path.project(corner, s - 3, s + 6).d));
            }
        // Time to enter a band and stay in it for at least one second.
        const int event = i >= second ? 1 : 0;
        if (std::abs(p.d) <= 0.05 && std::abs(wrap(e.yaw - m.heading(s))) <= pi / 180) {
            if (firstGood < 0)
                firstGood = i;
            if ((i - firstGood) * tr.dt >= 1.0 && out.recovery[event] == inf)
                out.recovery[event] = (firstGood - event * second) * tr.dt;
        } else
            firstGood = -1;
        if (i == n)
            break;

        auto& sensor =
            f.sensors.emplace(observe(m, f, s, e.speed * std::tan(previous) / c.wheelbase, tr.noisy));
        double steer;
        if (useProxy) {
            Ego sensed = e;
            sensed.speed = sensor.speed;
            steer = proxy(m, sensed, c, previous, tr.dt);
        } else {
            const auto cmd = driver.step(f);
            check(!cmd.hazards && !driver.telemetry().changing, "unexpected control mode");
            steer = cmd.steer;
            const bool lane = driver.telemetry().cameraLane;
            if (lane)
                ++out.fused;
            if (lane && !sensor.cameraOK)
                predicted = true;
            if (!lane && !sensor.cameraOK && predicted)
                fallback = true;
            if (lane && sensor.cameraOK && fallback)
                reacquired = true;
        }
        out.steering(steer, previous, tr.dt, c);
        previous = steer;
        const double dl = e.speed * tr.dt / 4;
        const double dyaw = dl * std::tan(steer) / c.wheelbase;
        for (int sub = 0; sub < 4; ++sub) {
            e.pos = e.pos + unit(e.yaw + 0.5 * dyaw) * dl;
            e.yaw = wrap(e.yaw + dyaw);
        }
    }
    out.rms = std::sqrt(out.rms / (n + 1));
    check(s > 0.98 * 24 * e.speed && std::isfinite(out.rms), "invalid trajectory");
    if (!useProxy) {
        check(out.fused > 0.95 * n && (!tr.noisy || reacquired), "prediction / fallback / reacquisition");
        check(out.rms <= 0.15 && out.peak <= 0.30 && out.edge >= 0, "tracking envelope");
        check(out.recovery[0] <= 4 && out.recovery[1] <= 4, "disturbance recovery");
    }
    return out;
}

void report(const Trial& tr, const char* label, const Metrics& m) {
    std::cout << tr.name << ' ' << label << " rms=" << m.rms << " peak=" << m.peak << " edge=" << m.edge
              << " angle=" << m.angle << " rate=" << m.rate << " recovery=" << m.recovery[0] << ','
              << m.recovery[1] << " fused=" << m.fused << '\n';
}

// Separate static-input test; not part of the measured driving performance.
void saturation(const Config& c) {
    Driver driver(c);
    check(driver.setRoute({{0, 0}, {250, 0}}), "saturation route");
    Frame f;
    f.ego = {{10, 0}, 1, 8.33};
    Metrics limits;
    double last = 0;
    int tick = 0;
    for (double yaw : {1., -1., 0.}) {
        f.ego.yaw = yaw;
        for (int i = 0; i < 40; ++i) {
            f.time = tick++ * 0.05;
            const double cmd = driver.step(f).steer;
            limits.steering(cmd, last, 0.05, c);
            last = cmd;
        }
        check(std::abs(last + yaw * c.maxSteer) < 1e-8, "saturation or release");
    }
    check(std::abs(limits.rate - c.steerRate) < 1e-8, "rate limit not exercised");
    std::cout << "saturation angle=" << limits.angle << " rate=" << limits.rate << " final=" << last
              << '\n';
}

void sweep() {
    const Config base;
    for (auto& tr : trials) {
        report(tr, "proxy", drive(tr, base, true));
        report(tr, "pid", drive(tr, base, false));
    }
    saturation(base);
    constexpr double scale[] = {0.8, 1., 1.2};
    double minWorst = inf, maxWorst = 0, peak = 0, edge = inf, longest = 0;
    std::array<double, 3> lower{}, upper{};
    int passed = 0;
    for (double p : scale)
        for (double i : scale)
            for (double d : scale) {
                Config c = base;
                c.kp *= p;
                c.ki *= i;
                c.kd *= d;
                double worst = 0;
                std::cout << "kp=" << c.kp << " ki=" << c.ki << " kd=" << c.kd;
                for (auto& tr : trials) {
                    const auto m = drive(tr, c, false);
                    worst = std::max(worst, m.rms);
                    peak = std::max(peak, m.peak);
                    edge = std::min(edge, m.edge);
                    longest = std::max({longest, m.recovery[0], m.recovery[1]});
                    ++passed;
                }
                // Change one gain at a time with both other gains held at nominal.
                if (i == 1 && d == 1 && p != 1)
                    (p < 1 ? lower : upper)[0] = worst;
                if (p == 1 && d == 1 && i != 1)
                    (i < 1 ? lower : upper)[1] = worst;
                if (p == 1 && i == 1 && d != 1)
                    (d < 1 ? lower : upper)[2] = worst;
                minWorst = std::min(minWorst, worst);
                maxWorst = std::max(maxWorst, worst);
                std::cout << " worst_rms=" << worst << '\n';
            }
    for (std::size_t j = 0; j < lower.size(); ++j)
        check(std::abs(lower[j] - upper[j]) > 1e-6, "no sensitivity to PID gain " + std::to_string(j));
    std::cout << "sweep passed=" << passed << " worst_rms_range=" << minWorst << ',' << maxWorst
              << " peak=" << peak << " min_edge=" << edge << " longest_recovery=" << longest << '\n';
}
} // namespace

int main() {
    try {
        std::cout << std::fixed << std::setprecision(6);
        sweep();
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "PID sweep failed: " << ex.what() << '\n';
        return 1;
    }
}
