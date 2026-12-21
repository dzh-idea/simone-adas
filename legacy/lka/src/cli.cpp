#include "lka/history.hpp"
#ifdef LKA_COMPARE_ADAS
#include "adas/driver.hpp"
#endif
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>

namespace {
using namespace lka;
constexpr double pi = 3.141592653589793, wheelbase = 2.7;
constexpr double limit = 0.55, maxRate = 0.75;
constexpr double dt = 0.05;
void check(bool condition, const char* message) {
    if (!condition)
        throw std::runtime_error(message);
}
std::vector<std::string> split(const std::string& line, char separator) {
    std::istringstream in(line);
    std::vector<std::string> fields;
    std::string part;
    while (std::getline(in, part, separator))
        fields.push_back(part);
    if (!line.empty() && line.back() == separator)
        fields.emplace_back();
    return fields;
}
bool read(std::istream& in, std::string& line) {
    if (!std::getline(in, line)) {
        check(in.eof() && !in.bad(), "CSV read failed");
        return false;
    }
    check(line.size() <= 65536, "CSV record too long");
    if (!line.empty() && line.back() == '\r')
        line.pop_back();
    return true;
}
std::ifstream open(const char* path, const std::string& expected) {
    std::ifstream in(std::filesystem::u8path(path));
    if (!in)
        throw std::runtime_error(std::string("cannot open ") + path);
    std::string header;
    check(read(in, header), "missing CSV header");
    if (header.compare(0, 3, "\xef\xbb\xbf") == 0)
        header.erase(0, 3);
    check(header == expected, "unexpected CSV header, see README.md");
    return in;
}
double number(const std::string& text) {
    std::size_t used = 0;
    const double value = std::stod(text, &used);
    check(used == text.size() && std::isfinite(value), "invalid CSV number");
    return value;
}
bool flag(const std::string& text) {
    check(text == "0" || text == "1", "expected a 0/1 flag");
    return text == "1";
}
Road roadFile(const char* path) {
    auto in = open(path, "x_m,y_m");
    std::string line;
    std::vector<Point> points;
    while (read(in, line)) {
        auto v = split(line, ',');
        check(v.size() == 2 && points.size() < 8192, "invalid route row or too many points");
        points.push_back({number(v[0]), number(v[1])});
    }
    return Road(std::move(points));
}
Frame decode(const std::string& line) {
    auto v = split(line, ',');
    check(v.size() == 9, "expected nine columns");
    Frame f;
    f.time = number(v[0]);
    f.pos = {number(v[1]), number(v[2])};
    f.yaw = number(v[3]);
    f.speed = number(v[4]);
    f.baseSteer = number(v[5]);
    f.leftOpen = flag(v[6]);
    f.rightOpen = flag(v[7]);
    for (const auto& item : split(v[8], ';')) {
        auto o = split(item, ':');
        check(o.size() == 5 && f.objects.size() < 255, "invalid object row or too many objects");
        f.objects.push_back({{number(o[0]), number(o[1])}, {number(o[2]), number(o[3])}, flag(o[4])});
    }
    return f;
}

#ifdef LKA_COMPARE_ADAS
class Maintained {
    adas::Driver driver;
  public:
    explicit Maintained(const Road& road) {
        std::vector<adas::Vec> path;
        for (Point p : road.points())
            path.push_back({p.x, p.y});
        check(driver.setRoute(path), "SimOne-ADAS rejected replay road");
    }
    adas::Command step(const Frame& f) {
        adas::Frame input;
        input.time = f.time;
        input.ego = {{f.pos.x, f.pos.y}, f.yaw, f.speed};
        input.road.canLeft = f.leftOpen;
        input.road.canRight = f.rightOpen;
        for (const auto& o : f.objects) {
            adas::Object obj;
            obj.pos = {o.pos.x, o.pos.y};
            obj.vel = {o.velocity.x, o.velocity.y};
            obj.yaw = std::atan2(o.velocity.y, o.velocity.x);
            obj.kind = o.car ? adas::Kind::Car : adas::Kind::Static;
            input.objects.push_back(obj);
        }
        return driver.step(input);
    }
};
#endif

void replayFile(const char* roadPath, const char* framePath) {
    const auto road = roadFile(roadPath);
    auto input = open(framePath, "time_s,x_m,y_m,yaw_rad,speed_mps,driver_steer,left_open,right_open,objects");
    std::cout << "time_s,s_m,d_m,heading_error_rad,candidate_index,center_gap_m,used_helper,"
                 "throttle_raw,brake_raw,steer_raw,gear,lights,changing,path_points";
#ifdef LKA_COMPARE_ADAS
    Maintained current(road);
    std::cout << ",adas_throttle,adas_brake,adas_steer_right_pct,adas_gear,adas_hazards";
#endif
    std::cout << '\n';
    const auto result = replay(road, {road.points().back()}, [&](std::size_t index) -> std::optional<Frame> {
        std::string line;
        if (!read(input, line))
            return std::nullopt;
        try {
            return decode(line);
        } catch (const std::exception& e) {
            throw std::runtime_error("frame row " + std::to_string(index + 2) + ": " + e.what());
        }
    }, [&](const Frame& f, const RawCommand& c) {
        const auto p = road.project(f.pos);
        std::cout << f.time << ',' << p.s << ',' << p.d << ',' << std::remainder(f.yaw - p.yaw, 2 * pi)
                  << ',' << c.candidate << ',';
        if (c.candidate >= 0)
            std::cout << c.candidateGap;
        std::cout << ',' << c.usedHelper << ',' << c.throttle << ',' << c.brake << ',' << c.steering
                  << ',' << c.gear << ',' << c.lights << ',' << c.changing << ',' << c.targetPoints;
#ifdef LKA_COMPARE_ADAS
        const auto cmd = current.step(f);
        std::cout << ',' << cmd.throttle << ',' << cmd.brake << ',' << -cmd.steer / limit << ','
                  << (cmd.gear == adas::Gear::Drive ? 1 : 2) << ',' << cmd.hazards;
#endif
        std::cout << '\n';
    });
    std::cerr << "OFFLINE REPLAY completed=" << result.completed << " frames=" << result.frames
              << " no_target_guards=" << result.noTarget << " equal_speed_guards=" << result.equalSpeeds
              << " route_builds=" << result.routeBuilds << " lane_samples=" << result.laneSamples << '\n';
}

// Independent analytic approximation for the absent 2025 two-argument helper.
// Only the subsequent gain and mode selection belong to the historical decision logic.
double preview(const Road& road, const Frame& f, bool calibrated) {
    const auto range = [&](const Point& p) {
        return std::hypot(p.x - f.pos.x, p.y - f.pos.y);
    };
    const auto& points = road.points();
    const auto closest = std::min_element(points.begin(), points.end(), [&](const Point& a, const Point& b) {
        return range(a) < range(b);
    });
    const auto distance = std::max(3., 0.8 * f.speed);
    for (auto it = closest; it != points.end(); ++it) {
        const Point& p = *it;
        const double x = p.x - f.pos.x, y = p.y - f.pos.y;
        const double d = std::hypot(x, y);
        if (d < distance)
            continue;
        const double lateral = -x * std::sin(f.yaw) + y * std::cos(f.yaw);
        // Match the simulated bicycle geometry and invert the historical
        // output gain and SDK sign. This is a NEW, explicit model binding.
        // The comparison branch retains the original reference constants.
        if (calibrated)
            return std::clamp(-std::atan2(2 * wheelbase * lateral, d * d) / (1.5 * limit), -1., 1.);
        return std::clamp(-std::atan2(2 * 2.85 * lateral, d * d) * 36 / (7 * pi), -1., 1.);
    }
    throw std::runtime_error("missing preview point");
}
Road track(double curvature) {
    std::vector<Point> path;
    Point p{};
    double yaw = 0;
    for (int i = 0; i <= 520; ++i) {
        path.push_back(p);
        const double step = (60 <= i && i < 240) ? curvature * 0.5 : 0;
        p.x += 0.5 * std::cos(yaw + step * 0.5);
        p.y += 0.5 * std::sin(yaw + step * 0.5);
        yaw += step;
    }
    return Road(std::move(path));
}
struct Plant {
    Frame ego;
    double last = 0, squares = 0, peak = 0, rate = 0, leastMargin = laneWidth, progress = 0;
    unsigned samples = 0, departures = 0;
    bool outside = false;
    explicit Plant(double speed) {
        ego.pos.y = 0.12;
        ego.yaw = 2 * pi / 180;
        ego.speed = speed;
    }
    void prepare(std::size_t i) {
        ego.time = dt * i;
        if (i == 120)
            ego.yaw -= 2 * pi / 180;
    }
    void measure(const Road& road) {
        const auto p = road.project(ego.pos);
        progress = p.s;
        squares += p.d * p.d;
        ++samples;
        peak = std::max(peak, std::abs(p.d));
        const auto c = std::cos(ego.yaw), s = std::sin(ego.yaw);
        double margin = laneWidth;
        for (double x : {-0.9, 3.6})
            for (double y : {-0.9, 0.9}) {
                const auto d = road.project({ego.pos.x + x * c - y * s, ego.pos.y + x * s + y * c}).d;
                margin = std::min(margin, laneWidth / 2 - std::abs(d));
            }
        leastMargin = std::min(leastMargin, margin);
        if (margin < 0 && !outside)
            ++departures;
        outside = margin < 0;
    }
    void advance(double angle) {
        check(std::isfinite(angle), "non-finite steering");
        angle = std::clamp(std::clamp(angle, -limit, limit), last - maxRate * dt, last + maxRate * dt);
        rate = std::max(rate, std::abs(angle - last) / dt);
        last = angle;
        const double ds = ego.speed * dt / 4;
        for (int i = 0; i < 4; ++i) {
            ego.pos.x += ds * std::cos(ego.yaw);
            ego.pos.y += ds * std::sin(ego.yaw);
            ego.yaw += ds * std::tan(angle) / wheelbase;
        }
    }
    bool report(const char* algorithm, const char* route, double delta) const {
        const double rms = std::sqrt(squares / samples);
        const double fraction = progress / ((samples - 1) * ego.speed * dt);
        std::cout << algorithm << ',' << route << ',' << ego.speed << ',' << samples << ',' << rms << ','
                  << peak << ',' << departures << ',' << leastMargin << ',' << fraction << ',' << rate << ',';
        if (delta >= 0)
            std::cout << delta;
        const bool passed = rms <= 0.15 && peak <= 0.30 && departures == 0 &&
                            fraction >= 0.98 && rate <= maxRate + 1.e-8;
        std::cout << ',' << (passed ? "PASS" : "FAIL") << '\n';
        return passed;
    }
};
void closedLoop(bool calibrated) {
    std::cout << "controller,road,speed_mps,samples,rmse_m,peak_m,departures,min_margin_m,"
                 "progress_ratio,peak_steer_rate_rad_s,paired_rms_delta_rad,status\n";
    constexpr std::size_t steps = 320;
    unsigned archiveFailures = 0;
#ifdef LKA_COMPARE_ADAS
    unsigned adasFailures = 0;
#endif
    for (const double curvature : {0., 1. / 80, -1. / 80}) {
        const Road road = track(curvature);
        const char* label = curvature == 0 ? "straight" : curvature > 0 ? "left80" : "right80";
        for (const double speed : {5., 10., 14.}) {
            Plant historical(speed);
#ifdef LKA_COMPARE_ADAS
            Plant maintained(speed);
            Maintained shadow(road), current(road);
            double delta = 0;
#endif
            const auto result = replay(road, {road.points().front()}, [&](std::size_t i) -> std::optional<Frame> {
                if (i == steps)
                    return std::nullopt;
                historical.prepare(i);
                historical.measure(road);
                historical.ego.baseSteer = preview(road, historical.ego, calibrated);
                return historical.ego;
            }, [&](const Frame& f, const RawCommand& cmd) {
                check(cmd.usedHelper && !cmd.changing && cmd.gear == 1, "unexpected longitudinal intervention");
                const double angle = -cmd.steering * limit;
#ifdef LKA_COMPARE_ADAS
                // Compare commands on the SAME measured states, independent
                // from both trajectories used to assess closed-loop tracking.
                const auto shared = shadow.step(f);
                check(!shared.hazards, "current driver rejected shared replay state");
                delta += (shared.steer - angle) * (shared.steer - angle);
#else
                (void)f;
#endif
                historical.advance(angle);
            });
            check(result.frames == steps && result.noTarget == steps, "historical frame count mismatch");
            historical.measure(road);
            if (!historical.report(calibrated ? "archive+calibrated" : "archive+reference", label, -1))
                ++archiveFailures;
#ifdef LKA_COMPARE_ADAS
            for (std::size_t i = 0; i < steps; ++i) {
                maintained.prepare(i);
                maintained.measure(road);
                const auto cmd = current.step(maintained.ego);
                check(!cmd.hazards && cmd.gear == adas::Gear::Drive, "driver rejected synthetic road");
                maintained.advance(cmd.steer);
            }
            maintained.measure(road);
            if (!maintained.report("SimOne-ADAS", label, std::sqrt(delta / steps)))
                ++adasFailures;
#endif
        }
    }
    std::cerr << "OFFLINE constant-speed closed loop. Historical steering input is "
              << (calibrated ? "calibrated to the synthetic plant" : "a reference proxy")
              << ". Archive tracking passed " << 9 - archiveFailures << "/9.\n";
#ifdef LKA_COMPARE_ADAS
    std::cerr << "SimOne-ADAS tracking passed " << 9 - adasFailures << "/9.\n";
    check(adasFailures == 0, "SimOne-ADAS tracking criteria failed");
#endif
    check(archiveFailures == 0, "archive trajectory criteria failed");
}
} // namespace

#if defined(_WIN32)
int wmain(int argc, wchar_t** raw) {
#else
int main(int argc, char** raw) {
#endif
#ifdef LKA_USE_ARCHIVE
    std::cerr << "OFFLINE decision source = external snapshot with bounds checks.\n";
#else
    std::cerr << "OFFLINE decision source = portable behavioral model.\n";
#endif
    std::cout << std::fixed << std::setprecision(7);
    try {
        std::vector<std::string> argv;
        for (int i = 0; i < argc; ++i)
            argv.push_back(std::filesystem::path(raw[i]).u8string());
        const auto option = argc > 1 ? argv[1] : "";
        if (argc == 4 && option == "--replay")
            replayFile(argv[2].c_str(), argv[3].c_str());
        else if (option == "--closed-loop" &&
                 (argc == 2 || (argc == 3 && argv[2] == "--calibrated")))
            closedLoop(argc == 3);
        else {
            std::cerr << "OFFLINE ONLY. Usage: " << argv[0]
                      << " --replay ROAD.csv FRAMES.csv | --closed-loop [--calibrated]\n"
                      << "Use SimOne-ADAS with the licensed SDK and simulator for platform runs.\n";
            return option == "--help" && argc == 2 ? 0 : 2;
        }
        std::cout.flush();
        check(static_cast<bool>(std::cout), "output stream failed");
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "OFFLINE FAILED: " << e.what() << '\n';
        return 1;
    }
}
