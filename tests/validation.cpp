#include "validation.hpp"
#include "world.hpp"

namespace {
using namespace test;

enum class Trial { Curve, Following, Opposing, Passing };

void exercise(const holdout::RoadInput& q, Trial type) {
    const bool opposing = type == Trial::Opposing || type == Trial::Passing;
    const bool intrusion = type == Trial::Opposing;
    const double side = q.direction;
    World w(330, q.speed, q.id % 2, nullptr, opposing ? 0. : q.radius);
    w.dt = q.dt;
    w.d = q.offset;
    w.f.ego.pos = w.m.path.at(0, q.offset);
    w.f.ego.yaw += q.yaw;
    double peakHeading = 0, heading2 = 0, recovery = inf;
    bool following = false, reacquired = false;
    while (w.s < (opposing ? 125. : 230.) && w.t() < 52) {
        const double t = w.t(), elapsed = t - q.intrusion;
        w.resetFrame();
        w.f.road.limit = q.speed + 0.05;
        if (type == Trial::Following) {
            // The first target leaves the sensor coverage. After a gap a
            // different car is observed farther down the same lane.
            if (elapsed < 4)
                w.add(28 + q.lead * t, 0, q.lead);
            if (elapsed >= 4.65)
                w.add(49 + q.lead * t, 0, q.lead);
        } else if (opposing) {
            const double u = std::clamp(elapsed / 1.5, 0., 1.) -
                             std::clamp((elapsed - 2.4) / 1.7, 0., 1.);
            const double vy = elapsed >= 0 && elapsed < 1.5 ? -2.2 :
                              elapsed >= 2.4 && elapsed < 4.1 ? 3.3 / 1.7 : 0.;
            w.add(q.advance - q.approach * t, side * (3.6 - (intrusion ? 3.3 * u : 0.)), -q.approach,
                  intrusion ? side * vy : 0.);
            w.add(q.advance + q.spacing - (q.approach + q.other) * t,
                  side * (5.4 + q.buffer), -q.approach - q.other);
            w.add(16 + q.lead * t, -side * 3.6, q.lead);
            w.add(15 + 4 * t, -side * 5.5, 4, 0, Kind::Bicycle);
        }
        const Command cmd = w.advance();
        const double yaw = wrap(w.f.ego.yaw - w.m.heading(w.s));
        peakHeading = std::max(peakHeading, std::abs(yaw));
        heading2 += yaw * yaw;
        if (w.t() > 0.6 && std::abs(w.d) < 0.025)
            recovery = std::min(recovery, w.t());
        if (std::isfinite(w.info().gap)) {
            following |= elapsed < 4;
            reacquired |= elapsed >= 4.65;
        }
        check(!cmd.left && !cmd.right, "solid lane boundary");
    }
    std::cout << " heading_peak=" << peakHeading
              << " heading_rmse=" << std::sqrt(heading2 / std::max(1, w.count));
    if (type == Trial::Passing) {
        check(w.s > 100 && w.emergencies == 0 && w.minGap > 0 && w.stops == 0,
              "false stop, AEB or failure to resume");
    } else if (opposing) {
        check(w.aebAt < 5 && w.lowest < 7.8 && w.s > 100 && w.minGap > 0, "avoidance or resume");
    } else {
        check(w.s >= 230 && recovery < 5 && w.cameraFrames > 0.95 * w.count, "incomplete tracking");
        check(w.peak <= 0.30 && std::sqrt(w.sum2 / w.count) <= 0.15, "lateral error");
        if (type == Trial::Following)
            check(following && reacquired && w.minGap > 0, "lead transition");
    }
}
template <std::size_t N>
int assess(const holdout::RoadInput (&inputs)[N]) {
    int failures = 0;
    for (const auto type : {Trial::Curve, Trial::Following, Trial::Opposing, Trial::Passing}) {
        for (const auto& q : inputs) {
            std::cout << "trial=" << q.id << " type=" << static_cast<int>(type);
            try {
                exercise(q, type);
                std::cout << "result=" << q.id << " pass=1\n";
            } catch (const std::exception& e) {
                ++failures;
                std::cout << "result=" << q.id << " pass=0 reason=" << e.what() << '\n';
            }
        }
    }
    return failures ? 1 : 0;
}

} // namespace

int main(int argc, char** argv) {
    if (argc == 1)
        return assess(holdout::roads);
    if (argc == 2 && std::string(argv[1]) == "passing")
        return assess(holdout::passing);
    if (argc == 2 && std::string(argv[1]) == "exposure")
        return assess(holdout::exposure);
    if (argc == 2 && std::string(argv[1]) == "unseen")
        return assess(holdout::unseen);
    std::cerr << "usage: road_validation [passing|exposure|unseen]\n";
    return 2;
}
