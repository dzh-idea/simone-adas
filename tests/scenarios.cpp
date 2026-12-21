#include "world.hpp"
#include "longitudinal.hpp"
#include <cstdlib>

namespace test {
void sign(int variant, const char* log) {
    World w(240, 60. / 3.6, variant, log);
    double where = variant ? 97 : 75, limit = (variant ? 40. : 30.) / 3.6, crossing = inf;
    while (w.t() < 40 && w.s < where + 60) {
        w.resetFrame();
        auto& r = w.f.road;
        r.limit = inf;
        if (w.s < where) {
            r.signDistance = where - w.s;
            r.nextLimit = limit;
        }
        w.advance();
        if (w.s + w.c.front >= where) {
            if (crossing == inf)
                crossing = w.f.ego.speed * 3.6;
            check(w.f.ego.speed <= limit + 1e-4, "speeding past sign");
        }
    }
    std::cout << " sign_kmh=" << crossing;
    check(w.s > where + 50 && crossing > limit * 3.6 - 2, "no crossing or excess braking");
}
void light(int id, int var, const char* log) {
    World w(260, var ? 12 : 9, var, log);
    double line = var ? 70 : 52, green = id == 20 ? 17 : 11;
    double first = inf, last = -inf, move = inf, error = inf;
    while (w.t() < 35 && w.s < line + 40) {
        w.resetFrame();
        auto& r = w.f.road;
        r.lineDistance = line - w.s;
        r.light = w.t() < green ? Light::Red : Light::Green;
        double gap = line - w.c.front - w.s;
        if (w.t() < green) {
            check(gap >= 0, "red light crossing");
            if (w.f.ego.speed < 0.03) {
                first = std::min(first, w.t());
                last = w.t();
                error = gap;
            }
        } else if (w.f.ego.speed > 0.3)
            move = std::min(move, w.t());
        w.advance();
    }
    std::cout << " line_error=" << error << " red_hold=" << last - first << " restart=" << move - green;
    check(error >= 0 && error <= 0.5 && move - green <= 5 && w.s > line + 30, "stop/restart");
    if (id == 20)
        check(last - first > 5, "red dwell");
}
void laneChange(int id, int var, const char* log) {
    bool start = id == 13 || id == 21 || id == 17;
    World w(350, start ? 0 : var ? 8 : 7, var, log);
    double settledFor = 0, passed = 0, block = var ? 52 : 44;
    bool advanced = false, waited = false;
    while (w.t() < 55 && w.s < (id == 28 ? 275 : 200)) {
        w.resetFrame();
        auto& r = w.f.road;
        r.canLeft = w.d < 1.8;
        r.canRight = !r.canLeft;
        r.limit = 9.05;
        auto cone = [&](double at, double d) { w.add(at, d, 0, 0, Kind::Static); };
        if (id == 13)
            cone((var ? 0 : w.c.front) + 1.5 * (w.c.front + w.c.rear), 0);
        if (id == 16)
            for (double y : {-1., 0., 1.}) {
                cone(block, y);
                cone(block + 50, y + 3.6);
            }
        if (id == 17)
            w.add(25 + 5. / 3.6 * w.t(), 0, 5. / 3.6);
        if (id == 26) {
            cone(block, 0);
            w.add(block + 50);
        }
        if (id == 27) {
            w.add(block);
            w.add(block + 7, 1.2);
        }
        if (id == 21 || id == 28) {
            r.merge = 1;
            double t = w.t();
            double accel = id == 28 ? (var ? 2.5 : 3.) : 0.;
            double until = std::min(4., t), v0 = id == 21 ? 8 : 9.5;
            double u = v0 + accel * until;
            double other = (id == 21 ? -12. : -24.) + v0 * t + accel * until * (t - until / 2);
            w.add(other, 3.6, u, 0, Kind::Car, t < 4 ? accel : 0);
            if (other - w.s < 7) {
                waited = true;
                check(w.d < 0.25, "cut in front of accelerating car");
                if (id == 21)
                    check(w.s < 0.1, "unsafe launch");
            } else
                advanced = true;
        }
        if (id == 29 && w.d < 1.8)
            r.laneEnd = 68 - w.s;
        if (var && id != 21 && id != 28)
            w.add(90 + 12 * w.t(), 3.6, 12);
        w.advance(-1.8, 5.4);
        if (!w.info().changing && std::abs(w.d - 3.6) < 0.22 && std::abs(w.info().heading) < 0.06)
            settledFor += w.dt;
        else
            settledFor = 0;
        if (id == 17 && w.s > 25 + 5. / 3.6 * w.t() + 6)
            passed = w.s;
        if (id == 29 && w.s > 68)
            check(w.d > 3.3, "lane ended before merge");
    }
    std::cout << " stable=" << settledFor << " signal=" << w.firstLeft
              << " return_signal=" << w.firstRight;
    check(w.s > 145 && std::isfinite(w.settled) && w.firstShift - w.firstLeft >= 0.95,
          "shift incomplete");
    if (id == 16)
        check(std::isfinite(w.firstRight) && std::abs(w.d) < 0.3, "did not rejoin");
    if (id == 17)
        check(passed > 0, "did not overtake");
    if (id == 21 || id == 28)
        check(advanced && waited && settledFor >= 10, "rear gap or stable time");
}
void cutIn(int var, const char* log) {
    World w(560, 10, var, log);
    double start = var ? 14 : 12, minimum = inf, post = 0, pre = 0;
    while (w.t() < 35) {
        w.resetFrame();
        double t = w.t(), u = std::clamp((t - start) / 3., 0., 1.);
        w.add(40 + 10 * t, 0, 10);
        // A parallel vehicle begins to drift in. It is not an in-lane lead until then.
        double x = 21 + 10 * t;
        w.add(x, 3.6 * (1 - u), 10, u > 0 && u < 1 ? -1.2 : 0);
        if (var)
            w.add(12 * t - 35, -3.6, 12);
        if (t < start)
            pre = w.s;
        if (u == 1 && post == 0)
            post = w.s;
        w.advance();
        if (t < start)
            check(w.info().gap > x - w.s, "parallel car selected");
        if (u >= 0.5)
            minimum = std::min(minimum, x - w.s - w.c.front - 2.25);
    }
    std::cout << " cut_gap=" << minimum << " pre_m=" << pre << " post_m=" << w.s - post;
    check(w.maxJerk <= 4.01 && w.emergencies == 0, "cut-in jerk or false AEB");
    check(pre >= 100 && post > 0 && w.s - post >= 100 && minimum > 10 && w.minLead > 10 &&
              w.lowest >= 10. / 3.6 && w.peak < 0.5 &&
              std::abs(w.lastLead - (w.c.queueGap + w.c.headway * 10)) < 0.35 &&
              std::abs(w.lastLead - (21 + 10 * w.t() - w.s - w.c.front - 2.25)) < 0.15,
          "cut-in regression");
}
void city(int var, const char* log) {
    World w(3680, 9, var, log, 0, true);
    int signs = 0, stops = 0;
    double line = var ? 635 : 535, limit = 30. / 3.6, previous = -1;
    bool obstaclePassed = false;
    double redSince = inf;
    while (w.t() < 900) {
        w.resetFrame();
        auto& r = w.f.road;
        r.limit = inf;
        double front = w.s + w.c.front;
        for (auto event : std::vector<std::pair<double, double>>{
                 {285, limit}, {735, 15.}, {1610, limit}, {1910, 16.}, {2940, 12.}}) {
            if (previous < event.first && front >= event.first)
                ++signs;
            if (front < event.first) {
                r.signDistance = event.first - w.s;
                r.nextLimit = event.second;
                break;
            }
            r.limit = event.second;
        }
        if (std::isfinite(r.limit))
            check(w.f.ego.speed <= r.limit + 0.01, "city speed violation");
        previous = front;
        if (line <= 3680) {
            r.lineDistance = line - w.s;
            // The signal clock starts on approach and runs independently of the driver.
            if (line - front < 90)
                redSince = std::min(redSince, w.t());
            bool red = w.t() - redSince < 18;
            r.light = red ? Light::Red : Light::Green;
            if (!red && front > line) {
                ++stops;
                redSince = inf;
                line += 1330;
            }
            check(!red || front <= line, "red at junction");
        }
        double barrier = var ? 1245 : 1255;
        if (std::abs(w.s - barrier) < 100) {
            r.canLeft = w.d < 1.8;
            r.canRight = !r.canLeft;
            w.add(barrier, 0, 0, 0, Kind::Static);
        }
        if (std::abs(w.s - barrier) < 1 && w.d > 2)
            obstaclePassed = true;
        w.advance(-1.8, std::abs(w.s - barrier) < 100 ? 5.4 : 1.8);
        if (w.info().done)
            break;
    }
    std::cout << " completion=" << w.s / 3680 << " signs=" << signs << " lights=" << stops;
    check(w.s > 3679.7 && w.info().done && w.t() <= 900 && stops == 3 && w.stops == 3 && signs == 5 &&
              obstaclePassed && w.accelPeak <= 5,
          "route/stop count/timeout");
}
} // namespace test

namespace test {
void intersection(int id, int var, const char* log) {
    World w(250, var ? 9 : 8, var, log);
    const double line = var ? 44 : 38, cross = line + 5;
    bool car = id == 18 || id == 31, queued = id == 32;
    bool seen = false, second = false;
    double parkError = inf, lastOccupied = -inf, release = inf;
    while (w.t() < 36 && w.s < line + 45) {
        w.resetFrame();
        auto& r = w.f.road;
        r.lineDistance = line - w.s;
        r.exitDistance = line + 17 - w.s;
        if (id == 31 || queued || id == 37 || id == 38)
            r.light = Light::Green;
        const double t = w.t(), gap = line - w.s - w.c.front;
        bool occupied = false;
        auto walker = [&](double x, double d, double vy, Kind k) {
            w.add(x, d, 0, vy, k);
            if (std::abs(d) < (k == Kind::Bicycle ? 2.1 : 1.55))
                occupied = true;
        };
        if (car) {
            double turn = id == 31 ? std::max(0., t - 5) : 0;
            double angled = std::min(1., turn / 1.4);
            w.add(cross + 2 + turn * angled * 2.5, -16 + 3.2 * t - 1.6 * turn * angled, 5 * angled,
                  3.2 * (1 - angled));
            occupied = t > 4 && t < 5.9;
        } else if (queued) {
            w.add(line + 19 + 6 * std::max(0., t - 11), 0, t > 11 ? 6 : 0);
            occupied = t < 11;
        } else if (id == 36) {
            const double reverse = 5.4;
            walker(cross, -5.6 + 1.45 * (t - 2 * std::max(0., t - reverse)), t < reverse ? 1.45 : -1.45,
                   Kind::Pedestrian);
            if (t > reverse && w.info().conflict)
                second = true;
        } else {
            bool bike = id == 30 || id == 34 || id == 38;
            double v = bike ? (id == 38 ? 5 : 3.2) : 1.45;
            walker(cross, v * (t - 4.65), v, bike ? Kind::Bicycle : Kind::Pedestrian);
            if (id >= 33 && id <= 35) {
                double other = id == 33 ? 1.35 : 3.1;
                walker(cross + 1.5, other * (7.25 - t), -other,
                       id == 33 ? Kind::Pedestrian : Kind::Bicycle);
            }
        }
        if (occupied) {
            check(gap >= 0, "entered conflict zone");
            lastOccupied = t;
        }
        if (w.f.ego.speed < 0.05 && gap >= 0)
            parkError = gap;
        if (parkError < inf && t > lastOccupied && lastOccupied > 0 && w.f.ego.speed > 0.3)
            release = std::min(release, t);
        w.advance();
        seen |= w.info().conflict;
    }
    std::cout << " wait_gap=" << parkError << " release_after=" << release - lastOccupied;
    check(seen && w.braking > 0 && w.lowest < 6.5 && w.s > line + 35, "yield/recovery");
    if (!car)
        check(parkError <= 0.5 && release >= lastOccupied && release - lastOccupied <= 5, "line/delay");
    if (id == 36)
        check(second, "pedestrian return");
}
} // namespace test

int application(int argc, char** argv) try {
    using namespace test;
    check(argc >= 2 && argc <= 4, "usage: scenarios ID [0|1 [trace.csv]]");
    const std::string number = argv[1];
    check(!number.empty() && number.size() <= 2 && number.find_first_not_of("0123456789") == std::string::npos,
          "invalid case number");
    check(argc < 3 || (std::string(argv[2]) == "0" || std::string(argv[2]) == "1"), "unknown variant");
    int id = std::stoi(number);
    for (int var = 0; var < 2; ++var) {
        if (argc >= 3 && std::stoi(argv[2]) != var)
            continue;
        const char* log = argc >= 4 ? argv[3] : nullptr;
        std::cout << "case=" << id << " variant=" << var;
        switch (id) {
        case 1:
        case 2:
        case 11:
            leadStop(id, var, log);
            break;
        case 4:
        case 5:
        case 6:
        case 19:
            laneKeep(id, var, log);
            break;
        case 14:
        case 15:
        case 22:
        case 23:
        case 25:
            following(id, var, log);
            break;
        case 3:
        case 12:
        case 39:
        case 40:
            incidents(id, var, log);
            break;
        case 9:
            sign(var, log);
            break;
        case 10:
        case 20:
            light(id, var, log);
            break;
        case 13:
        case 16:
        case 17:
        case 21:
        case 26:
        case 27:
        case 28:
        case 29:
            laneChange(id, var, log);
            break;
        case 18:
        case 31:
        case 32:
        case 30:
        case 33:
        case 34:
        case 35:
        case 36:
        case 37:
        case 38:
            intersection(id, var, log);
            break;
        case 24:
            cutIn(var, log);
            break;
        case 41:
            city(var, log);
            break;
        default:
            throw std::runtime_error("unknown case");
        }
    }
    return 0;
} catch (const std::exception& e) {
    std::cerr << "FAILED: " << e.what() << '\n';
    return 1;
}
