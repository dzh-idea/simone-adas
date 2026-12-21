#include "adas/driver.hpp"
#include "adas/map_geometry.hpp"
#include <iostream>
#include <stdexcept>

using namespace adas;
using namespace adas::mapping;

namespace {
void check(bool result, const char* what) {
    if (!result)
        throw std::runtime_error(what);
}

void limits() {
    for (const auto& unitName : {"", "km/h", "kph", "kmh", "kmph"})
        check(speedLimit("  36.0  ", unitName) == 10., "kilometres per hour");
    check(speedLimit("10", "m/s") == 10., "metres per second");
    check(std::abs(speedLimit("30", "mph").value() - 13.4112) < 1e-6, "miles per hour");
    for (const auto& value : {"", "20mph", "0", "-30", "48.0foo", "1e333", "nan", "12 34"})
        check(!speedLimit(value, "km/h"), "malformed speed value");
    check(!speedLimit("30", "km/s"), "unsupported unit");
}

void parkingSlots() {
    for (double yaw : {0., 1.12, -2.2}) {
        const Vec center{18., -32.};
        const Vec x = unit(yaw) * 2.8, y = left(unit(yaw)) * 1.35;
        const Vec a = center + x + y, b = center - x + y, c = center - x - y, d = center + x - y;
        for (const auto& slot : {rectangle(a, b, c, d), rectangle(d, c, b, a),
                                 rectangle(b, c, d, a)}) {
            check(slot && norm(slot->center - center) < 1e-8 &&
                      std::abs(slot->length - 5.6) < 1e-8 && std::abs(slot->width - 2.7) < 1e-8 &&
                      std::abs(dot(unit(slot->yaw), unit(yaw))) > 0.999999,
                  "slot frame or winding");
        }
        check(!rectangle(a, b, {NAN, c.y}, d) && !rectangle(a, a, c, d) &&
                  !rectangle(a, b, c + y, d) && !rectangle(a, c, b, d),
              "non-finite or crossed bay");
    }
}

void intersections() {
    const Vec dir = unit(-0.37), pos{2, 38}, neighbor = pos + left(dir) * 3.6;
    check(onSide(pos, neighbor, dir * 2., dir, 1) && !onSide(pos, neighbor, dir, dir, -1) &&
              !onSide(pos, neighbor, dir * -1., dir, 1) && !onSide(pos, neighbor, {}, dir, 1) &&
              !onSide(pos, {inf, 0}, dir, dir, 1), "incorrect adjacent lane");
    GoverningLight lamp;
    check(lamp.result(false) == Light::None && lamp.result(true) == Light::Unknown,
          "missing signal association");
    lamp.consider(false, true, true, Light::Green);
    lamp.consider(true, true, false, Light::Red);
    check(lamp.result(true) == Light::Red, "wrong successor lamp");
    lamp.consider(true, true, false, Light::Green);
    check(lamp.result(true) == Light::Unknown, "conflicting lights were not rejected");
    Driver d;
    check(d.setRoute({{0, 0}, {90, 0}}), "road");
    Frame f;
    f.ego.speed = 5;
    f.road.light = lamp.result(true);
    auto cmd = d.step(f);
    check(!cmd.throttle && cmd.brake == 1, "unresolved signal");
    f.time += 0.05;
    f.mapOK = false;
    cmd = d.step(f);
    check(!cmd.throttle && cmd.brake == 1, "unobserved segment");
    f.time += 0.05;
    f.mapOK = true;
    f.road.light = Light::None;
    cmd = d.step(f);
    check(cmd.throttle > 0 && !cmd.brake, "map recovery");
}
} // namespace

int main() try {
    limits();
    parkingSlots();
    intersections();
    std::cout << "Map value contracts passed (no HD-map service)\n";
    return 0;
} catch (const std::exception& ex) {
    std::cerr << ex.what() << '\n';
    return 1;
}
