#include "traffic.hpp"
#include <algorithm>

namespace adas {
double ttc(double gap, double closing) {
    if (gap <= 0)
        return 0;
    return closing > 1e-4 ? gap / closing : inf;
}
bool Track::crossing() const {
    return std::abs(lateral) > 0.2 && (kind == Kind::Pedestrian || kind == Kind::Bicycle ||
                                       std::abs(lateral) > 0.5 * std::abs(longitudinal));
}
bool Track::overlaps(double lane, const Config& c, double t) const {
    return std::abs(d + lateral * t - lane) < halfWidth + c.width / 2 + 0.16;
}
bool Track::entering(double lane, const Config& c) const {
    return overlaps(lane, c) || ((d - lane) * lateral < 0 && overlaps(lane, c, 1.6));
}

Traffic::Traffic(const Frame& f, const Config& c, const Route& route, Projection ego) {
    const double v = std::max(0., f.ego.speed);
    const Road& r = f.road;
    blockedExit = r.blockedExit;
    for (const Object& o : f.objects) {
        Projection a = route.project(o.pos, ego.s - 75, ego.s + 160);
        Vec tangent = unit(a.yaw);
        double cs = std::abs(std::cos(a.yaw - o.yaw)), sn = std::abs(std::sin(a.yaw - o.yaw));
        Track t{a.s - ego.s,
                a.d,
                dot(o.vel, tangent),
                dot(o.vel, left(tangent)),
                std::clamp(dot(o.acc, tangent), -6., 5.),
                (cs * o.length + sn * o.width) / 2,
                (sn * o.length + cs * o.width) / 2,
                o.kind};
        if (t.s > 155 || t.s < -70)
            continue;
        tracks.push_back(t);
        if (t.s + t.halfLength < -c.rear)
            continue;
        const double gap = t.gap(c);
        // Use the measured heading for immediate footprint checks. During a
        // tight departure, the front bumper is not parallel to the lane.
        const Vec body = unit(f.ego.yaw), delta = o.pos - f.ego.pos;
        const double cosB = std::abs(std::cos(o.yaw - f.ego.yaw));
        const double sinB = std::abs(std::sin(o.yaw - f.ego.yaw));
        double along = dot(delta, body);
        double half = (cosB * o.length + sinB * o.width) / 2;
        if (along + half >= -c.rear && along - half <= c.front &&
            std::abs(dot(delta, left(body))) < 0.5 * (c.width + cosB * o.width + sinB * o.length) + 0.08)
            imminent = true;
        if (t.s >= r.exitDistance && gap < r.exitDistance + 2 && std::abs(t.longitudinal) < 1 &&
            t.overlaps(ego.d, c))
            blockedExit = true;
        const bool inJunction = r.lineDistance >= c.front - 0.1 && t.s >= r.lineDistance - 1 &&
                                t.s <= r.lineDistance + 15 && r.lineDistance < v * c.horizon + 12;
        const bool vulnerable = t.kind == Kind::Pedestrian || t.kind == Kind::Bicycle;
        if (inJunction && std::abs(t.d - ego.d) < r.laneWidth / 2 + t.halfWidth) {
            if (vulnerable)
                crosswalk = true;
            // Occupancy remains observable even when braking changes ego ETA.
            else if (t.crossing())
                stop = std::min(stop, std::max(0., gap));
        }
        if (!t.crossing())
            continue;

        // Intersect the lateral occupancy interval with longitudinal reachability.
        const double radius = t.halfWidth + c.width / 2 + 0.45;
        double enter = (ego.d - radius - t.d) / t.lateral, leave = (ego.d + radius - t.d) / t.lateral;
        if (enter > leave)
            std::swap(enter, leave);
        if (leave < 0 || enter > c.horizon)
            continue;
        enter = std::max(0., enter);
        leave = std::min(c.horizon, leave);
        // Even a green signal cannot release the car across an occupied crosswalk.
        if (vulnerable && inJunction)
            crosswalk = true;
        const double closing = v - t.longitudinal;
        const double x0 = gap - closing * enter, x1 = gap - closing * leave;
        if (std::min(x0, x1) > 3 + 0.85 * v ||
            std::max(x0, x1) < -c.front - c.rear - 2 * t.halfLength - 1)
            continue;
        double aheadAtEntry = gap + std::min(enter * t.longitudinal, 0.);
        stop = std::min(stop, std::max(0., aheadAtEntry));
        if (enter < 1.0 && gap > 0 && gap < v * v / (2 * c.maxBrake) + v * 0.25)
            imminent = true;
    }
}
const Track* Traffic::ahead(double lane, const Config& c) const {
    const Track* lead = nullptr;
    for (const auto& t : tracks) {
        if (t.s <= 0 || t.crossing() || !t.entering(lane, c))
            continue;
        if (!lead || t.gap(c) < lead->gap(c) ||
            (t.gap(c) == lead->gap(c) && t.longitudinal < lead->longitudinal))
            lead = &t;
    }
    return lead;
}
bool Traffic::available(double lane, double speed, const Config& c) const {
    for (const auto& t : tracks) {
        for (double time = 0; time <= c.mergeTime + 0.25; time += 0.2) {
            if (!t.overlaps(lane, c, time))
                continue;
            double ahead = t.s + (t.longitudinal - speed) * time + 0.5 * t.accel * time * time;
            double front = c.front + t.halfLength + std::max(3., speed * 0.75);
            double rear = c.rear + t.halfLength + std::max(1.8, 0.9 * t.longitudinal);
            if (ahead >= -rear && ahead <= front)
                return false;
        }
    }
    return true;
}
} // namespace adas
