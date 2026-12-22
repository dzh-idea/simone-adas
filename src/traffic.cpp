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
// Look for a second oncoming vehicle about to pass the first with very
// little lateral separation. If no legal escape lane is available, reserve
// enough distance to brake before a possible side-swipe drives one inward.
// Evaluate the closest exposure on each side to keep the scan linear.
PassRisk Traffic::opposingRisk(double lane, const Frame& f, const Config& c) const {
    const double v = std::max(0., f.ego.speed);
    const Road& r = f.road;
    PassRisk risk;
    bool left = false, right = false;
    for (int side : {-1, 1}) {
        const Track* nearCar = nullptr;
        for (const auto& a : tracks) {
            const double offset = (a.d - lane) * side;
            if (a.kind != Kind::Car || a.longitudinal >= -2 || a.s <= 0 ||
                offset < r.laneWidth / 2 || offset > 1.5 * r.laneWidth ||
                a.gap(c) > (v - a.longitudinal) * c.horizon)
                continue;
            if (!nearCar || a.gap(c) < nearCar->gap(c) ||
                (a.gap(c) == nearCar->gap(c) && a.longitudinal < nearCar->longitudinal))
                nearCar = &a;
        }
        // A lane which only becomes free because of the current braking
        // is not a usable escape at the speed we would resume.
        const double resume = std::min({c.cruise, r.limit, v + c.maxAccel * c.mergeTime});
        const double escape = lane - side * r.laneWidth;
        if (!nearCar || ((side > 0 ? r.canRight : r.canLeft) &&
                         available(escape, v, c) && available(escape, resume, c)))
            continue;
        const auto& a = *nearCar;
        for (const auto& b : tracks) {
            if (b.kind != Kind::Car || b.longitudinal >= a.longitudinal ||
                b.s < a.s || (b.d - a.d) * side <= 0)
                continue;
            const double separation = b.s - a.s - a.halfLength - b.halfLength;
            const double time = std::max(0., separation / (a.longitudinal - b.longitudinal));
            // The front bumpers can already have met while the two
            // vehicles still overlap longitudinally. Wait for both tails.
            if (time > c.mergeTime ||
                a.s + a.halfLength + c.rear <= (v - a.longitudinal) * time)
                continue;
            // A narrow gap alone misses a straddling vehicle on a wide
            // lane. Check whether its inner side enters the lane of the
            // slower car at the start of longitudinal overlap.
            const double inside = side * (b.d - lane + time * b.lateral) - b.halfWidth;
            const double lateral = std::abs(b.d - a.d + time * (b.lateral - a.lateral));
            if (inside >= 1.5 * r.laneWidth && lateral >= a.halfWidth + b.halfWidth + c.gap)
                continue;
            // An oncoming car continues advancing during the stop. Leave a
            // lane-width recovery interval under a triangular lateral speed
            // profile, with observation and clearance delays.
            const double recovery = 2 * std::sqrt(r.laneWidth / c.lateral) + c.lookTime + c.clearTime;
            const double usable = a.gap(c) + a.longitudinal * recovery - c.gap;
            const double need = usable <= 0 || v < 0.05 ? c.maxBrake :
                                v * (0.5 * v - a.longitudinal) / usable;
            risk.deceleration = std::max(risk.deceleration, std::min(c.maxBrake, need));
            left |= side > 0;
            right |= side < 0;
        }
    }
    if (left == right)
        return risk;

    // Some steering travel is needed before a stop. Use the middle of
    // the in-lane strip away from the threat, only if the full strip
    // stays clear of neighbouring bodies over the prediction interval.
    const int away = left ? -1 : 1;
    const double room = std::max(0., 0.5 * (r.laneWidth - c.width) - 0.23);
    const double travel = v * c.mergeTime + c.front;
    for (const auto& other : tracks) {
        const double end = other.s + other.longitudinal * c.mergeTime;
        if (std::min(other.s, end) - other.halfLength > travel ||
            std::max(other.s, end) + other.halfLength < -c.rear)
            continue;
        const double start = away * (other.d - lane);
        const double finish = start + away * other.lateral * c.mergeTime;
        if (std::max(start, finish) <= 0)
            continue;
        const double clearance = std::min(start, finish) - other.halfWidth - c.width / 2;
        if (clearance < room + 0.25)
            return risk;
    }
    risk.offset = away * room / 2;
    return risk;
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
