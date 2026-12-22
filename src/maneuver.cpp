#include "maneuver.hpp"
#include <algorithm>

namespace adas {
double Maneuver::offset(double s) const {
    if (!active())
        return lane + dodge;
    double u = std::clamp((s - start) / span, 0., 1.);
    double weight = u * u * u * (10 + u * (-15 + 6 * u));
    return origin + (goal - origin) * weight;
}
bool Maneuver::clearsStatic(const Track& t, Projection p, double heading, const Config& c) const {
    if (!active() || t.kind != Kind::Static || std::abs(t.longitudinal) > 0.05 ||
        std::abs(t.lateral) > 0.05 || t.s > span + 6)
        return false;
    // Sweep a rotated rectangle in the local tangent plane. Blend observed
    // tracking residuals into the first metres instead of assuming perfect tracking.
    auto yaw = [&](double s) { return std::atan((offset(s + 0.1) - offset(s - 0.1)) / 0.2); };
    double initial = heading - yaw(p.s);
    for (double ds = 0; ds <= t.s + c.rear + t.halfLength + 1; ds += 0.15) {
        double tail = std::exp(-ds / 2.);
        double l = offset(p.s + ds) + (p.d - offset(p.s)) * tail;
        Vec dir = unit(yaw(p.s + ds) + initial * tail);
        Vec delta{t.s - ds, t.d - l};
        double x = dot(dir, delta), y = dot(left(dir), delta);
        double dx = t.halfLength * std::abs(dir.x) + t.halfWidth * std::abs(dir.y) + 0.12;
        double dy = t.halfWidth * std::abs(dir.x) + t.halfLength * std::abs(dir.y) + 0.12;
        if (x + dx >= -c.rear && x - dx <= c.front && std::abs(y) <= c.width / 2 + dy)
            return false;
    }
    return true;
}
void Maneuver::plan(const Frame& f, const Traffic& traffic, const Config& c, Projection p,
                    double remaining, bool conflict) {
    const Road& r = f.road;
    double v = f.ego.speed;
    auto legal = [&](int dir) { return dir > 0 ? r.canLeft : r.canRight; };
    auto free = [&](double dst) { return traffic.available(dst, v, c); };
    const Track* lead = traffic.ahead(lane, c);
    const bool slow = lead && lead->longitudinal >= -0.25 && lead->longitudinal < 2.1 &&
                      (lead->kind == Kind::Car || lead->kind == Kind::Static) &&
                      lead->gap(c) < std::max(45., v * 5.0);
    if (!r.merge)
        servedRequest = 0;
    const bool intent = r.merge && r.merge != servedRequest;
    endIsNew = std::isfinite(r.laneEnd) && std::abs(p.s + r.laneEnd - servedEnd) > 4;
    const bool merge = intent || (endIsNew && r.laneEnd >= 0 && r.laneEnd < std::max(65., v * 6));
    waiting = false;

    if (active()) {
        bool beforeMiddle = std::abs(p.d - lane) < std::abs(goal - lane) * 0.48;
        const bool unsafe = !free(goal);
        bool canReturn = beforeMiddle || (legal(-direction) && free(lane));
        if (phase == Phase::Shift && canReturn &&
            (unsafe || (beforeMiddle && (!legal(direction) || conflict)))) {
            // Even after crossing the lane marking, check the return corridor.
            phase = Phase::Abort;
            goal = lane;
            origin = p.d;
            start = p.s;
            span = std::max(10., 1.75 * v);
            direction = -direction;
            centeredSince = inf;
            permanent = false;
            escaping = false;
        }
        if (p.s >= start + span - 1 && std::abs(p.d - goal) < 0.22 &&
            std::abs(wrap(f.ego.yaw - p.yaw)) < 0.055 && remaining > 0) {
            centeredSince = std::min(centeredSince, f.time);
            if (f.time - centeredSince >= 0.35) {
                phase = Phase::Follow;
                lane = goal;
                if (permanent) {
                    servedRequest = r.merge;
                    if (std::isfinite(pendingEnd))
                        servedEnd = pendingEnd;
                }
                escaping = false;
                direction = 0;
            }
        } else
            centeredSince = inf;
        return;
    }
    const bool away = std::abs(lane) > 0.5;
    const bool rejoin = away && !permanent && p.s >= passedAt && free(0);
    int request = 0;
    // A vehicle intruding head-on can hit even a stationary ego. Only take a
    // lateral escape corridor if both the marking and its predicted occupancy permit it.
    if (f.time > dodgeUntil)
        dodge = 0;
    for (const auto& target : traffic.tracks) {
        // Effective TTC can grow as the ego brakes. An ongoing intrusion
        // must not release the hold just because the ego is now stationary.
        const double horizon = f.time <= dodgeUntil ? c.horizon : std::max(3., c.mergeTime);
        if (target.longitudinal >= -2 || target.s <= 0 || !target.entering(lane, c) ||
            ttc(target.gap(c), v - target.longitudinal) > horizon)
            continue;
        int escape = target.d > lane ? -1 : 1;
        if (dodge == 0 && !away && !conflict && legal(escape) && free(escape * r.laneWidth) &&
            remaining > 22 && v > 6) {
            direction = escape;
            goal = direction * r.laneWidth;
            phase = Phase::Shift;
            origin = p.d;
            start = p.s;
            span = std::max(13., 1.6 * v);
            passedAt = p.s + span + 6;
            centeredSince = inf;
            escaping = true;
            return;
        }
        // Full lateral corridor unavailable. Stop early and bias away from
        // the intrusion only within the observed free part of the current lane.
        if (dodge == 0) {
            double room = std::max(0., 0.5 * (r.laneWidth - c.width) - 0.23);
            for (const auto& side : traffic.tracks) {
                if (side.s < -6 || side.s > v * v / (2 * c.maxBrake) + c.front + 5 ||
                    (side.d - lane) * escape <= 0)
                    continue;
                room = std::min(
                    room, std::max(0., std::abs(side.d - lane) - side.halfWidth - c.width / 2 - 0.25));
            }
            dodge = escape * room;
        }
        dodgeUntil = f.time + c.clearTime;
    }
    if (f.time <= dodgeUntil) {
        phase = Phase::Follow;
        direction = 0;
        return;
    }
    if (merge)
        request = intent ? r.merge : (r.canLeft ? 1 : -1);
    else if (rejoin)
        request = lane > 0 ? -1 : 1;
    else if (slow) {
        if (away)
            request = lane > 0 ? -1 : 1;
        else if (r.canLeft && (!r.canRight || free(r.laneWidth)))
            request = 1;
        else if (r.canRight)
            request = -1;
    }
    if (!request || !legal(request) || conflict || remaining < 12) {
        phase = Phase::Follow;
        direction = 0;
        waiting = merge;
        return;
    }
    if (phase != Phase::Signal || direction != request) {
        direction = request;
        phase = Phase::Signal;
        signalSince = f.time;
    }
    goal = away ? 0 : direction * r.laneWidth;
    waiting = !free(goal);
    if (waiting || f.time - signalSince < c.signalTime)
        return;
    double room = slow ? lead->gap(c) : r.laneEnd - c.front;
    span = std::clamp(std::min(room * 1.12, std::max(16., v * c.mergeTime)), 11.5, 55.);
    // A narrow point obstruction can be cleared from rest with the front
    // overhang sweeping out first. A car-width obstacle needs more run-up.
    const bool pointObstacle = slow && lead->halfWidth <= 0.38 && lead->kind == Kind::Static && v < 0.5;
    if (remaining < span + 2 || (slow && room < (pointObstacle ? 2.75 : 5.6))) {
        waiting = true;
        return;
    }
    start = p.s;
    origin = p.d;
    permanent = merge || permanent;
    pendingEnd = endIsNew ? p.s + r.laneEnd : -inf;
    passedAt = p.s + (slow ? lead->s + lead->halfLength + c.rear + 2 : span + 3);
    phase = Phase::Shift;
    centeredSince = inf;
}
} // namespace adas
