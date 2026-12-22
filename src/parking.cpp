#include "adas/parking.hpp"

#include <algorithm>
#include <utility>

namespace adas {
namespace {
// Simulation tuning in metres, radians and seconds. Kinematic limits come from Config.
constexpr double spacing = 0.05;
constexpr double planMargin = 0.16;
constexpr double movingMargin = 0.08;
constexpr double stopSpeed = 0.01;
constexpr double stopDistance = 0.011;
constexpr double settle = 0.2;
constexpr double holdSeconds = 10.2;
constexpr double aisleSpeed = 2.2;
constexpr double baySpeed = 1.0;
constexpr double maxLegLength = 500;
constexpr double horizon = 1.5;

struct Box {
    Vec center, axis;
    double length, width;
    double extent(Vec u) const {
        return 0.5 * (length * std::abs(dot(axis, u)) + width * std::abs(dot(left(axis), u)));
    }
};

Box footprint(const Ego& e, const Config& c) {
    const Vec a = unit(e.yaw);
    return {e.pos + a * ((c.front - c.rear) / 2), a, c.front + c.rear, c.width};
}

bool overlaps(const Box& car, const Object& o, double t, double margin) {
    const Vec p = o.pos + o.vel * t + o.acc * (t * t / 2);
    const Vec delta = p - car.center;
    const double bound = (car.length + car.width + o.length + o.width) * 0.5 + margin;
    if (std::abs(delta.x) > bound || std::abs(delta.y) > bound)
        return false;
    const Box other{p, unit(o.yaw), o.length, o.width};
    for (Vec axis : {car.axis, left(car.axis), other.axis, left(other.axis)}) {
        if (std::abs(dot(delta, axis)) > car.extent(axis) + other.extent(axis) + margin)
            return false;
    }
    return true;
}

bool valid(Vec v) {
    return std::isfinite(v.x) && std::isfinite(v.y);
}
bool valid(const Ego& e) {
    return valid(e.pos) && std::isfinite(e.yaw) && std::isfinite(e.speed);
}

bool validInputs(const Frame& f) {
    if (!f.gpsOK || !f.mapOK || !f.objectsOK || !f.parkingExit || !valid(f.ego) ||
        !valid(*f.parkingExit) || !std::isfinite(f.time) || std::abs(f.ego.speed) > 20)
        return false;
    for (const auto& o : f.objects) {
        if (!valid(o.pos) || !valid(o.vel) || !valid(o.acc) || !std::isfinite(o.yaw) ||
            !std::isfinite(o.length) || !std::isfinite(o.width) || o.length <= 0 || o.width <= 0 ||
            norm(o.vel) > 150 || norm(o.acc) > 100)
            return false;
    }
    return true;
}

bool inside(const Box& car, const Bay& bay, double margin) {
    const Vec a = unit(bay.yaw), d = car.center - bay.center;
    return std::abs(dot(d, a)) + car.extent(a) + margin <= bay.length / 2 &&
           std::abs(dot(d, left(a))) + car.extent(left(a)) + margin <= bay.width / 2;
}
} // namespace

// Approach and return to the aisle using a cubic Hermite connection. Reject loops
// and high curvature, rather than clipping a geometrically impossible reference.
Parking::Path Parking::connect(Ego a, Ego b) const {
    const Vec d = b.pos - a.pos;
    const double length = norm(d);
    if (length < 0.4 || length > maxLegLength || dot(d, unit(a.yaw)) <= 0 || dot(d, unit(b.yaw)) <= 0)
        return {};
    const Vec m = unit(a.yaw) * length;
    const Vec q = d * 3 - m * 2 - unit(b.yaw) * length;
    const Vec r = d - m - q;
    const int steps = static_cast<int>(std::ceil(2 * length / spacing));
    Path path;
    for (int i = 0; i <= steps; ++i) {
        const double t = static_cast<double>(i) / steps;
        const Vec point = a.pos + (m + (q + r * t) * t) * t;
        const Vec dp = m + (q * 2 + r * (3 * t)) * t;
        const Vec ddp = q * 2 + r * (6 * t);
        if (dot(dp, d) <= 0)
            return {};
        const double k = dot(left(dp), ddp) / std::pow(norm(dp), 3);
        if (std::abs(std::atan(config_.wheelbase * k)) > config_.maxSteer)
            return {};
        const double s = i ? path.back().s + norm(point - path.back().pose.pos) : 0;
        path.push_back({{point, std::atan2(dp.y, dp.x)}, k, s});
    }
    return path;
}

// Exact solution for the rear axle under constant curvature, including straight segments.
Parking::Path Parking::arc(Ego start, double k, double length) {
    Path path;
    const int n = static_cast<int>(std::ceil(length / spacing));
    for (int i = 0; i <= n; ++i) {
        const double s = length * i / n;
        const double yaw = start.yaw + k * s;
        const Vec delta =
            k == 0 ? unit(start.yaw) * s : (left(unit(start.yaw)) - left(unit(yaw))) * (1 / k);
        path.push_back({{start.pos + delta, wrap(yaw)}, k, s});
    }
    return path;
}

Parking::Path Parking::reversed(const Path& path) {
    Path result(path.rbegin(), path.rend());
    for (auto& p : result)
        p.s = path.back().s - p.s;
    return result;
}

bool Parking::plan(const Frame& f) {
    const Config& c = config_;
    const Ego exit = *f.parkingExit;
    const Vec along = unit(exit.yaw), normal = left(along);
    const double minRadius = c.wheelbase / std::tan(c.maxSteer);
    if (!(minRadius > 0 && minRadius < 100 && c.width > 0 && c.front >= c.wheelbase && c.rear > 0 &&
          c.steerRate > 0 && c.maxAccel > 0 && c.maxBrake > 0))
        return false;
    auto candidates = f.bays;
    candidates.erase(std::remove_if(candidates.begin(), candidates.end(),
                                    [&](const Bay& b) {
                                        return !valid(b.center) || !std::isfinite(b.yaw) ||
                                               !std::isfinite(b.width) || !std::isfinite(b.length) ||
                                               b.length < c.front + c.rear + 0.2 ||
                                               b.width < c.width + 0.2 ||
                                               norm(b.center - f.ego.pos) > maxLegLength ||
                                               norm(b.center - exit.pos) > maxLegLength;
                                    }),
                     candidates.end());
    std::stable_sort(candidates.begin(), candidates.end(), [&](const Bay& a, const Bay& b) {
        return norm(a.center - f.ego.pos) < norm(b.center - f.ego.pos);
    });
    for (auto bay : candidates) {
        const double shift = dot(exit.pos - bay.center, normal);
        if (std::abs(shift) < c.width || std::abs(shift) > 16)
            continue;
        const double side = shift > 0 ? 1 : -1;
        const bool parallel = std::abs(dot(unit(bay.yaw), along)) > 0.9;
        if (dot(unit(bay.yaw), parallel ? along : normal * side) < 0)
            bay.yaw = wrap(bay.yaw + pi);
        const double heading = parallel ? exit.yaw : bay.yaw;
        const double bodyOffset = (c.front - c.rear) / 2;
        if (std::abs(wrap(heading - bay.yaw)) > 0.05)
            continue;

        // Construct a feasible path OUT of the bay, then traverse it backwards
        // to enter. Search alternative turning radii, stand-offs and stopping poses.
        const double back = std::min(1.2, (bay.length - c.front - c.rear) / 2 - 0.10);
        const double towardRoad = std::min(0.25, (bay.width - c.width) / 2 - 0.10);
        // Keep the centre first. In a parallel bay, a small offset towards
        // the aisle can free the front corner with less rearward displacement.
        // Use the tightest turn for that trial and demand extra static reserve.
        struct Trial {
            Vec offset;
            bool diagonal = false;
            double extraMargin = 0.;
            bool gentle = false;
        };
        const double step = std::min({0.10, back * 0.5, towardRoad});
        std::vector<Trial> poses = {{{0., 0.}}, {{2 * step, step}, true, 0.04}, {{0.3, 0.}}, {{0.6, 0.}},
                               {{back, 0.}}, {{0., towardRoad}}, {{back, towardRoad}}};
        // A centred dwell need not coincide with the change of direction.
        // Search a straight pull-up from farther back. During the turn the
        // body may overhang a painted end line, but never a physical obstacle.
        const bool align = parallel && c.parkShiftBudget > 2;
        if (c.parkShiftBudget > 2)
            poses.resize(1);
        if (align) {
            // Prefer additional clearance over a shorter correction. The
            // original static margin remains mandatory for every candidate.
            const double limit = std::min(1.5, bay.length - c.front - c.rear);
            for (double extra : {0.13, 0.10, 0.04, 0.})
                for (double distance = 0.10; distance <= limit + 1e-9; distance += 0.05) {
                    poses.push_back({{distance, 0.}, false, extra});
                    if (extra > 0.10)
                        poses.push_back({{distance, 0.}, false, extra, true});
                }
        }
        for (const Trial& trial : poses) {
            const Vec adjustment = trial.offset;
            if ((!parallel && adjustment.y != 0) || (trial.diagonal && step <= 0))
                continue;
            const double reserve = planMargin + trial.extraMargin;
            const double stagger = adjustment.x;
            Ego target{bay.center - unit(heading) * (bodyOffset + stagger) +
                           normal * (side * adjustment.y),
                       heading};
            const Ego centre{bay.center - unit(heading) * bodyOffset, heading};
            const Box parkedCar = footprint(align ? centre : target, c);
            if (!inside(parkedCar, bay, 0.08))
                continue;
            if (std::any_of(f.objects.begin(), f.objects.end(), [&](const Object& o) {
                    return norm(o.vel) < 0.1 && overlaps(parkedCar, o, 0, reserve);
                }))
                continue;
            for (double lateral : {0., 0.4, 0.8, 1.2, -0.4}) {
                for (double extra : {0.15, 0., 0.5, 1.0, 2.0}) {
                    if (trial.diagonal && extra > 0)
                        continue;
                    const double radius = minRadius + extra;
                    const double k = side / radius;
                    const double offset = std::abs(shift) + lateral - adjustment.y;
                    std::vector<Path> departure;
                    if (parallel) {
                        if (offset <= 0.15 || offset >= 2 * radius)
                            continue;
                        // A larger initial radius reduces rear-corner swing at
                        // the kerb. Subtract the extra rise of the lead arc from
                        // the two-arc connection. All joins are tangent, with a
                        // steer-rate-limited stop at each change of curvature.
                        const double leadRadius = 3 * radius;
                        const double lead = trial.gentle ? std::atan(c.rear / (2 * radius)) : 0.;
                        const double rise = (leadRadius - radius) * (1 - std::cos(lead));
                        if (offset <= rise)
                            continue;
                        const double angle = std::acos(1 - (offset - rise) / (2 * radius));
                        if (angle <= lead)
                            continue;
                        if (trial.gentle)
                            departure.push_back(arc(target, side / leadRadius, lead * leadRadius));
                        const Ego start = trial.gentle ? departure.back().back().pose : target;
                        departure.push_back(arc(start, k, (angle - lead) * radius));
                        departure.push_back(arc(departure.back().back().pose, -k, angle * radius));
                    } else {
                        const double turn = wrap(heading - exit.yaw) * side;
                        if (turn < pi / 3 || turn > 2 * pi / 3)
                            continue;
                        const double straight =
                            (offset - radius * (1 - std::cos(turn))) / std::sin(turn) + bodyOffset +
                            stagger;
                        if (straight < 0.15)
                            continue;
                        departure.push_back(arc(target, 0, straight));
                        departure.push_back(arc(departure.back().back().pose, -k, turn * radius));
                    }
                    const auto clearPath = [&](const Path& path) {
                        if (path.empty())
                            return false;
                        for (const auto& point : path) {
                            const Box car = footprint(point.pose, c);
                            for (const auto& o : f.objects)
                                if (norm(o.vel) < 0.1 && overlaps(car, o, 0, reserve))
                                    return false;
                        }
                        return true;
                    };
                    if (!std::all_of(departure.begin(), departure.end(), clearPath))
                        continue;
                    const Ego stage = departure.back().back().pose;
                    auto approach = connect(f.ego, stage);
                    auto finish = connect(stage, exit);
                    if (!clearPath(approach) || !clearPath(finish))
                        continue;

                    Path pullUp;
                    if (align && stagger > 0) {
                        pullUp = arc(target, 0., stagger);
                        if (!clearPath(pullUp))
                            continue;
                    }
                    legs_.push_back({std::move(approach), Phase::Approach, Gear::Drive});
                    for (auto it = departure.rbegin(); it != departure.rend(); ++it)
                        legs_.push_back({reversed(*it), Phase::Enter, Gear::Reverse});
                    if (!pullUp.empty()) {
                        legs_.push_back({pullUp, Phase::Enter, Gear::Drive});
                        legs_.push_back({reversed(pullUp), Phase::Depart, Gear::Reverse});
                    }
                    for (auto& path : departure)
                        legs_.push_back({std::move(path), Phase::Depart, Gear::Drive});
                    legs_.push_back({std::move(finish), Phase::Finish, Gear::Drive});
                    bay_ = bay;
                    plannedExit_ = exit;
                    phase_ = Phase::Approach;
                    return true;
                }
            }
        }
    }
    return false;
}

Parking::Sample Parking::interpolate(const Path& path, double s) {
    if (s <= 0)
        return path.front();
    if (s >= path.back().s)
        return path.back();
    const auto i =
        std::lower_bound(path.begin(), path.end(), s, [](const Sample& p, double v) { return p.s < v; });
    const auto& a = *(i - 1);
    const double u = (s - a.s) / (i->s - a.s);
    return {
        {a.pose.pos + (i->pose.pos - a.pose.pos) * u, a.pose.yaw + wrap(i->pose.yaw - a.pose.yaw) * u},
        a.curvature + u * (i->curvature - a.curvature),
        s};
}

Parking::Sample Parking::project(const Path& path, Vec pos) {
    double best = inf, station = 0;
    for (std::size_t i = 1; i < path.size(); ++i) {
        const Sample& a = path[i - 1];
        const Sample& b = path[i];
        const Vec d = b.pose.pos - a.pose.pos, p = pos - a.pose.pos;
        const double u = std::clamp(dot(p, d) / dot(d, d), 0., 1.);
        const Vec err = p - d * u;
        if (dot(err, err) < best) {
            best = dot(err, err);
            station = a.s + u * (b.s - a.s);
        }
    }
    return interpolate(path, station);
}

bool Parking::occupied(const Frame& f) const {
    // Only an approaching car may switch bays. A transient crossing still
    // goes through the swept-path stop check, never a moving route switch.
    if (phase_ != Phase::Approach || !bay_)
        return false;
    const auto dwell = std::find_if(legs_.rbegin(), legs_.rend(),
                                    [](const Leg& leg) { return leg.phase == Phase::Enter; });
    if (dwell == legs_.rend())
        return true;
    const auto body = footprint(dwell->path.back().pose, config_);
    return std::any_of(f.objects.begin(), f.objects.end(), [&](const Object& o) {
        return (o.kind == Kind::Static || o.kind == Kind::Car) && norm(o.vel) < 0.1 &&
               norm(o.acc) < 0.1 && overlaps(body, o, 0., planMargin);
    });
}

bool Parking::parked(const Ego& e) const {
    return bay_ && std::abs(e.speed) < stopSpeed && std::abs(wrap(e.yaw - bay_->yaw)) < 0.08 &&
           inside(footprint(e, config_), *bay_, 0.04) &&
           (config_.parkShiftBudget == 2 ||
            norm(footprint(e, config_).center - bay_->center) < 0.04);
}

bool Parking::clear(const Frame& f, const Path& path, double s, double speed) const {
    // Check both actual pose and swept reference. Bracket motion with a stopped
    // car and two constant speeds so a crossing can also block a gear change.
    const Box now = footprint(f.ego, config_);
    for (const auto& o : f.objects) {
        if (overlaps(now, o, 0, movingMargin))
            return false;
        const bool moving = norm(o.vel) > 0.01 || norm(o.acc) > 0.01;
        const double advance = std::max(speed, std::abs(f.ego.speed));
        const double step = std::min(0.05, 0.2 / (advance + norm(o.vel) + horizon * norm(o.acc)));
        for (double t = 0; t <= horizon; t += step) {
            const auto pose = interpolate(path, s + advance * t).pose;
            if (overlaps(footprint(pose, config_), o, t, movingMargin))
                return false;
            if (moving) {
                const auto slow = interpolate(path, s + 0.5 * advance * t).pose;
                if (overlaps(now, o, t, movingMargin) ||
                    overlaps(footprint(slow, config_), o, t, movingMargin))
                    return false;
            }
        }
    }
    return true;
}

Command Parking::step(const Frame& f) {
    Command out;
    out.gear = gear_;
    out.steer = steer_;
    const double previous = lastAccel_;
    lastAccel_ = 0; // No stale traction after a shift, interruption or emergency stop.
    out.brake = 1;
    if (done() || failed()) {
        out.hazards = failed();
        return out;
    }
    const double dt = f.time - lastTime_;
    const bool discontinuity = std::isfinite(lastTime_) && (dt <= 0 || dt > 0.25);
    if (std::isfinite(f.time) && f.time > lastTime_)
        lastTime_ = f.time;
    // The stored legs end at one particular exit. Never report success for
    // a changed mission or apply traction against the observed direction.
    const bool changed = plannedExit_ && f.parkingExit &&
                         (norm(f.parkingExit->pos - plannedExit_->pos) > 0.01 ||
                          std::abs(wrap(f.parkingExit->yaw - plannedExit_->yaw)) > 0.01);
    const double directedSpeed = gear_ == Gear::Drive ? f.ego.speed : -f.ego.speed;
    if (!validInputs(f) || discontinuity || changed || directedSpeed < -stopSpeed) {
        out.hazards = true;
        heldSince_ = stoppedSince_ = searchStart_ = inf;
        return out;
    }
    if (occupied(f)) {
        out.hazards = true;
        moving_ = false;
        if (std::abs(f.ego.speed) >= stopSpeed) {
            stoppedSince_ = inf;
            return out;
        }
        stoppedSince_ = std::min(stoppedSince_, f.time);
        if (f.time - stoppedSince_ < settle)
            return out;
        legs_.clear();
        current_ = 0;
        bay_.reset();
        phase_ = Phase::Search;
        stoppedSince_ = searchStart_ = inf;
        return out;
    }
    if (phase_ == Phase::Search && !plan(f)) {
        searchStart_ = std::min(searchStart_, f.time);
        if (f.time - searchStart_ >= config_.parkSearchWindow)
            phase_ = Phase::Infeasible;
        out.hazards = true;
        return out;
    }
    searchStart_ = inf;
    if (phase_ == Phase::Hold) {
        if (!parked(f.ego)) {
            heldSince_ = inf;
            out.hazards = true;
            return out;
        }
        heldSince_ = std::min(heldSince_, f.time);
        if (f.time - heldSince_ < holdSeconds)
            return out;
        phase_ = Phase::Depart;
    }

    const auto& leg = legs_[current_];
    const double dir = leg.gear == Gear::Reverse ? -1 : 1;
    const double speed = std::abs(f.ego.speed);
    const Sample ref = project(leg.path, f.ego.pos);
    const double remaining = leg.path.back().s - ref.s;
    const double error = dot(f.ego.pos - ref.pose.pos, left(unit(ref.pose.yaw)));
    const double heading = wrap(f.ego.yaw - ref.pose.yaw);
    const double cap = (phase_ == Phase::Approach || phase_ == Phase::Finish) ? aisleSpeed : baySpeed;

    // A newly parked car can occupy the destination long after initial planning.
    // Revalidate even the far end of the reversing corridor before shifting.
    if (leg.gear == Gear::Reverse && gear_ != Gear::Reverse) {
        for (std::size_t i = current_; i < legs_.size() && legs_[i].gear == Gear::Reverse; ++i) {
            for (const auto& p : legs_[i].path) {
                const auto car = footprint(p.pose, config_);
                for (const auto& o : f.objects) {
                    if (norm(o.vel) < 0.1 && overlaps(car, o, 0, movingMargin)) {
                        stoppedSince_ = inf;
                        out.hazards = true;
                        return out;
                    }
                }
            }
        }
    }
    if (norm(f.ego.pos - ref.pose.pos) > 0.22 || std::abs(heading) > 0.20 ||
        !clear(f, leg.path, ref.s, cap)) {
        stoppedSince_ = inf;
        out.hazards = true;
        return out;
    }
    const Config& c = config_;
    const double k = ref.curvature - error - 1.9 * dir * heading;
    const double desired = std::clamp(std::atan(c.wheelbase * k), -c.maxSteer, c.maxSteer);
    const double change = c.steerRate * (std::isfinite(dt) ? dt : 0);
    steer_ += std::clamp(desired - steer_, -change, change);
    out.steer = steer_;

    if (!moving_) {
        if (speed >= stopSpeed) {
            stoppedSince_ = inf;
            return out;
        }
        stoppedSince_ = std::min(stoppedSince_, f.time);
        if (f.time - stoppedSince_ < settle || std::abs(desired - steer_) > 0.002)
            return out;
        out.gear = gear_ = leg.gear;
        moving_ = true;
        return out; // keep brake applied through the shift
    }
    const bool centred = c.parkShiftBudget == 4;
    if (remaining <= (centred ? 0.003 : stopDistance)) {
        if (speed >= stopSpeed)
            return out;
        if (norm(f.ego.pos - leg.path.back().pose.pos) > 0.09 || std::abs(heading) > 0.04) {
            // The path has ended. Never shift or wait forever for a stopped
            // vehicle to correct its pose without a new plan.
            phase_ = Phase::Infeasible;
            out.hazards = true;
            return out;
        }
        moving_ = false;
        stoppedSince_ = f.time;
        if (++current_ == legs_.size()) {
            phase_ = Phase::Done;
        } else if (leg.phase == Phase::Enter && legs_[current_].phase == Phase::Depart) {
            if (!parked(f.ego)) {
                phase_ = Phase::Infeasible;
                out.hazards = true;
                return out;
            }
            phase_ = Phase::Hold;
            heldSince_ = f.time;
        } else {
            phase_ = legs_[current_].phase;
        }
        return out;
    }
    const bool onRight = dot(bay_->center - f.parkingExit->pos, left(unit(f.parkingExit->yaw))) < 0;
    if (leg.phase != Phase::Finish) {
        out.right = (leg.phase == Phase::Depart) != onRight;
        out.left = !out.right;
    }
    double a;
    if (centred) {
        // Blend cruising into a low-speed approach. Along a leg dx/dt is
        // -speed, so v_ref = cap*tanh(k*x/cap) has an analytic derivative.
        // Feed that derivative forward before the speed feedback term.
        constexpr double kEnd = 2.; // 1/s
        const double fraction = std::tanh(kEnd * remaining / cap);
        const double feedForward = -speed * kEnd * (1 - fraction * fraction);
        const double demand = feedForward + 4 * (cap * fraction - speed);
        const double change = 4. * dt; // nominal 4 m/s^3, only on a clear path
        a = std::clamp(demand, previous - change, previous + change);
    } else {
        const double target = std::min({cap, std::sqrt(1.4 * remaining), 1.8 * remaining});
        a = 4 * (target - speed);
    }
    a = std::clamp(a, -c.maxBrake, std::min(c.maxAccel, 1.2));
    lastAccel_ = a;
    out.throttle = std::max(0., a / c.maxAccel);
    out.brake = std::max(0., -a / c.maxBrake);
    return out;
}

} // namespace adas
