#include "adas/driver.hpp"
#include "adas/parking.hpp"
#include "adas/sensing.hpp"
#include "maneuver.hpp"
#include <algorithm>

namespace adas {
namespace {
bool valid(Vec v) {
    return std::isfinite(v.x) && std::isfinite(v.y);
}
bool valid(const Frame& f) {
    if (!f.gpsOK || !f.objectsOK || !f.mapOK || !std::isfinite(f.time) || !valid(f.ego.pos) ||
        !std::isfinite(f.ego.speed) || !std::isfinite(f.ego.yaw))
        return false;
    const auto& r = f.road;
    if (!std::isfinite(r.grade) || !std::isfinite(r.laneWidth) || r.laneWidth < 1 || !(r.limit > 0) ||
        !(r.nextLimit > 0) || std::isnan(r.lineDistance) || std::isnan(r.exitDistance) ||
        std::isnan(r.signDistance) || std::isnan(r.laneEnd) || r.merge < -1 || r.merge > 1)
        return false;
    for (const auto& o : f.objects)
        if (!valid(o.pos) || !valid(o.vel) || !valid(o.acc) || !std::isfinite(o.yaw) ||
            !(o.width > 0 && o.width < 500) || !(o.length > 0 && o.length < 500))
            return false;
    return true;
}
Command failSafe(Gear gear = Gear::Drive) {
    Command cmd;
    cmd.brake = 1;
    cmd.hazards = true;
    cmd.gear = gear;
    return cmd;
}
double speedEnvelope(double remaining, double finalSpeed, double decel, double dt) {
    // Account for one sample of travel before the next update.
    double lag = decel * dt;
    return std::max(finalSpeed,
                    std::sqrt(finalSpeed * finalSpeed + lag * lag + 2 * decel * std::max(0., remaining)) -
                        lag);
}
// Change speed at bounded jerk without overrunning a hard speed target.
// With step h in deceleration, the braking sequence b, b-h, ... has n
// positive terms. Invert its sum to avoid an acceleration discontinuity
// on reaching zero speed. A critical target bypasses this helper entirely.
double accelerationEnvelope(double v, double dt, double rate) {
    const double h = rate * dt;
    const double n = std::max(1., std::ceil(std::sqrt(0.25 + 2 * v / (dt * h)) - 0.5));
    return v / (n * dt) + (n - 1) * h / 2;
}

double incursionBrake(double v, double dt, double previous, double grade, const Config& c) {
    constexpr double rate = 64.; // m/s^3 for this simulated actuator
    const double braking =
        std::min(std::max(0., -previous) + rate * dt, accelerationEnvelope(v, dt, rate));
    return std::clamp((braking - grade) / c.maxBrake, 0., 1.);
}
} // namespace
struct Driver::State {
    double last = -inf, steer = 0, closest = 0, progressTime = 0, progressMark = -inf;
    double clearAt = -inf, brakeUntil = -inf, following = 0, lastLead = -inf;
    double fullBrakeUntil = -inf;
    bool resuming = false;
    double signAt = inf, posted = inf, upcoming = inf;
    bool located = false, stopForWalk = false;
    Maneuver move;
    Sensing fusion;
    LaneEstimate lane;
    double integral = 0, errorRate = 0, lastError = 0, laneBias = 0;
    double previousGap = inf, previousU = 0, netAccel = 0;
    bool wasCamera = false;
    bool initialized = false;
    std::optional<Parking> parking;
    Gear gear = Gear::Drive;
};
Driver::Driver(Config c) : config_(c), state_(std::make_unique<State>()) {
    config_.validate();
}
Driver::~Driver() = default;
Driver::Driver(Driver&&) noexcept = default;
Driver& Driver::operator=(Driver&&) noexcept = default;
void Driver::reset() {
    state_ = std::make_unique<State>();
    out_ = {};
    route_ = Route{};
}
bool Driver::setRoute(const std::vector<Vec>& points) {
    if (!route_.replace(points))
        return false;
    state_->located = false;
    state_->move = {};
    state_->progressMark = -inf;
    state_->signAt = inf;
    state_->posted = inf;
    state_->upcoming = inf;
    state_->following = 0;
    state_->lastLead = -inf;
    state_->netAccel = 0;
    state_->resuming = false;
    state_->fusion = {};
    state_->integral = state_->laneBias = state_->errorRate = 0;
    state_->initialized = state_->wasCamera = false;
    return true;
}
Command Driver::step(const Frame& input) {
    State& st = *state_;
    out_ = {};
    Frame measured;
    st.lane = {};
    if (input.sensors) {
        measured = input;
        if (input.gpsOK && input.objectsOK && input.mapOK && input.time > st.last)
            st.lane = st.fusion.update(measured);
        else
            measured.objectsOK = false;
    }
    const Frame& f = input.sensors ? measured : input;
    double dt = st.last == -inf ? 0.05 : f.time - st.last;
    if (dt > 0 && std::isfinite(f.time))
        st.last = f.time;
    if (!(dt > 0 && dt <= 0.5) || !valid(f) || (st.parking && !f.parkingExit)) {
        // A dropped map or malformed measurement must not seed the next valid estimate.
        st.fusion = {};
        st.initialized = st.wasCamera = false;
        st.errorRate = st.integral = st.laneBias = st.netAccel = 0;
        out_.state = "invalid-input";
        if (st.parking) {
            Frame lost = f;
            lost.gpsOK = false;
            return st.parking->step(lost);
        }
        Command hold = failSafe(st.gear);
        hold.steer = st.steer;
        return hold;
    }
    if (f.parkingExit) {
        if (!st.parking)
            st.parking.emplace(config_);
        auto cmd = st.parking->step(f);
        st.gear = cmd.gear;
        out_.done = st.parking->done();
        out_.failed = st.parking->failed();
        out_.state = out_.failed ? "park-infeasible" : out_.done ? "park-complete" : "parking";
        return cmd;
    }
    if (route_.length() == 0 || f.ego.speed < -0.1) {
        out_.state = "no-route-or-reversing";
        auto hold = failSafe();
        hold.steer = st.steer;
        return hold;
    }
    return roadStep(f, dt);
}

Command Driver::roadStep(const Frame& f, double dt) {
    const Config& c = config_;
    State& st = *state_;
    const Road& r = f.road;
    const Ego& ego = f.ego;
    const double v = std::max(0., ego.speed), now = f.time;
    Projection p =
        st.located ? route_.project(ego.pos, st.closest - 6, st.closest + 30) : route_.project(ego.pos);
    if (std::abs(p.d) > 2.2 * r.laneWidth || std::abs(wrap(ego.yaw - p.yaw)) >= pi / 2 ||
        norm(route_.at(p.s, p.d) - ego.pos) > 5) {
        out_.state = "off-route";
        auto hold = failSafe();
        hold.steer = st.steer;
        return hold;
    }
    // No measured interval at startup. Spend at most 5 ms of steering
    // travel until consecutive samples establish the real control period.
    const double steerDt = st.located ? dt : std::min(0.005, dt);
    st.located = true;
    st.closest = p.s;
    out_.progress = p.s;
    out_.lateral = p.d;
    out_.heading = wrap(ego.yaw - p.yaw);
    if (p.s > st.progressMark + 0.5) {
        st.progressMark = p.s;
        st.progressTime = now;
    }
    out_.stalled = now - st.progressTime;
    const double remaining = route_.length() - p.s;
    const double line = r.lineDistance - c.front;
    const Traffic traffic(f, c, route_, p);
    const bool signal = r.light == Light::Red || r.light == Light::Unknown ||
                        (r.light == Light::Yellow && line > v * v / (2 * c.maxBrake) + 0.2 * v);
    if (signal && !std::isfinite(line)) {
        out_.state = "missing-stop-line";
        auto hold = failSafe();
        hold.steer = st.steer;
        return hold;
    }
    if (traffic.crosswalk)
        st.stopForWalk = true;
    if ((v < 0.04 && line < 0.5 && !traffic.crosswalk) || line < -0.1 || !std::isfinite(line))
        st.stopForWalk = false;
    if (traffic.crosswalk || std::isfinite(traffic.stop) || traffic.blockedExit)
        st.clearAt = now + c.clearTime;
    bool yield = now < st.clearAt || st.stopForWalk;
    const bool atLine = line >= -0.1 && std::isfinite(line);
    bool lineStop = atLine && (signal || yield);
    out_.conflict = yield;
    auto& move = st.move;
    // A distant red phase constrains approach speed, but must not lock
    // manoeuvres that can finish before the intersection.
    const double decisionDistance = std::max(24., v * (c.signalTime + c.mergeTime) + c.front);
    move.plan(f, traffic, c, p, remaining, (lineStop && line < decisionDistance) || yield);
    out_.changing = move.active();
    const auto passing = move.active() ? PassRisk{} : traffic.opposingRisk(move.lane, f, c);
    const double bias = move.direction || lineStop || yield || now <= move.dodgeUntil ?
                        0. : passing.offset;
    out_.offset = move.offset(p.s) + bias;
    Command cmd;
    cmd.left = move.direction > 0;
    cmd.right = move.direction < 0;

    // Curvature and legal speed constraints apply to the whole speed plan.
    if (p.s + c.front >= st.signAt) {
        st.posted = st.upcoming;
        st.signAt = inf;
        st.upcoming = inf;
    }
    if (r.signDistance >= c.front && std::isfinite(r.signDistance) && std::isfinite(r.nextLimit)) {
        st.signAt = p.s + r.signDistance;
        st.upcoming = r.nextLimit;
    }
    out_.limit = std::min(st.posted, r.limit);
    double speed = std::min(c.cruise, std::max(0., out_.limit - 0.05));
    speed =
        std::min(speed, speedEnvelope(st.signAt - p.s - c.front - 1, st.upcoming - 0.12, c.comfort, dt));
    for (double ds = 0; ds <= std::min(remaining, 85.); ds += 2.) {
        double k = std::abs(route_.curvature(p.s + ds));
        if (k > 1e-5)
            speed = std::min(speed, speedEnvelope(ds, std::sqrt(c.lateral / k), c.comfort, dt));
    }
    const char* reason = "cruise";
    double stop = remaining;
    if (lineStop) {
        stop = std::min(stop, line - c.lineMargin);
        if (line < decisionDistance || line < v * v / (2 * c.comfort) + c.front)
            reason = signal ? "signal" : "yield-line";
    }
    if (yield && (!atLine || traffic.stop < line - 0.3)) {
        stop = std::min(stop, traffic.stop - 1.0);
        if (!std::isfinite(traffic.stop))
            speed = 0;
        reason = "crossing";
    }
    if (!move.active() && move.endIsNew && r.laneEnd >= 0)
        stop = std::min(stop, r.laneEnd - c.front - 1);
    if (move.phase == Maneuver::Phase::Signal) {
        reason = move.waiting ? "wait-gap" : "signal-turn";
        if (v < 0.05 && (move.waiting || now - move.signalSince < c.signalTime))
            speed = 0;
    }
    if (move.active()) {
        reason = move.phase == Maneuver::Phase::Abort ? "abort" : "shift";
        if (!move.escaping && move.phase != Maneuver::Phase::Abort)
            speed = std::min(speed, std::max(2.2, move.span / c.mergeTime));
    }
    const bool incursion = now <= move.dodgeUntil;
    bool panic = traffic.imminent;
    bool opposing = false;
    bool reserve = !lineStop && !yield && std::abs(r.grade) < 0.02 && dt >= 0.005 && dt <= 0.1;
    const Track* lead = nullptr;
    // Track the swept lane during a manoeuvre. Do not brake for the obstacle
    // being passed if the predicted body has already cleared it at that station.
    for (const auto& t : traffic.tracks) {
        if (t.s <= 0 || t.crossing())
            continue;
        if (move.clearsStatic(t, p, out_.heading, c))
            continue;
        // A fast lane change can pass through our lane between the current and
        // forecast samples. Test the lateral footprint at bumper contact too.
        const double gap = t.gap(c), closing = v - t.longitudinal;
        const double contact = ttc(gap, closing);
        const bool cutThrough = !t.overlaps(p.d, c) && (t.d - p.d) * t.lateral < 0 &&
                                contact < c.panicTime && t.overlaps(p.d, c, contact);
        const double future = move.offset(p.s + std::max(0., t.s - t.halfLength - 1.4)) + bias;
        if (!cutThrough && !t.entering(future, c) && !(t.overlaps(p.d, c) && gap < 1.2))
            continue;
        if (!lead || gap < lead->gap(c) || (gap == lead->gap(c) && t.longitudinal < lead->longitudinal))
            lead = &t;
        out_.collisionTime = std::min(out_.collisionTime, contact);
        if (incursion) {
            if (t.longitudinal < -2 && t.kind == Kind::Car)
                opposing = true;
            // Additional headway for actuator response and one sensing cycle.
            const double braking = c.maxBrake + 9.81 * std::sin(r.grade);
            const double approach = std::max(0., closing);
            if (braking <= 0 || contact <= c.panicTime ||
                gap < approach * approach / (2 * braking) + approach * (0.18 + dt) + c.gap)
                reserve = false;
        }
        if ((t.overlaps(p.d, c) || cutThrough) &&
            (gap <= 0 ||
             (contact < c.panicTime && closing > 2 && gap < closing * closing / (2 * c.comfort) + 0.5) ||
             (closing > 0 && gap < closing * closing / (2 * c.maxBrake) + 0.18 * closing)))
            panic = true;
    }
    // Keep the speed feedback for a moving lead separate from the hard
    // bounds on speed, stopping distance and the remaining route.
    double desiredFollowing = inf;
    bool regulate = false;
    bool queueStop = false;
    if (lead) {
        double gap = lead->gap(c), u = std::max(0., lead->longitudinal);
        out_.gap = gap;
        if (now - st.lastLead > 0.5 ||
            std::abs(gap - st.previousGap - (st.previousU - v) * (now - st.lastLead)) > 2.5 ||
            std::abs(u - st.previousU) > 3)
            st.following = 0;
        st.previousGap = gap;
        st.previousU = u;
        if (u > 2.2 && gap < 35 && std::abs(v - u) < 2)
            st.following += dt;
        st.lastLead = now;
        const bool queue = st.following > 4 && lead->kind == Kind::Car;
        // A vehicle holding a position across the lane boundary can mask
        // crossing traffic. Keep the direct response for that occlusion.
        const bool straddling = std::abs(lead->d - p.d) + lead->halfWidth > r.laneWidth / 2 &&
                                std::abs(lead->lateral) < 0.2;
        regulate = lead->kind == Kind::Car && !straddling && (u >= 0.35 || queue) && !move.active() &&
                   !move.direction && !lineStop && !yield;
        if (u < 0.35) {
            stop = std::min(stop, gap - (queue ? c.queueGap : c.gap));
            // The braking envelope is a ceiling, not a new cruise request.
            // Keep a small margin in a stopped queue so noisy gap readings
            // cannot alternately release and reapply the brake.
            queueStop = queue && regulate && gap <= c.queueGap + 8;
            if (queueStop && gap <= c.queueGap + 0.55 && v < 0.05)
                desiredFollowing = 0;
            if (!move.active() && !lineStop && !move.direction) {
                reason = queue ? "queue" : "obstacle";
                cmd.hazards = !queue && gap < 6 && v < 0.3;
            }
        } else {
            // Time-gap feedback plus a separate braking-distance bound.
            double desired = c.queueGap + c.headway * u;
            desiredFollowing = std::max(0., u + 0.46 * (gap - desired));
            speed = std::min(speed, speedEnvelope(gap - c.gap, u, c.comfort, dt));
            if (!lineStop && !move.active())
                reason = "follow";
        }
    } else if (now - st.lastLead < 0.35) {
        speed = std::min(speed, v);
    }
    if (stop < inf) {
        speed = std::min({speed, speedEnvelope(stop, 0, c.comfort, dt), 2 * std::max(0., stop)});
        if (stop <= 0.015)
            speed = 0;
    }

    // PID on cross-track error with heading damping and curvature feed-forward.
    // A shifted local reference is differentiable across both lane boundaries.
    auto local = [&](double s) { return route_.at(s, move.offset(s) + bias); };
    Vec a = local(p.s) - local(p.s - 1), b = local(p.s + 1) - local(p.s);
    Vec tangent = a + b;
    double refYaw = std::atan2(tangent.y, tangent.x);
    double error = p.d - out_.offset;
    double heading = wrap(ego.yaw - refYaw);
    double k = move.active() ? 2 * dot(left(a), b) / std::max(1e-4, norm(a) * norm(b) * norm(tangent))
                             : route_.curvature(p.s + 0.1 * v * c.lookTime);
    if (!move.active() && move.dodge == 0 && bias == 0 && st.lane.valid &&
        std::abs(st.lane.lateral - error) < 0.65 &&
        std::abs(wrap(st.lane.heading - heading)) < 0.18) {
        out_.cameraLane = true;
        if (st.wasCamera)
            st.laneBias += dt / (0.6 + dt) * (st.lane.lateral - error - st.laneBias);
        error = st.lane.lateral - 0.65 * st.laneBias;
        heading = st.lane.heading;
        if (std::abs(st.lane.curvature - k) < 0.02)
            k = 0.8 * k + 0.2 * st.lane.curvature;
    }
    out_.controlError = error;
    out_.controlHeading = heading;
    double rate = st.initialized && st.wasCamera == out_.cameraLane ? (error - st.lastError) / dt : 0;
    st.wasCamera = out_.cameraLane;
    if (!out_.cameraLane)
        st.laneBias = 0;
    st.initialized = true;
    st.lastError = error;
    st.errorRate += dt / (0.12 + dt) * (std::clamp(rate, -4., 4.) - st.errorRate);
    double scale = std::clamp(8.33 / std::max(2., v), 0.45, 1.15);
    if (move.active() || v < 0.15)
        st.integral = 0;
    // During a short stopping manoeuvre the yaw must change before the
    // remaining travel vanishes. Boost lateral feedback only while the front
    // corner still has room inside the selected corridor.
    double lateralGain = c.kp;
    if (incursion && move.dodge != 0 && !move.active()) {
        const double front = (p.d - move.lane) + c.front * std::sin(heading);
        const double room = std::abs(move.dodge) - std::abs(front);
        lateralGain *= 1 + 0.5 * std::clamp(room / 0.3, 0., 1.);
    }
    double proposed = std::clamp(st.integral + error * dt, -1.2, 1.2);
    double angle = std::atan(c.wheelbase * k) -
                   scale * (c.headingGain * heading + scale * (lateralGain * error + c.kd * st.errorRate) +
                            c.ki * proposed);
    if (v >= 0.15 && !move.active() && (std::abs(angle) < c.maxSteer || error * angle > 0))
        st.integral = proposed;
    angle = std::clamp(angle, -c.maxSteer, c.maxSteer);
    st.steer += std::clamp(angle - st.steer, -c.steerRate * steerDt, c.steerRate * steerDt);
    cmd.steer = st.steer;

    // After a hard stop, do not creep back toward a stationary hazard just
    // because the closing speed (and therefore the TTC risk) has fallen.
    if (now < st.brakeUntil && lead && lead->gap(c) < 5 && std::abs(lead->longitudinal) < 0.35 &&
        lead->overlaps(p.d, c))
        panic = true;
    if (panic || (incursion && !reserve))
        st.fullBrakeUntil = now + c.clearTime;
    if (panic || incursion)
        st.brakeUntil = now + c.clearTime;
    out_.emergency = now < st.brakeUntil;
    out_.done = remaining <= 0.12 && remaining >= -1 && v < 0.08;
    if (out_.done) {
        speed = 0;
        reason = "finish";
    }
    out_.target = std::max(0., std::min(speed, desiredFollowing));
    const double grade = 9.81 * std::sin(r.grade);
    double requested = (out_.target - v) / dt;
    if (regulate && !out_.emergency && !out_.done) {
        // Settle toward the time-gap target over 0.5 s. Limit the change in net
        // acceleration, then enforce the independent speed envelope immediately.
        constexpr double jerk = 4.; // m/s^3, nominal following only
        double demand = std::clamp((out_.target - v) / 0.5, -c.comfort, c.maxAccel);
        if (queueStop && (v >= 0.05 || desiredFollowing == 0)) {
            const double decel = v * v / (2 * std::max(0.02, stop - 0.25));
            const double ramp = std::sqrt(2 * jerk * v + std::pow(jerk * dt / 2, 2)) - jerk * dt / 2;
            // Below walking speed release the service brake progressively.
            // A fixed hold command is only needed after the car has stopped.
            demand = desiredFollowing == 0 ? -ramp : -std::min(decel, ramp);
        }
        const double smooth = st.netAccel + std::clamp(demand - st.netAccel, -jerk * dt, jerk * dt);
        requested = std::min(smooth, (speed - v) / dt);
    }
    // Release of an emergency hold or disappearance of a lead may
    // otherwise command full throttle in a single sample. An upper bound
    // on positive acceleration never delays braking or raises a speed cap.
    const bool lostLead = !lead && st.previousU >= 0.35 && now - st.lastLead < 1.25 &&
                          !move.active() && !move.direction;
    if (out_.emergency || lostLead)
        st.resuming = true;
    else if (requested <= 0 || regulate)
        st.resuming = false;
    if (requested > 0 && !out_.emergency && st.resuming) {
        const double taper = accelerationEnvelope(out_.target - v, dt, 4.);
        requested = std::min({requested, std::max(0., st.netAccel) + 4 * dt, taper});
    }
    const double accel = requested + grade;
    if (out_.emergency) {
        cmd.brake = 1;
        if (incursion && opposing && reserve && now > st.fullBrakeUntil && v > 1e-5)
            cmd.brake = incursionBrake(v, dt, st.netAccel, grade, c);
        reason = "aeb";
    } else if (out_.target < 0.01 && v < (queueStop ? 0.002 : 0.1))
        cmd.brake = 0.45;
    else if (accel < 0) {
        double need = stop < inf ? v * v / (2 * std::max(0.02, stop)) : 0.;
        double bound = std::max(1.45 * c.comfort, need) - 9.81 * std::sin(r.grade);
        bound = std::max(bound, 0.);
        cmd.brake = std::min({1., -accel / c.maxBrake, bound / c.maxBrake});
    } else
        cmd.throttle = std::min(1., accel / c.maxAccel);
    if (!out_.emergency && !out_.done && !move.active()) {
        const double risk = passing.deceleration;
        if (risk > 0) {
            // A close pass alone is not evidence of a lane incursion.
            // Keep rolling at a speed from which the nominal gap is enough
            // to stop with service braking. An observed threat takes priority.
            st.resuming = true;
            const double crawl = std::sqrt(2 * c.gap * c.comfort);
            const double excess = std::max(0., v - crawl);
            const double initial = risk >= c.maxBrake ? -c.maxBrake : st.netAccel;
            const double pressure = incursionBrake(excess, dt, initial, grade, c);
            const double limit = std::clamp((risk - grade) / c.maxBrake, 0., 1.);
            cmd.throttle = 0;
            cmd.brake = std::max(cmd.brake, std::min(limit, pressure));
            reason = "opposing-pass";
        }
    }
    st.netAccel = std::max(-v / dt, c.maxAccel * cmd.throttle - c.maxBrake * cmd.brake - grade);
    out_.state = reason;
    return cmd;
}
} // namespace adas
