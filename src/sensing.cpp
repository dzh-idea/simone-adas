#include "adas/sensing.hpp"

#include <algorithm>
#include <tuple>

namespace adas {
namespace {
constexpr double maxAge = 0.15;    // s, camera and radar
constexpr double maxImuAge = 0.10; // s
constexpr double maxPrediction = 0.30;
constexpr double lineResidual = 0.18; // m
constexpr double filterTime = 0.12;   // s

bool finite(Vec p) {
    return std::isfinite(p.x) && std::isfinite(p.y);
}

struct Polynomial {
    double a, b, c;
    double y(double x) const { return a + x * (b + x * c); }
    double slope(double x) const { return b + 2 * c * x; }
};

// Score triples of evenly spaced order statistics. This makes the fit
// deterministic and independent of the order in which the sensor sends points.
std::optional<Polynomial> fit(const std::vector<Vec>& observations) {
    std::vector<Vec> points;
    for (Vec p : observations)
        if (finite(p) && p.x >= -4 && p.x <= 20 && std::abs(p.y) < 14)
            points.push_back(p);
    std::sort(points.begin(), points.end(),
              [](Vec a, Vec b) { return std::tie(a.x, a.y) < std::tie(b.x, b.y); });
    if (points.size() < 2 || points.front().x > 6 || points.back().x - points.front().x < 3)
        return {};
    if (points.size() == 2) {
        const Vec d = points[1] - points[0];
        return Polynomial{points[0].y - d.y / d.x * points[0].x, d.y / d.x, 0};
    }
    const auto n = std::min<std::size_t>(9, points.size());
    auto sample = [&](std::size_t i) { return points[i * (points.size() - 1) / (n - 1)]; };
    Polynomial seed{};
    double best = inf;
    for (std::size_t i = 0; i + 2 < n; ++i) {
        for (std::size_t j = i + 1; j + 1 < n; ++j) {
            for (std::size_t k = j + 1; k < n; ++k) {
                const Vec p = sample(i), q = sample(j), r = sample(k);
                if (q.x - p.x < 0.25 || r.x - q.x < 0.25 || r.x - p.x < 3)
                    continue;
                const double pq = (q.y - p.y) / (q.x - p.x);
                const double c = ((r.y - q.y) / (r.x - q.x) - pq) / (r.x - p.x);
                const double b = pq - c * (p.x + q.x);
                const Polynomial poly{p.y - (b + c * p.x) * p.x, b, c};
                double cost = 0;
                for (Vec pt : points) {
                    const double residual = pt.y - poly.y(pt.x);
                    cost += std::min(residual * residual, lineResidual * lineResidual);
                }
                if (cost < best) {
                    best = cost;
                    seed = poly;
                }
            }
        }
    }
    if (!std::isfinite(best))
        return {};

    // Refit the consensus by least squares, weighting nearby observations
    // more heavily. Scale x to keep the normal equations well-conditioned.
    double m[3][4]{};
    std::size_t count = 0;
    double lo = inf, hi = -inf;
    for (Vec p : points) {
        if (std::abs(p.y - seed.y(p.x)) > lineResidual)
            continue;
        ++count;
        lo = std::min(lo, p.x);
        hi = std::max(hi, p.x);
        const double x = p.x / 10;
        const double row[4] = {1, x, x * x, p.y};
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 4; ++j)
                m[i][j] += row[i] * row[j] / (1 + x * x);
    }
    if (count * 5 < points.size() * 3 || hi - lo < 3 || lo > 6)
        return {};
    for (int i = 0; i < 3; ++i) {
        for (int j = i + 1; j < 3; ++j)
            if (std::abs(m[j][i]) > std::abs(m[i][i]))
                std::swap(m[i], m[j]);
        if (std::abs(m[i][i]) < 1e-8)
            return {};
        const double pivot = m[i][i];
        for (double& x : m[i])
            x /= pivot;
        for (int j = 0; j < 3; ++j) {
            if (i == j)
                continue;
            const double scale = m[j][i];
            for (int k = 0; k < 4; ++k)
                m[j][k] -= scale * m[i][k];
        }
    }
    return Polynomial{m[0][3], m[1][3] / 10, m[2][3] / 100};
}

LaneEstimate boundary(const std::vector<Vec>& points, double offset) {
    const auto fitLine = fit(points);
    if (!fitLine)
        return {};
    const auto& p = *fitLine;
    // Project rear axle (0,0) onto the boundary, solving x + y y' = 0.
    double x = 0;
    for (int i = 0; i < 5; ++i) {
        const double b = p.slope(x);
        const double d = 1 + b * b + 2 * p.c * p.y(x);
        if (d < 0.2)
            return {};
        x -= (x + b * p.y(x)) / d;
    }
    const double b = p.slope(x);
    const double h = std::hypot(1., b);
    const double k = 2 * p.c / (h * h * h);
    const double e = (x * b - p.y(x)) / h + offset;
    if (!std::isfinite(e) || std::abs(e) > 4 || std::abs(b) > 1 || !std::isfinite(k) ||
        std::abs(k) > 0.14)
        return {};
    return {e, -std::atan(b), k / (1 + offset * k), true};
}

LaneEstimate observe(const Sensors& s, double width) {
    if (width < 2 || width > 6 || !std::isfinite(width))
        return {};
    const auto l = boundary(s.leftLine, width / 2);
    const auto r = boundary(s.rightLine, -width / 2);
    if (!l.valid)
        return r;
    if (!r.valid)
        return l;
    if (std::abs(l.lateral - r.lateral) > 0.8 || std::abs(l.heading - r.heading) > 0.15)
        return {};
    return {(l.lateral + r.lateral) / 2, (l.heading + r.heading) / 2, (l.curvature + r.curvature) / 2,
            true};
}

LaneEstimate predict(LaneEstimate lane, const Sensors& s, double dt) {
    if (!lane.valid)
        return {};
    // Frenet prediction. Substeps reduce integration error after missed frames.
    while (dt > 1e-9) {
        const double t = std::min(dt, 0.02);
        const double denom = 1 - lane.curvature * lane.lateral;
        if (denom < 0.25)
            return {};
        const double hdot = s.yawRate - lane.curvature * s.speed * std::cos(lane.heading) / denom;
        lane.lateral += t * s.speed * std::sin(lane.heading + t * hdot / 2);
        lane.heading = wrap(lane.heading + t * hdot);
        dt -= t;
    }
    return lane;
}

bool validObjects(const std::vector<Object>& list) {
    return std::all_of(list.begin(), list.end(), [](const Object& o) {
        return finite(o.pos) && finite(o.vel) && finite(o.acc) && norm(o.vel) < 180 &&
               norm(o.acc) < 100 && o.width > 0 && o.width < 500 && o.length > 0 && o.length < 500 &&
               std::isfinite(o.yaw);
    });
}

std::vector<Object> world(const std::vector<Object>& detections, const Ego& now, double yawRate,
                          double age) {
    // Reconstruct sensor-time pose using the integrated constant-turn model.
    const double half = yawRate * age / 2;
    const double sinc = std::abs(half) < 1e-7 ? 1 : std::sin(half) / half;
    const Vec before = now.pos - unit(now.yaw - half) * (now.speed * age * sinc);
    const double yaw = now.yaw - 2 * half;
    const Vec axis = unit(yaw);
    const auto rotate = [axis](Vec p) { return axis * p.x + left(axis) * p.y; };
    auto list = detections;
    for (auto& o : list) {
        o.vel = rotate(o.vel + Vec{now.speed, 0});
        o.acc = rotate(o.acc);
        o.pos = before + rotate(o.pos) + o.vel * age + o.acc * (age * age / 2);
        o.vel = o.vel + o.acc * age;
        o.yaw = wrap(o.yaw + yaw);
    }
    return list;
}

void merge(std::vector<Object>& camera, const std::vector<Object>& radar, const Ego& car) {
    using Pair = std::tuple<double, std::size_t, std::size_t>;
    std::vector<Pair> pairs;
    const Vec x = unit(car.yaw);
    for (std::size_t i = 0; i < camera.size(); ++i) {
        for (std::size_t j = 0; j < radar.size(); ++j) {
            const Vec delta = camera[i].pos - radar[j].pos;
            const Vec velocity = camera[i].vel - radar[j].vel;
            // Keep both detections when lateral disagreement could hide an
            // intrusion behind a still-parallel target.
            if (std::abs(dot(left(x), delta)) > 0.65 || std::abs(dot(left(x), velocity)) > 1.5)
                continue;
            const double d = norm(delta);
            const double dv = norm(velocity);
            if (d < 1.5 && dv < 4 && camera[i].kind == radar[j].kind)
                pairs.emplace_back(d + 0.18 * dv, i, j);
        }
    }
    std::sort(pairs.begin(), pairs.end());
    std::vector<bool> assigned(camera.size()), consumed(radar.size());
    for (const auto& [score, i, j] : pairs) {
        (void)score;
        if (assigned[i] || consumed[j])
            continue;
        assigned[i] = consumed[j] = true;
        auto& a = camera[i];
        const auto& b = radar[j];
        // Prefer radar range/range-rate and camera lateral position. No
        // temporal object smoothing: retain new cut-ins within the same tick.
        const Vec delta = b.pos - a.pos;
        a.pos = a.pos + x * (0.75 * dot(x, delta)) + left(x) * (0.25 * dot(left(x), delta));
        a.vel = a.vel * 0.20 + b.vel * 0.80;
        a.acc = a.acc * 0.25 + b.acc * 0.75;
        a.width = std::max(a.width, b.width);
        a.length = std::max(a.length, b.length);
    }
    for (std::size_t i = 0; i < radar.size(); ++i)
        if (!consumed[i])
            camera.push_back(radar[i]);
}
} // namespace

LaneEstimate Sensing::update(Frame& f) {
    if (!f.sensors) {
        *this = Sensing{};
        return {};
    }
    const auto& s = *f.sensors;
    const double dt = f.time - lastTime_;
    f.objects.clear();
    if (!f.gpsOK || !finite(f.ego.pos) || !std::isfinite(f.ego.yaw) || !std::isfinite(f.time) ||
        !(dt > 0) || !s.imuOK || !(s.imuAge >= 0 && s.imuAge <= maxImuAge) ||
        !(std::abs(s.speed) <= 100 && std::abs(s.yawRate) < 5)) {
        *this = Sensing{};
        f.objectsOK = false;
        return {};
    }
    if (dt > maxPrediction)
        *this = Sensing{};
    f.ego.speed = s.speed;
    const bool camera = s.cameraOK && s.cameraAge >= 0 && s.cameraAge <= maxAge;
    const bool optical = camera && validObjects(s.camera);
    const bool radar = s.radarOK && s.radarAge >= 0 && s.radarAge <= maxAge && validObjects(s.radar);
    f.objectsOK = optical || radar;
    if (optical)
        f.objects = world(s.camera, f.ego, s.yawRate, s.cameraAge);
    if (radar)
        merge(f.objects, world(s.radar, f.ego, s.yawRate, s.radarAge), f.ego);

    lastTime_ = f.time;
    if (f.time - lastLine_ > maxPrediction)
        estimate_ = {};
    estimate_ = predict(estimate_, s, dt);
    const double lineAge = s.lineAge.value_or(s.cameraAge);
    const double exposure = f.time - lineAge;
    if (camera && lineAge >= 0 && lineAge <= maxAge && exposure > lastLine_ + 1e-6) {
        const auto seen = predict(observe(s, f.road.laneWidth), s, lineAge);
        if (seen.valid) {
            if (!estimate_.valid || std::abs(estimate_.lateral - seen.lateral) > 1.6) {
                estimate_ = seen;
            } else {
                const double gain = 1 - std::exp(-(exposure - lastLine_) / filterTime);
                estimate_.lateral += gain * (seen.lateral - estimate_.lateral);
                estimate_.heading += gain * wrap(seen.heading - estimate_.heading);
                estimate_.curvature += gain * (seen.curvature - estimate_.curvature);
            }
            lastLine_ = exposure;
        }
    }
    return estimate_;
}
} // namespace adas
