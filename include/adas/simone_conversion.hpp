#pragma once

#include "adas/types.hpp"
#include <Service/SimOneIOStruct.h>
#include <algorithm>
#include <iterator>
#include <string>

namespace adas::simone {
// Never turn an empty or partially invalid mission into a shortened route.
// Consecutive duplicate points do not define a new heading.
inline std::optional<std::vector<Vec>> waypointsOf(const SimOne_Data_WayPoints& src) {
    if (src.wayPointsSize <= 0 || static_cast<std::size_t>(src.wayPointsSize) > std::size(src.wayPoints))
        return {};
    std::vector<Vec> plan;
    for (int i = 0; i < src.wayPointsSize; ++i) {
        const auto& p = src.wayPoints[i];
        if (!std::isfinite(p.posX) || !std::isfinite(p.posY))
            return {};
        const Vec pos{p.posX, p.posY};
        if (plan.empty() || norm(pos - plan.back()) > 0.01)
            plan.push_back(pos);
    }
    return plan;
}

// Keep the last valid geometry for recovery, but never drive on it when a
// new waypoint request is known to have failed. Poll even during APA so a
// changed final pose cannot silently keep the previous mission alive.
class MissionWatch {
    double last_ = -inf;
    bool usable_ = false;

  public:
    template<class Refresh> bool update(double time, bool changing, Refresh refresh) {
        if (!std::isfinite(time) || time < last_)
            return false;
        if (!changing && time - last_ >= 1.) {
            last_ = time;
            usable_ = refresh();
        }
        return usable_;
    }
};

enum class Axes { World, Body, Sensor };

// Rotate from a sensor to rear-axle axes. Preserve pitch and roll for the
// projection of 3D radar returns and camera boundary points onto the road plane.
struct Mount {
    Vec origin{};
    double roll = 0, pitch = 0, yaw = 0;
    Vec rotate(Vec p, double z = 0) const {
        const double y = p.y * std::cos(roll) - z * std::sin(roll);
        const double x =
            p.x * std::cos(pitch) + (p.y * std::sin(roll) + z * std::cos(roll)) * std::sin(pitch);
        return unit(yaw) * x + left(unit(yaw)) * y;
    }
};

inline std::optional<Mount> mount(const SimOne_Data_SensorConfigurations& config, const std::string& id) {
    if (config.dataSize < 0 || static_cast<std::size_t>(config.dataSize) > std::size(config.data))
        return {};
    for (int i = 0; i < config.dataSize; ++i) {
        const auto& s = config.data[i];
        const auto end = std::find(std::begin(s.sensorId), std::end(s.sensorId), '\0');
        if (id != std::string(s.sensorId, end))
            continue;
        if (!std::isfinite(s.x) || !std::isfinite(s.y) || !std::isfinite(s.roll) ||
            !std::isfinite(s.pitch) || !std::isfinite(s.yaw))
            return {};
        return Mount{{s.x, s.y}, s.roll, s.pitch, s.yaw};
    }
    return {};
}

inline Vec body(Vec delta, double yaw) {
    return {dot(delta, unit(yaw)), dot(delta, left(unit(yaw)))};
}

inline Ego atCapture(const Ego& ego, double yawRate, double age) {
    const double turn = yawRate * age;
    const double half = std::max(std::abs(turn) * 0.5, 1e-8);
    const double sinc = std::sin(half) / half;
    return {ego.pos - unit(ego.yaw - turn * 0.5) * (age * ego.speed * sinc), wrap(ego.yaw - turn),
            ego.speed};
}

inline double ageSeconds(long long now, long long measured) {
    return (static_cast<double>(now) - static_cast<double>(measured)) * 0.001;
}

inline void readMotion(Sensors& packet, const SimOne_Data_Gps& gps, double gpsSpeed) {
    packet.yawRate = gps.imuData.angVelZ;
    // Use the projected velocity as a signed speed, including reverse. Wheel
    // magnitude is an independent observation when it agrees with translation.
    const double wheels = (std::abs(gps.wheelSpeedRL) + std::abs(gps.wheelSpeedRR)) / 2.;
    packet.speed = gpsSpeed;
    if (wheels > 0 && std::abs(wheels - std::abs(gpsSpeed)) < 0.5 && std::abs(gpsSpeed) > 0.2)
        packet.speed = 0.75 * gpsSpeed + 0.25 * std::copysign(wheels, gpsSpeed);
    packet.imuOK = std::isfinite(packet.yawRate) && std::isfinite(packet.speed);
    packet.imuAge = 0; // imuData is part of this very GPS frame.
}

inline std::optional<Kind> objectKind(ESimOne_Obstacle_Type type) {
    switch (type) {
    case ESimOne_Obstacle_Type_RoadMark:
    case ESimOne_Obstacle_Type_TrafficLight:
    case ESimOne_Obstacle_Type_TrafficSign:
    case ESimOne_Obstacle_Type_SpeedLimitSign:
        return {};
    case ESimOne_Obstacle_Type_Pedestrian:
        return Kind::Pedestrian;
    case ESimOne_Obstacle_Type_Bicycle:
    case ESimOne_Obstacle_Type_Motorcycle:
    case ESimOne_Obstacle_Type_Rider:
        return Kind::Bicycle;
    case ESimOne_Obstacle_Type_Car:
    case ESimOne_Obstacle_Type_SpecialVehicle:
    case ESimOne_Obstacle_Type_Bus:
    case ESimOne_Obstacle_Type_Truck:
        return Kind::Car;
    default:
        return Kind::Static;
    }
}

template <typename Entry, std::size_t N>
bool translate(std::vector<Object>& out, const Entry (&entries)[N], int count, const Ego& captured,
               Axes axes, const Mount& m, double speedScale, bool relativeVelocity,
               bool worldOutput = false) {
    if (count < 0 || static_cast<std::size_t>(count) > N)
        return false;
    for (int i = 0; i < count; ++i) {
        const auto& src = entries[i];
        const auto kind = objectKind(src.type);
        if (!kind)
            continue;
        Object o{{src.posX, src.posY},
                 {src.velX * speedScale, src.velY * speedScale},
                 src.oriZ,
                 src.length,
                 src.width,
                 *kind,
                 {src.accelX, src.accelY}};
        if (!worldOutput) {
            if (axes == Axes::World) {
                o.pos = body(o.pos - captured.pos, captured.yaw);
                o.vel = body(o.vel, captured.yaw);
                o.acc = body(o.acc, captured.yaw);
                o.yaw = wrap(o.yaw - captured.yaw);
            } else if (axes == Axes::Sensor) {
                o.pos = m.origin + m.rotate(o.pos, src.posZ);
                o.vel = m.rotate(o.vel, src.velZ * speedScale);
                o.acc = m.rotate(o.acc, src.accelZ);
                o.yaw = wrap(o.yaw + m.yaw);
            }
            if (!relativeVelocity)
                o.vel.x -= captured.speed;
        }
        if (!std::isfinite(o.pos.x) || !std::isfinite(o.pos.y) || !std::isfinite(o.yaw) ||
            !(o.width > 0 && o.width < 500 && o.length > 0 && o.length < 500) ||
            !(norm(o.vel) < 180 && norm(o.acc) < 100))
            return false;
        out.push_back(o);
    }
    return true;
}

inline std::vector<Vec> boundary(const SimOne_Data_LaneLineInfo& line, Axes axes, const Mount& m,
                                 const Ego& observed, const Ego& captured) {
    std::vector<Vec> points;
    // This version has a fixed array but no point count. Do not interpret
    // linecurveParameter.length as an array index or use a hard-coded capacity.
    for (const auto& p : line.linePoints) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
            (p.x == 0 && p.y == 0 && p.z == 0))
            continue;
        Vec world{p.x, p.y};
        if (axes != Axes::World) {
            const Vec local = axes == Axes::Body ? world : m.origin + m.rotate(world, p.z);
            world = observed.pos + unit(observed.yaw) * local.x + left(unit(observed.yaw)) * local.y;
        }
        const auto pos = body(world - captured.pos, captured.yaw);
        if (pos.x >= -5 && pos.x <= 100 && std::abs(pos.y) < 20 &&
            (points.empty() || norm(pos - points.back()) > 0.01))
            points.push_back(pos);
    }
    return points;
}
// Bring radar scans with asynchronous timestamps to one observation time before
// the common core combines them with the camera. Pure translation/rotation only.
inline void appendScan(std::vector<Object>& merged, const std::vector<Object>& scan, const Ego& captured,
                       const Ego& now, double age) {
    const auto axis = unit(captured.yaw);
    const auto toWorld = [&](Vec v) { return axis * v.x + left(axis) * v.y; };
    const auto previous = merged.size();
    for (auto o : scan) {
        const auto velocity = toWorld(o.vel + Vec{captured.speed, 0});
        const auto acceleration = toWorld(o.acc);
        o.pos = body(captured.pos - now.pos + toWorld(o.pos) + velocity * age +
                         acceleration * (age * age * 0.5),
                     now.yaw);
        o.vel = body(velocity + acceleration * age, now.yaw) - Vec{now.speed, 0};
        o.acc = body(acceleration, now.yaw);
        o.yaw = wrap(o.yaw + captured.yaw - now.yaw);
        bool duplicate = false;
        for (std::size_t i = 0; i < previous; ++i) {
            auto& old = merged[i];
            if (old.kind == o.kind && norm(old.pos - o.pos) < 0.3 && norm(old.vel - o.vel) < 0.5) {
                old.width = std::max(old.width, o.width);
                old.length = std::max(old.length, o.length);
                duplicate = true;
                break;
            }
        }
        if (!duplicate)
            merged.push_back(o);
    }
}

inline SimOne_Data_Control control(const Command& u, const Config& c, long long timestamp) {
    SimOne_Data_Control out{};
    out.timestamp = timestamp;
    out.gear = u.gear == Gear::Reverse ? ESimOne_Gear_Mode_Reverse : ESimOne_Gear_Mode_Drive;
    out.isManualGear = false;
    out.handbrake = false;
    out.brakeMode = ESimOne_Brake_Mode_Percent;
    out.throttleMode = ESimOne_Throttle_Mode_Percent;
    out.steeringMode = ESimOne_Steering_Mode_Percent;
    if (!std::isfinite(u.brake) || !std::isfinite(u.throttle) || !std::isfinite(u.steer) ||
        !(std::isfinite(c.maxSteer) && c.maxSteer > 0)) {
        out.brake = 1.f;
        out.throttle = out.steering = 0.f;
        return out;
    }
    out.brake = static_cast<float>(std::clamp(u.brake, 0., 1.));
    out.throttle = out.brake > 0 ? 0.f : static_cast<float>(std::clamp(u.throttle, 0., 1.));
    out.steering = static_cast<float>(std::clamp(-u.steer / c.maxSteer, -1., 1.));
    return out;
}
} // namespace adas::simone
