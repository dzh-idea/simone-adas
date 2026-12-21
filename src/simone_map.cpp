#include "adas/simone_map.hpp"
#include "adas/map_geometry.hpp"
#include "adas/simone_conversion.hpp"

#include <algorithm>
#include <iostream>
#include <iterator>
#include <map>
#include <utility>

#include <SimOneHDMapAPI.h>
#include <SimOnePNCAPI.h>
#include <SimOneSensorAPI.h>

namespace adas::simone {
namespace {
namespace api = SimOneAPI;
namespace hd = HDMapStandalone;
using SSD::SimPoint3D;
using SSD::SimString;
using SSD::SimVector;

constexpr double preview = 110.; // metres
constexpr double sampleStep = 4.;

Vec xy(const SimPoint3D& p) {
    return {p.x, p.y};
}
SimPoint3D xyz(Vec p, double z) {
    return {p.x, p.y, z};
}
std::string textOf(const SimString& s) {
    return s.Empty() ? "" : s.GetString();
}

bool nearest(const SimPoint3D& pt, SimString& id) {
    double s, d, sr, dr;
    return api::GetNearMostLane(pt, id, s, d, sr, dr) && !id.Empty();
}

bool legal(const SimPoint3D& pt, const SimString& neighbor, const hd::MRoadMark& marking, Vec direction,
           int side) {
    using M = hd::ERoadMarkType;
    if (neighbor.Empty() || (marking.type != M::broken && marking.type != M::broken_broken) ||
        !api::IsDriving(neighbor))
        return false;
    SimPoint3D middle, tangent;
    if (!api::GetLaneMiddlePoint(pt, neighbor, middle, tangent))
        return false;
    return mapping::onSide(xy(pt), xy(middle), xy(tangent), direction, side);
}

bool applies(const hd::MSignal& signal, const SimString& id) {
    const hd::MLaneId lane(id);
    for (const auto& v : signal.validities) {
        if (lane.roadId != v.roadId ||
            (v.sectionIndex != hd::eSECTION_INDEX_UNDEFINED && lane.sectionIndex != v.sectionIndex))
            continue;
        const auto range = std::minmax(v.fromLaneId, v.toLaneId);
        if (lane.laneId >= range.first && lane.laneId <= range.second)
            return true;
    }
    return false;
}

Light phase(const SimOne_Data_TrafficLight& lamp) {
    switch (lamp.status) {
    case ESimOne_TrafficLight_Status_Red:
    case ESimOne_TrafficLight_Status_RedBlink:
        return Light::Red;
    case ESimOne_TrafficLight_Status_Yellow:
    case ESimOne_TrafficLight_Status_YellowBlink:
        return Light::Yellow;
    case ESimOne_TrafficLight_Status_Green:
    case ESimOne_TrafficLight_Status_GreenBlink:
        return Light::Green;
    default:
        return Light::Unknown;
    }
}

struct Lane {
    SimString name;
    hd::MLaneLink links;
    SimVector<hd::MSignal> signs, lights;
    SimVector<hd::MObject> lines;
    bool junction = false;

    bool load(const SimString& id) {
        if (!api::GetLaneLink(id, links))
            return false;
        name = id;
        long j = 0;
        junction = api::IsInJunction(id, j);
        api::GetSpecifiedLaneTrafficSignalList(id, signs);
        api::GetSpecifiedLaneTrafficLightList(id, lights);
        api::GetSpecifiedLaneStoplineList(id, lines);
        for (const auto& l : lights) {
            SimVector<hd::MObject> controlLines;
            api::GetStoplineList(l, id, controlLines);
            for (const auto& bar : controlLines)
                if (std::none_of(lines.begin(), lines.end(),
                                 [&](const auto& v) { return v.id == bar.id; }))
                    lines.push_back(bar);
        }
        return true;
    }
};

struct Approach {
    const Lane* lane;
    double station;
};

// First bind to the lane's stop bar, then prefer a validity matching the
// planned successor. Conflicting lamps without a unique direction fail closed.
Light governing(const char* vehicle, const Lane& lane, long bar, const Lane* next) {
    mapping::GoverningLight result;
    for (const auto& l : lane.lights) {
        bool explicitBars = false, matches = false;
        for (const auto& v : l.validities) {
            for (long id : v.stopLineIds) {
                explicitBars = true;
                matches = matches || id == bar;
            }
        }
        if (explicitBars && !matches)
            continue;
        const bool successor = next && applies(l, next->name);
        if (!l.validities.empty() && !matches && !applies(l, lane.name) && !successor)
            continue;
        SimOne_Data_TrafficLight data{};
        const bool ok = api::GetTrafficLight(vehicle, l.id, &data);
        result.consider(successor, matches, ok && data.isMainVehicleNextTrafficLight,
                        ok ? phase(data) : Light::Unknown);
    }
    return result.result(!lane.lights.empty());
}

std::vector<Bay> spaces() {
    SimVector<hd::MParkingSpace> all;
    api::GetParkingSpaceList(all);
    std::vector<Bay> result;
    for (const auto& bay : all) {
        const auto& pts = bay.boundaryKnots;
        if (pts.size() < 4)
            continue;
        if (auto shape = mapping::rectangle(xy(pts[0]), xy(pts[1]), xy(pts[2]), xy(pts[3])))
            result.push_back(*shape);
    }
    return result;
}

std::vector<Vec> pointsOf(const SSD::SimPoint3DVector& path) {
    std::vector<Vec> out;
    for (const auto& p : path)
        out.push_back(xy(p));
    return out;
}
} // namespace

struct Map::Data {
    std::string vehicle;
    bool parking;
    Config config;
    Route reference;
    std::vector<Vec> waypoints;
    std::map<std::string, Lane> lanes;
    std::optional<Ego> exit;
    std::vector<Bay> bays;
    MissionWatch watch;
    double station = -inf;

    Data(std::string v, bool p, const Config& c) : vehicle(std::move(v)), parking(p), config(c) {}

    const Lane* lookup(const SimString& id) {
        const auto key = textOf(id);
        auto item = lanes.try_emplace(key);
        if (item.second && !item.first->second.load(id)) {
            lanes.erase(item.first);
            return nullptr;
        }
        return &item.first->second;
    }

    bool refresh(Driver& driver, const Ego& ego) {
        SimOne_Data_WayPoints src{};
        if (!api::GetWayPoints(vehicle.c_str(), &src))
            return false;
        auto decoded = waypointsOf(src);
        if (!decoded)
            return false;
        auto& plan = *decoded;
        if (plan.size() == waypoints.size() &&
            std::equal(plan.begin(), plan.end(), waypoints.begin(),
                       [](Vec a, Vec b) { return norm(a - b) < 0.01; }))
            return true;
        if (parking) {
            if (exit)
                return false; // Never rebind a reversing vehicle to a different mission.
            // APA's final waypoint is on the finish line. Park the front bumper
            // before it. Keep the same rear-axle target throughout reverse motion.
            const Vec from = plan.size() == 1 ? ego.pos : plan[plan.size() - 2];
            const Vec dir = plan.back() - from;
            if (norm(dir) <= config.front + config.lineMargin)
                return false;
            bays = spaces();
            if (bays.empty())
                return false;
            const double yaw = std::atan2(dir.y, dir.x);
            exit = Ego{plan.back() - unit(yaw) * (config.front + config.lineMargin), yaw, 0};
        } else {
            std::vector<Vec> path;
            if (plan.size() == 1) {
                SimString id;
                hd::MLaneInfo info;
                if (!nearest(xyz(plan.front(), 0), id) || !api::GetLaneSample(id, info))
                    return false;
                path = pointsOf(info.centerLine);
                Route line;
                if (!line.replace(path))
                    return false;
                const auto here = line.project(ego.pos);
                if (dot(unit(here.yaw), unit(ego.yaw)) < 0)
                    std::reverse(path.begin(), path.end());
            } else {
                SSD::SimPoint3DVector in, generated;
                for (Vec v : plan)
                    in.push_back(xyz(v, 0));
                SimVector<int> valid;
                if (!api::GenerateRoute(in, valid, generated) || valid.size() != in.size())
                    return false;
                for (std::size_t i = 0; i < valid.size(); ++i)
                    if (valid[i] != static_cast<int>(i))
                        return false;
                path = pointsOf(generated);
            }
            Route candidate;
            if (!candidate.replace(path) || !driver.setRoute(path))
                return false;
            reference = std::move(candidate);
            station = -inf;
        }
        waypoints = std::move(plan);
        return true;
    }

    bool signs(const Lane& lane, Road& road, double& last) const {
        for (const auto& s : lane.signs) {
            const auto type = textOf(s.type);
            // Map catalogue type, not the instance ID of a sign or actor.
            if (type != "1010203800001413" && type != "274" && type != "SpeedLimit")
                continue;
            if (!s.validities.empty() && !applies(s, lane.name))
                continue;
            if (!mapping::finitePoint(xy(s.pt)) || !mapping::finitePoint(xy(s.heading)))
                return false;
            const auto p = reference.project(xy(s.pt), station - preview, station + preview);
            const double ahead = p.s - station;
            if (norm(reference.at(p.s) - xy(s.pt)) > 3 * road.laneWidth || ahead > preview ||
                ahead < -preview || dot(xy(s.heading), unit(p.yaw)) > 0.3)
                continue;
            const auto parsed = mapping::speedLimit(textOf(s.value), textOf(s.unit));
            if (!parsed)
                return false;
            const double value = *parsed;
            if (ahead < config.front) {
                if (ahead > last) {
                    last = ahead;
                    road.limit = value;
                }
            } else if (ahead < road.signDistance) {
                road.signDistance = ahead;
                road.nextLimit = value;
            }
        }
        return true;
    }

    double toLine(const hd::MObject& bar, const Lane& lane) const {
        // One long lane can have many bars. A distant bar outside this local
        // projection window is irrelevant, not a map error.
        if (!mapping::finitePoint(xy(bar.pt)))
            return std::numeric_limits<double>::quiet_NaN();
        if (norm(xy(bar.pt) - reference.at(station)) > preview + 20)
            return inf;
        SimPoint3D middle, tangent;
        if (!api::GetLaneMiddlePoint(bar.pt, lane.name, middle, tangent) ||
            !mapping::finitePoint(xy(middle)))
            return std::numeric_limits<double>::quiet_NaN();
        const auto p = reference.project(xy(middle), station - 5, station + preview);
        if (norm(reference.at(p.s) - xy(middle)) > 10)
            return inf;
        return p.s - station;
    }

    bool road(Frame& f, double z) {
        auto& r = f.road;
        const SimPoint3D pos = xyz(f.ego.pos, z);
        SimString id;
        if (!nearest(pos, id))
            return false;
        const auto* current = lookup(id);
        SimPoint3D middle, tangent;
        if (!current || !api::GetLaneWidth(id, pos, r.laneWidth) ||
            !std::isfinite(r.laneWidth) || r.laneWidth < 1 ||
            !api::GetLaneMiddlePoint(pos, id, middle, tangent) || !mapping::finitePoint(xy(middle)) ||
            !mapping::finitePoint(xy(tangent)) || !std::isfinite(tangent.z) ||
            !(norm(xy(tangent)) > 0))
            return false;

        const Vec dir = xy(tangent) * (1. / norm(xy(tangent)));
        r.grade = std::atan2(tangent.z, norm(xy(tangent)));
        const auto here = std::isfinite(station) ? reference.project(f.ego.pos, station - 6, station + 30)
                                                 : reference.project(f.ego.pos);
        station = here.s;
        hd::MRoadMark l, rmark;
        if (!current->junction) {
            const auto& links = current->links;
            if (dot(unit(f.ego.yaw), dir) > 0.75 && api::GetRoadMark(pos, id, l, rmark)) {
                r.canLeft = legal(pos, links.leftNeighborLaneName, l, dir, 1);
                r.canRight = legal(pos, links.rightNeighborLaneName, rmark, dir, -1);
            }
            if (links.successorLaneNameList.empty()) {
                hd::MLaneInfo sample;
                if (!api::GetLaneSample(id, sample))
                    return false;
                Route centre;
                if (!centre.replace(pointsOf(sample.centerLine)))
                    return false;
                const auto local = centre.project(f.ego.pos);
                const double end = dot(unit(local.yaw), dir) > 0 ? centre.length() - local.s : local.s;
                if (end + config.front < reference.length() - station)
                    r.laneEnd = end;
            }
        }

        std::vector<Approach> ahead{{current, 0}};
        for (double ds = sampleStep; ds < preview && station + ds < reference.length();
             ds += sampleStep) {
            SimString lane;
            if (!nearest(xyz(reference.at(station + ds, here.d), z), lane))
                return false; // Do not silently skip an unobserved road segment.
            if (lane == ahead.back().lane->name)
                continue;
            const auto* next = lookup(lane);
            if (!next)
                return false;
            ahead.push_back({next, ds});
        }

        double last = -inf;
        for (std::size_t i = 0; i < ahead.size(); ++i) {
            const auto& curr = *ahead[i].lane;
            if (!signs(curr, r, last))
                return false;
            const auto* next = i + 1 < ahead.size() ? ahead[i + 1].lane : nullptr;
            if (!curr.junction && !curr.lights.empty() && curr.lines.empty() &&
                !std::isfinite(r.lineDistance)) {
                r.light = Light::Unknown;
                return true; // No invented stop coordinate for an unresolved signal.
            }
            for (const auto& line : curr.lines) {
                const double distance = toLine(line, curr);
                if (std::isnan(distance))
                    return false;
                if (distance < config.front - 0.1 || distance > preview || distance >= r.lineDistance)
                    continue;
                r.lineDistance = distance;
                r.light = governing(vehicle.c_str(), curr, line.id, next);
            }
        }
        for (std::size_t i = 1; i < ahead.size(); ++i) {
            if (ahead[i - 1].lane->junction && !ahead[i].lane->junction &&
                ahead[i].station > r.lineDistance) {
                r.exitDistance = ahead[i].station;
                break;
            }
        }
        return true;
    }
};

Map::Map(std::string vehicle, bool parking, const Config& c)
    : data_(std::make_unique<Data>(std::move(vehicle), parking, c)) {
}
Map::~Map() = default;

bool Map::load(int timeoutSeconds) {
    return api::LoadHDMap(timeoutSeconds);
}

bool Map::update(Driver& driver, Frame& f, double z) {
    auto& d = *data_;
    if (!f.gpsOK)
        return false;
    if (!d.watch.update(f.time, driver.telemetry().changing, [&] {
            if (d.refresh(driver, f.ego))
                return true;
            std::cerr << "Missing, invalid or changed mission at " << f.time
                      << " s, braking until a valid plan is available\n";
            return false;
        }))
        return false;
    if (d.waypoints.empty())
        return false;
    if (d.parking) {
        f.parkingExit = d.exit;
        f.bays = d.bays;
        return d.exit.has_value();
    }
    return d.road(f, z);
}
} // namespace adas::simone
