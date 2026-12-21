#include "lka/history.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

namespace lka {
namespace {
// Private, offline data shapes. They have no SDK ABI and no transport.
// The original decision code is included inside one session at the end.
namespace SSD {
struct SimString : std::string {
    using std::string::string;
    SimString() = default;
    SimString(std::string s) : std::string(std::move(s)) {}
    bool Empty() const { return empty(); }
    const char* GetString() const { return c_str(); }
};
struct SimPoint3D : Point {
    double z;
    SimPoint3D(double x = 0, double y = 0, double z = 0) : Point{x, y}, z(z) {}
};
using SimPoint3DVector = std::vector<SimPoint3D>;
template <class T> using SimVector = std::vector<T>;
} // namespace SSD
namespace HDMapStandalone {
struct MLaneLink { SSD::SimString leftNeighborLaneName, rightNeighborLaneName; };
struct MLaneInfo { SSD::SimPoint3DVector centerLine; };
} // namespace HDMapStandalone
namespace UtilMath {
double planarDistance(Point a, Point b) { return std::hypot(a.x - b.x, a.y - b.y); }
double calculateSpeed(double x, double y, double z) { return std::hypot(x, y, z); }
} // namespace UtilMath
enum class ESimOne_Case_Status { ESimOne_Case_Status_Stop, ESimOne_Case_Status_Running };
enum class ESimOne_LogLevel_Type {
    ESimOne_LogLevel_Type_Information, ESimOne_LogLevel_Type_Warning, ESimOne_LogLevel_Type_Error
};
enum class ESimOne_Obstacle_Type { Other, ESimOne_Obstacle_Type_Car };
enum class ESimOne_Gear_Mode { Drive = 1, Reverse = 2 };
enum class ESimOne_Signal_Light {
    ESimOne_Signal_Light_None = 0, ESimOne_Signal_Light_RightBlinker = 1, ESimOne_Signal_Light_LeftBlinker = 2
};
struct Position { double posX{}, posY{}, posZ{}; };
struct SimOne_Data_Gps : Position { double velX{}, velY{}, velZ{}; };
struct Obstacle : SimOne_Data_Gps { ESimOne_Obstacle_Type type{}; };
// Input bounds below are 255 and 100. These counts are also safe to assign
// to the signed int candidate index in the archived control block.
struct SimOne_Data_Obstacle { std::uint16_t obstacleSize{}; std::vector<Obstacle> obstacle; };
struct SimOne_Data_WayPoints { std::uint16_t wayPointsSize{}; std::vector<Position> wayPoints; };
struct SimOne_Data_Signal_Lights { ESimOne_Signal_Light signalLights{}; };
struct SimOne_Data_Control {
    float throttle{}, brake{}, steering{};
    bool handbrake{}, isManualGear{};
    ESimOne_Gear_Mode gear{};
};

void require(bool condition, const char* message) {
    if (!condition)
        throw std::runtime_error(message);
}
bool pointOK(Point p) { return std::abs(p.x) <= 1.e7 && std::abs(p.y) <= 1.e7; }

class Playback {
    const Road& road;
    const std::vector<Point>& points;
    const Reader& reader;
    const Writer& writer;
    Stats stats;
    std::optional<Frame> sample;
    std::optional<SimOne_Data_Control> command;
    bool started = false, recording = false, waiting = false, usedHelper = false;
    int lights = 0, selected = -1;
    double gap = 0, lastTime = -1;
    std::ostream diagnostic{nullptr}; // keep legacy diagnostic text out of CSV
    Obstacle absent{}; // ignored by the original empty-lane-id branch

    void InitSimOneAPI(const char* id, bool sync) {
        require(sync && std::strcmp(id, "0") == 0 && !started, "unexpected offline initialization");
        started = true;
    }
    void SetDriverName(const char*, const char* name) {
        require(started && std::strcmp(name, "RIO") == 0, "unexpected historical driver");
    }
    void InitEvaluationServiceWithLocalData(const char*) {
        require(started && !recording, "offline recording out of order");
        recording = true;
    }
    bool LoadHDMap(int timeout) {
        // Throw on invalid data so the original unbounded retry loop cannot spin.
        require(recording && timeout > 0 && road.length() > 0, "offline road unavailable");
        return true;
    }
    void SetLogOut(ESimOne_LogLevel_Type level, const char* text) {
        if (level != ESimOne_LogLevel_Type::ESimOne_LogLevel_Type_Information)
            throw std::runtime_error(text);
    }
    bool GetWayPoints(const char*, SimOne_Data_WayPoints* out) {
        require(!points.empty() && points.size() <= 100, "expected 1..100 waypoints");
        for (auto p : points) {
            require(pointOK(p), "invalid waypoint");
            out->wayPoints.push_back({p.x, p.y, 0});
        }
        out->wayPointsSize = static_cast<std::uint16_t>(out->wayPoints.size());
        return true;
    }
    bool GenerateRoute(const SSD::SimPoint3DVector& via, SSD::SimVector<int>& valid,
                       SSD::SimPoint3DVector& path) {
        // A supplied polyline replaces the planner. Preserve all via points in
        // order. The original lane-change helper can shorten it to two points.
        if (via.size() < 2)
            return false;
        for (std::size_t i = 0; i < via.size(); ++i) {
            if (i && UtilMath::planarDistance(via[i], via[i - 1]) < 1.e-5)
                return false;
            valid.push_back(static_cast<int>(i));
        }
        path = via;
        ++stats.routeBuilds;
        return true;
    }
    bool GetLaneSample(const SSD::SimString& lane, HDMapStandalone::MLaneInfo& result) {
        if (lane != "0")
            return false;
        for (Point p : road.points())
            result.centerLine.emplace_back(p.x, p.y, 0);
        ++stats.laneSamples;
        return result.centerLine.size() >= 2;
    }
    SSD::SimString SampleGetNearMostLane(Point p) const {
        return std::to_string(std::lround(road.project(p).d / laneWidth));
    }
    void SampleGetLaneST(const SSD::SimString& lane, Point p, double& s, double& t) const {
        const auto loc = road.project(p);
        s = loc.s;
        t = loc.d - std::stoi(lane) * laneWidth;
    }
    void GetNearMostLane(Point p, SSD::SimString& id, double& s, double& t, double& roadS, double& roadT) const {
        id = SampleGetNearMostLane(p);
        SampleGetLaneST(id, p, s, t);
        roadS = s;
        roadT = road.project(p).d;
    }
    void GetLaneLink(const SSD::SimString& id, HDMapStandalone::MLaneLink& links) const {
        const int lane = std::stoi(id);
        if (sample->leftOpen)
            links.leftNeighborLaneName = std::to_string(lane + 1);
        if (sample->rightOpen)
            links.rightNeighborLaneName = std::to_string(lane - 1);
    }

    int Wait() {
        require(recording && !waiting && !command, "unacknowledged playback frame");
        sample = reader(stats.frames);
        if (!sample)
            return -1;
        const auto& f = *sample;
        require(stats.frames < 200000 && f.time >= 0 && f.time > lastTime && std::isfinite(f.time),
                "frame limit exceeded or timestamp not strictly increasing");
        require(f.gpsValid && f.objectsValid && f.mapValid, "missing GPS, object list or map");
        require(pointOK(f.pos) && std::isfinite(f.yaw) && f.speed >= 0 && f.speed <= 100 &&
                    std::abs(f.baseSteer) <= 1 && f.objects.size() <= 255,
                "invalid pose, speed, steering or object count");
        for (const auto& o : f.objects)
            require(pointOK(o.pos) && std::hypot(o.velocity.x, o.velocity.y) <= 200, "invalid obstacle");
        lastTime = f.time;
        waiting = true;
        usedHelper = false;
        lights = 0;
        selected = -1;
        gap = 0;
        return static_cast<int>(stats.frames + 1);
    }
    ESimOne_Case_Status GetCaseRunStatus() const {
        return sample ? ESimOne_Case_Status::ESimOne_Case_Status_Running
                      : ESimOne_Case_Status::ESimOne_Case_Status_Stop;
    }
    void SaveEvaluationRecord() {
        require(recording && !sample && !waiting && stats.frames > 0, "no complete playback frames");
        recording = false;
        stats.completed = true; // local replay only, never a platform submission
    }
    bool GetGps(const char*, SimOne_Data_Gps* gps) {
        require(waiting, "GPS outside a playback frame");
        *gps = {{sample->pos.x, sample->pos.y, 0},
                sample->speed * std::cos(sample->yaw), sample->speed * std::sin(sample->yaw), 0};
        return sample->gpsValid;
    }
    bool GetGroundTruth(const char*, SimOne_Data_Obstacle* out) {
        require(waiting, "obstacles outside a playback frame");
        for (const auto& o : sample->objects)
            out->obstacle.push_back({{{o.pos.x, o.pos.y, 0}, o.velocity.x, o.velocity.y, 0},
                                     o.car ? ESimOne_Obstacle_Type::ESimOne_Obstacle_Type_Car
                                           : ESimOne_Obstacle_Type::Other});
        out->obstacleSize = static_cast<std::uint16_t>(out->obstacle.size());
        return sample->objectsValid;
    }
    Obstacle& candidate(SimOne_Data_Obstacle& list, int index) {
        if (index == static_cast<int>(list.obstacleSize)) {
            ++stats.noTarget;
            return absent;
        }
        selected = index;
        auto& o = list.obstacle.at(static_cast<std::size_t>(index));
        gap = UtilMath::planarDistance(sample->pos, {o.posX, o.posY});
        return o;
    }
    double signedTTC(double distance, double offset, double relative) {
        if (relative == 0) {
            ++stats.equalSpeeds;
            return std::numeric_limits<double>::infinity();
        }
        return std::abs(distance - offset) / relative;
    }
    float positiveGap(double distance) const {
        // No target: original minDistance == DBL_MAX. Avoid out-of-range float conversion.
        if (selected < 0)
            return std::numeric_limits<float>::infinity();
        require(distance >= 1.e-5, "zero gap during fixed steering");
        return static_cast<float>(distance);
    }
    double recordedSteering(const SSD::SimPoint3DVector& path, const SimOne_Data_Gps* gps) {
        require(path.size() >= 2 && gps && waiting, "invalid steering request");
        usedHelper = true;
        return sample->baseSteer;
    }
    void SetSignalLights(const char*, const SimOne_Data_Signal_Lights* value) {
        require(waiting && !command, "lights after drive command");
        lights = static_cast<int>(value->signalLights);
    }
    void SetDrive(const char*, const SimOne_Data_Control* value) {
        require(waiting && !command, "duplicate drive during playback");
        command = *value;
    }
    void NextFrame(int frame) {
        require(waiting && command && frame == static_cast<int>(stats.frames + 1), "incomplete playback step");
        const auto& c = *command;
        require(std::isfinite(c.throttle) && std::isfinite(c.brake) && std::isfinite(c.steering),
                "non-finite historical command");
        writer(*sample, {c.throttle, c.brake, c.steering, static_cast<int>(c.gear), lights,
                         usedHelper, change_road != 0, selected, gap, targetPath.size()});
        ++stats.frames;
        waiting = false;
        command.reset();
    }

    // Source identity, private bindings and three arithmetic/index guards
    // are specified in cmake/PrepareHistory.cmake.
#include "historical.inc"
#undef ON
#undef OFF
#undef MIN
#undef MAX
#undef MINMAX

  public:
    Playback(const Road& r, const std::vector<Point>& via, const Reader& read, const Writer& write)
        : road(r), points(via), reader(read), writer(write) {}
    Stats run() {
        require(execute() == 0 && stats.completed, "historical playback did not finish");
        return stats;
    }
};
} // namespace

Stats replay(const Road& road, const std::vector<Point>& points, const Reader& reader, const Writer& writer) {
    if (!reader || !writer)
        throw std::invalid_argument("reader and observer are required");
    return Playback(road, points, reader, writer).run();
}
} // namespace lka
