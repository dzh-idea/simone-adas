// The test executable links the production frame loop to these local function
// definitions. No SDK libraries, sockets, simulator process or vehicle are used.
#include "adas/simone_map.hpp"
#include <SimOneEvaluationAPI.h>
#include <SimOnePNCAPI.h>
#include <SimOneSensorAPI.h>
#include <SimOneServiceAPI.h>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
void expect(bool value, const char* why) {
    if (!value)
        throw std::runtime_error(why);
}

struct TestCase {
    std::string failure;
    int port = 0, init = 0, wait = 0, save = 0, term = 0, lamp = 0, gps = 0, truth = 0, invalid = 0;
    std::vector<int> released;
    std::vector<SimOne_Data_Control> drive;
};
TestCase history;

int exercise(const std::string& failure, std::vector<std::string> args = {"test", "--radar-frame", "body"}) {
    history = {};
    history.failure = failure;
    std::vector<char*> argv;
    for (auto& value : args)
        argv.push_back(value.data());
    return adas::simone::runSession(static_cast<int>(argv.size()), argv.data());
}
} // namespace

namespace adas::simone {
struct Map::Data {};
Map::Map(std::string, bool, const Config&) : data_(std::make_unique<Data>()) {}
Map::~Map() = default;
bool Map::load(int seconds) { return seconds == 20 && history.failure != "load"; }
bool Map::update(Driver& driver, Frame& f, double) {
    if (!f.gpsOK || history.failure == "map")
        return false;
    if (history.failure == "no-bay") {
        f.parkingExit = Ego{{25, 0}};
        return true;
    }
    if (history.gps == 1)
        return driver.setRoute({{0, 0}, {150, 0}});
    return true;
}
} // namespace adas::simone

namespace SimOneAPI {
bool InitSimOneAPI(const char*, bool sync, const char*, int port, void (*)(), void (*)(), int) {
    history.port = port;
    ++history.init;
    return sync && history.failure != "init";
}
const char* GetVersion() { return "offline-synthetic"; }
void SetDriverName(const char*, const char*) {}
bool InitEvaluationServiceWithLocalData(const char*, bool) { return history.failure != "evaluation"; }
bool SetDriveMode(const char*, ESimOne_Drive_Mode mode) { return mode == ESimOne_Drive_Mode_API; }
int Wait() {
    ++history.wait;
    if (history.failure == "repeat" && history.wait == 3)
        return 2;
    return history.failure == "wait" ? -1 : history.wait;
}
ESimOne_Case_Status GetCaseRunStatus() {
    if (history.wait >= (history.failure == "no-bay" ? 250 : 5) || history.failure == "empty")
        return ESimOne_Case_Status_Stop;
    if (history.failure == "unknown")
        return ESimOne_Case_Status_Unknown;
    return history.wait == 1 ? ESimOne_Case_Status_Pause : ESimOne_Case_Status_Running;
}
void NextFrame(int id) { history.released.push_back(id); }
bool GetGps(const char*, SimOne_Data_Gps* gps) {
    ++history.gps;
    gps->timestamp = 50LL * (history.gps + 1);
    gps->velX = 8;
    if (history.failure == "offroute")
        gps->posY = 20;
    gps->isGPSLost = history.gps == 3 && history.failure != "no-bay";
    if (history.failure == "no-bay")
        gps->velX = 0;
    return true;
}
bool GetSensorConfigurations(const char*, SimOne_Data_SensorConfigurations*) {
    ++history.invalid;
    return false;
}
bool GetSensorDetections(const char*, const char*, SimOne_Data_SensorDetections* camera) {
    camera->timestamp = history.wait * 50LL;
    camera->objectSize = 0;
    return history.failure != "blind";
}
bool GetSensorLaneInfo(const char*, const char*, SimOne_Data_LaneInfo* lane) {
    lane->timestamp = 100;
    for (int i = 0; i < 12; ++i) {
        lane->l_Line.linePoints[i] = {static_cast<float>(i), 1.6f, 0};
        lane->r_Line.linePoints[i] = {static_cast<float>(i), -2.f, 0};
    }
    return true;
}
bool GetRadarDetections(const char*, const char*, SimOne_Data_RadarDetection* radar) {
    radar->timestamp = history.wait * 50LL;
    radar->detectNum = history.gps == 2 ? 1 : 0;
    auto& o = radar->detections[0];
    o.type = ESimOne_Obstacle_Type_Car;
    o.length = 4;
    o.width = 2;
    o.posX = 7;
    o.velX = -8;
    return history.failure != "blind";
}
bool GetGroundTruth(const char*, SimOne_Data_Obstacle* truth) {
    ++history.truth;
    truth->timestamp = history.failure == "no-bay" ? 50LL * (history.gps + 1) : 0;
    truth->obstacleSize = 1;
    auto& o = truth->obstacle[0];
    o.type = ESimOne_Obstacle_Type_Car;
    o.length = 4;
    o.width = 2;
    o.posX = 10;
    o.velX = -2;
    return true;
}
bool SetSignalLights(const char*, SimOne_Data_Signal_Lights*) {
    ++history.lamp;
    return history.failure != "lights";
}
bool SetDrive(const char*, SimOne_Data_Control* cmd) {
    history.drive.push_back(*cmd);
    return history.failure != "drive";
}
bool SaveEvaluationRecord() {
    ++history.save;
    return history.failure != "save";
}
bool TerminateSimOneAPI() {
    ++history.term;
    return history.failure != "close";
}
} // namespace SimOneAPI

int main() try {
    expect(exercise("") == 0 && history.wait == 5, "normal session");
    expect(history.released == std::vector<int>({1, 2, 3, 4}), "frame release mismatch");
    expect(history.drive.size() == 3 && history.lamp == 3 && history.gps == 3 && !history.truth &&
               !history.invalid && history.save == 1 && history.term == 1,
           "pause, counts, or unintended truth fallback");
    const auto& first = history.drive[0];
    expect(first.throttle > 0 && !first.brake && first.steering > 0 && first.timestamp == 100,
           "lane input to signed steering and throttle");
    for (int i : {1, 2})
        expect(history.drive[i].brake == 1 && !history.drive[i].throttle, "radar AEB or GPS loss");
    for (auto flag : {"map", "blind"}) {
        expect(exercise(flag) == 2 && history.drive.size() == 3, "all frames unusable");
        for (const auto& u : history.drive)
            expect(u.brake == 1 && !u.throttle, "invalid input did not hold");
    }
    expect(exercise("", {"test", "--truth"}) == 0 && history.truth == 2 &&
               history.drive.size() == 3 && history.drive.front().brake == 1,
           "ground truth path");
    for (auto flag : {"lights", "drive", "empty", "save", "close"}) {
        expect(exercise(flag) == 2 && history.save == 1 && history.term == 1, "false success or cleanup");
        if (history.failure == "lights" || history.failure == "drive")
            expect(history.released.size() == 2 && history.drive.size() == 1, "extra output after failure");
        if (history.failure == "lights")
            expect(!history.drive.front().throttle && history.drive.front().brake == 1, "lamp failure");
    }
    for (auto flag : {"init", "evaluation", "load", "wait", "unknown"}) {
        expect(exercise(flag) == 1 && history.drive.empty(), "failed setup moved");
        expect(history.term == (history.failure == "init" ? 0 : 1), "missing termination");
        expect(history.save == (history.failure == "init" || history.failure == "evaluation" ? 0 : 1),
               "failed setup saved wrong number of times");
    }
    expect(exercise("", {"test", "--truth", "--camera", "front"}) == 1 && !history.init,
           "conflicting input options reached runtime");
    expect(exercise("", {"test", "--truth", "--port", "23800"}) == 0 && history.port == 23800,
           "explicit bridge port ignored");
    for (const auto* invalid : {"0", "65536", "-1", "23a", "23789 "})
        expect(exercise("", {"test", "--port", invalid}) == 1 && history.init == 0,
               "malformed port reached SDK");
    expect(exercise("repeat") == 1 && history.drive.size() == 1 &&
               history.term == 1 && history.released == std::vector<int>({1, 2, 2}),
           "two commands for one frame or missing termination");
    expect(exercise("offroute") == 2 && history.drive.front().brake == 1,
           "all frames off route reported success");
    expect(exercise("", {"test", "--truth", "--parking"}) == 2,
           "incomplete APA mission reported success");
    expect(exercise("no-bay", {"test", "--truth", "--parking"}) == 2 &&
               history.wait >= 161 && history.wait < 170 && history.save == 1 && history.term == 1 &&
               !history.drive.empty() && history.drive.back().brake == 1 &&
               history.released.back() == history.wait,
           "infeasible APA did not brake, release frame and close session");
    std::cout << "PASS frame synchronization, perception to control, stop and fault cleanup\n";
    return 0;
} catch (const std::exception& ex) {
    std::cerr << ex.what() << '\n';
    return 1;
}
