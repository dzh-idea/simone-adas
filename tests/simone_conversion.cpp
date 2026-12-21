#include "adas/sensing.hpp"
#include "adas/simone_conversion.hpp"
#include <iostream>
#include <stdexcept>

using namespace adas;
using namespace adas::simone;
namespace {
void require(bool ok, const char* check) {
    if (!ok)
        throw std::runtime_error(check);
}

void missions() {
    SimOne_Data_WayPoints src{};
    require(!waypointsOf(src), "accepted empty waypoints");
    src.wayPointsSize = -1;
    require(!waypointsOf(src), "accepted negative waypoint count");
    src.wayPointsSize = static_cast<int>(std::size(src.wayPoints)) + 1;
    require(!waypointsOf(src), "accepted waypoint overflow");
    src.wayPointsSize = 4;
    src.wayPoints[2].posY = 2;
    src.wayPoints[3].posX = 10;
    const auto path = waypointsOf(src);
    require(path && path->size() == 3 && path->at(1).y == 2 && path->back().x == 10,
            "intermediate waypoint lost");
    src.wayPoints[2].posY = std::numeric_limits<float>::infinity();
    require(!waypointsOf(src), "partially invalid route accepted");
    int calls = 0;
    MissionWatch gate;
    const auto refresh = [&] { return ++calls != 2; };
    require(gate.update(0, false, refresh) && gate.update(0.5, false, refresh) && calls == 1,
            "missing initial plan or unnecessary queries");
    require(gate.update(1.0, true, refresh) && calls == 1, "plan switched while changing lanes");
    require(!gate.update(1.1, false, refresh) && !gate.update(2.0, false, refresh) && calls == 2,
            "stale route reused after refresh failure");
    require(gate.update(2.2, false, refresh) && calls == 3 &&
                !gate.update(1.9, false, refresh), "failed recovery or clock regression");
}

void conversions() {
    SimOne_Data_SensorConfigurations cfg{};
    cfg.dataSize = 1;
    auto& rear = cfg.data[0];
    rear.sensorId[0] = 'R';
    rear.x = -1;
    rear.yaw = static_cast<float>(pi);
    const auto m = mount(cfg, "R");
    require(m && !mount(cfg, "front"), "sensor calibration lookup");
    cfg.dataSize = static_cast<int>(std::size(cfg.data)) + 1;
    require(!mount(cfg, "R"), "sensor calibration array bound");

    SimOne_Data_Gps gps{};
    gps.imuData.angVelZ = 0.1f;
    gps.wheelSpeedRL = gps.wheelSpeedRR = 10;
    Frame frame;
    frame.time = 8;
    frame.ego = {{10, 20}, pi / 2, 10};
    auto& s = frame.sensors.emplace();
    readMotion(s, gps, frame.ego.speed);
    require(std::abs(s.yawRate - 0.1) < 1e-6 && s.speed == 10, "IMU yaw and wheel speed");
    require(std::abs(ageSeconds(8080, 8000) - 0.08) < 1e-6, "millisecond timer");

    SimOne_Data_LaneInfo lines{};
    for (int i = 0; i < 10; ++i) {
        lines.l_Line.linePoints[i] = {8.2f, 20.f + i, 0};
        lines.r_Line.linePoints[i] = {11.8f, 20.f + i, 0};
    }
    lines.l_Line.linePoints[11] = {std::numeric_limits<float>::quiet_NaN(), 0, 0};
    s.leftLine = boundary(lines.l_Line, Axes::World, {}, frame.ego, frame.ego);
    s.rightLine = boundary(lines.r_Line, Axes::World, {}, frame.ego, frame.ego);
    require(s.leftLine.size() == 10 && s.rightLine.size() == 10, "array padding and nonfinite points");
    require(norm(s.leftLine[5] - Vec{5, 1.8}) < 1e-5, "world to rear axle");
    const auto before = atCapture(frame.ego, 0, 0.1);
    auto delayed = boundary(lines.r_Line, Axes::World, {}, frame.ego, before);
    require(norm(delayed[0] - Vec{1, -1.8}) < 1e-5, "line retiming");

    SimOne_Data_SensorDetections camera{};
    auto& car = camera.objects[0];
    car.type = ESimOne_Obstacle_Type_Car;
    car.posX = 10;
    car.posY = 45;
    car.velY = 18;
    car.length = 4;
    car.width = 2;
    car.oriZ = static_cast<float>(pi / 2);
    camera.objects[1].type = ESimOne_Obstacle_Type_SpeedLimitSign;
    require(!translate(s.camera, camera.objects, -1, frame.ego, Axes::World, {}, 1, false),
            "negative count");
    require(!translate(s.camera, camera.objects, static_cast<int>(std::size(camera.objects)) + 1,
                       frame.ego, Axes::World, {}, 1, false),
            "excessive count");
    require(translate(s.camera, camera.objects, 2, frame.ego, Axes::World, {}, 1. / 3.6, false),
            "camera conversion");
    require(s.camera.size() == 1 && norm(s.camera[0].pos - Vec{25, 0}) < 1e-6 &&
                norm(s.camera[0].vel - Vec{-5, 0}) < 1e-6 && std::abs(s.camera[0].yaw) < 1e-6,
            "sign excluded, object speed scale, relative velocity and yaw");

    SimOne_Data_RadarDetection radar{};
    auto& track = radar.detections[0];
    track.type = ESimOne_Obstacle_Type_Car;
    track.posX = 12;
    track.velX = -5;
    track.oriZ = static_cast<float>(-pi);
    track.length = 4;
    track.width = 2;
    std::vector<Object> scan;
    require(translate(scan, radar.detections, 1, before, Axes::Sensor, *m, 1, true), "radar conversion");
    require(norm(scan[0].pos - Vec{-13, 0}) < 1e-5 && norm(scan[0].vel - Vec{5, 0}) < 1e-5,
            "rear radar rotation");
    appendScan(s.radar, scan, before, frame.ego, 0.1);
    appendScan(s.radar, scan, before, frame.ego, 0.1);
    require(s.radar.size() == 1 && norm(s.radar[0].pos - Vec{-12.5, 0}) < 1e-5,
            "multi-radar time alignment");

    Sensing filter;
    const auto lane = filter.update(frame);
    require(lane.valid && std::abs(lane.lateral) < 1e-5 && std::abs(lane.heading) < 1e-5,
            "lane extraction");
    require(frame.objectsOK && frame.objects.size() == 2 &&
                norm(frame.objects[0].vel - Vec{0, 5}) < 1e-5 &&
                norm(frame.objects[1].vel - Vec{0, 15}) < 1e-5,
            "world velocity reconstruction");
    frame.time += 0.05;
    s.cameraOK = false;
    s.radarOK = false;
    filter.update(frame);
    require(!frame.objectsOK && frame.objects.empty(), "loss of both sensors");

    Command u;
    u.gear = Gear::Reverse;
    u.throttle = 0.5;
    u.brake = 1.4;
    u.steer = 0.275;
    Config c;
    c.maxSteer = 0.55;
    Command corrupt = u;
    corrupt.brake = std::numeric_limits<double>::quiet_NaN();
    const auto safe = control(corrupt, c, 109);
    require(safe.brake == 1 && !safe.throttle && safe.steering == 0 &&
                safe.gear == ESimOne_Gear_Mode_Reverse, "non-finite control command");
    auto out = control(u, c, 110);
    require(out.throttle == 0 && out.brake == 1 && out.gear == ESimOne_Gear_Mode_Reverse &&
                out.steering == -0.5f && out.timestamp == 110 &&
                out.throttleMode == ESimOne_Throttle_Mode_Percent,
            "actuation units, sign and brake priority");
}
} // namespace

int main() {
    try {
        missions();
        conversions();
        std::cout << "SDK structure conversion checks passed (offline)\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
