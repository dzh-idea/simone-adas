#include "adas/simone_map.hpp"
#include "adas/simone_conversion.hpp"

#include <algorithm>
#include <charconv>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <string>

#include <SimOneEvaluationAPI.h>
#include <SimOnePNCAPI.h>
#include <SimOneSensorAPI.h>
#include <SimOneServiceAPI.h>

namespace {
using namespace adas;
namespace api = SimOneAPI;

using simone::Axes;
using simone::Mount;

Axes parseAxes(const std::string& value) {
    if (value == "world")
        return Axes::World;
    if (value == "body")
        return Axes::Body;
    if (value == "sensor")
        return Axes::Sensor;
    throw std::runtime_error("Expected world, body or sensor");
}

struct Options {
    std::string vehicle = "0", host = "127.0.0.1", camera = "camera1", config, log;
    std::vector<std::string> radars;
    bool truth = false, parking = false;
    int merge = 0;
    int port = 23789;
    Axes lines = Axes::World, targets = Axes::Sensor;
    bool radarRelative = true;
    double objectScale = 1.;

    Options(int argc, char** argv) {
        bool sensorSet = false, cameraSet = false, radarSet = false;
        for (int i = 1; i < argc; ++i) {
            const std::string key = argv[i];
            if (key == "--truth") {
                truth = true;
                continue;
            }
            if (key == "--parking") {
                parking = true;
                continue;
            }
            if (++i >= argc)
                throw std::runtime_error("Missing value: " + key);
            const std::string value = argv[i];
            if (value.empty())
                throw std::runtime_error("Empty value: " + key);
            if (key == "--vehicle")
                vehicle = value;
            else if (key == "--host")
                host = value;
            else if (key == "--port") {
                const auto end = value.data() + value.size();
                const auto result = std::from_chars(value.data(), end, port);
                if (result.ec != std::errc{} || result.ptr != end || port < 1 || port > 65535)
                    throw std::runtime_error("BridgeIO port must be an integer in [1, 65535]");
            } else if (key == "--config")
                config = value;
            else if (key == "--log")
                log = value;
            else if (key == "--sensor") {
                camera = value;
                sensorSet = true;
            } else if (key == "--camera") {
                camera = value;
                cameraSet = true;
            } else if (key == "--radar") {
                if (std::find(radars.begin(), radars.end(), value) != radars.end())
                    throw std::runtime_error("Duplicate radar ID");
                radars.push_back(value);
                radarSet = true;
            } else if (key == "--lane-frame")
                lines = parseAxes(value);
            else if (key == "--radar-frame")
                targets = parseAxes(value);
            else if (key == "--object-speed" && value == "kmh")
                objectScale = 1. / 3.6;
            else if (key == "--object-speed" && value == "mps")
                objectScale = 1.;
            else if (key == "--radar-velocity" && value == "relative")
                radarRelative = true;
            else if (key == "--radar-velocity" && value == "absolute")
                radarRelative = false;
            else if (key == "--merge" && value == "left")
                merge = 1;
            else if (key == "--merge" && value == "right")
                merge = -1;
            else
                throw std::runtime_error("Unknown option or value: " + key);
        }
        if (!truth && !sensorSet && !radarSet)
            radars.push_back("radar1");
        if ((sensorSet && cameraSet) || (truth && (sensorSet || cameraSet || radarSet)) ||
            (merge && parking))
            throw std::runtime_error("Conflicting sensor or mission options");
    }
};

struct Session {
    bool evaluation = false;
    bool closed = false;
    bool close() {
        closed = true;
        const bool saved = !evaluation || api::SaveEvaluationRecord();
        const bool ended = api::TerminateSimOneAPI();
        if (!saved)
            std::cerr << "Evaluation save failed\n";
        if (!ended)
            std::cerr << "Termination failed\n";
        return saved && ended;
    }
    ~Session() {
        if (!closed)
            close();
    }
};

struct FrameGuard {
    int frame;
    ~FrameGuard() { api::NextFrame(frame); }
};

struct Inputs {
    std::unique_ptr<SimOne_Data_Obstacle> truth;
    SimOne_Data_SensorDetections detections{};
    SimOne_Data_RadarDetection radar{};
    std::optional<Mount> cameraMount;
    std::vector<std::optional<Mount>> mounts;

    explicit Inputs(const Options& o) {
        if (o.truth)
            truth = std::make_unique<SimOne_Data_Obstacle>();
        if (o.lines != Axes::Sensor)
            cameraMount = Mount{};
        mounts.resize(o.radars.size());
        if (o.targets != Axes::Sensor)
            for (auto& m : mounts)
                m = Mount{};
    }

    void configure(const Options& o) {
        if (cameraMount &&
            std::all_of(mounts.begin(), mounts.end(), [](const auto& m) { return m.has_value(); }))
            return;
        SimOne_Data_SensorConfigurations list{};
        if (!api::GetSensorConfigurations(o.vehicle.c_str(), &list))
            return;
        if (!cameraMount)
            cameraMount = simone::mount(list, o.camera);
        for (std::size_t i = 0; i < mounts.size(); ++i)
            if (!mounts[i])
                mounts[i] = simone::mount(list, o.radars[i]);
    }

    bool read(const Options& o, const SimOne_Data_Gps& gps, Frame& f) {
        const char* vehicle = o.vehicle.c_str();
        const auto age = [&](long long t) { return simone::ageSeconds(gps.timestamp, t); };
        if (truth) {
            if (!api::GetGroundTruth(vehicle, truth.get()))
                return false;
            const double dt = age(truth->timestamp);
            if (!(dt >= 0 && dt <= 0.15) ||
                !simone::translate(f.objects, truth->obstacle, truth->obstacleSize, f.ego, Axes::World,
                                   {}, o.objectScale, false, true))
                return false;
            for (auto& object : f.objects) {
                object.pos = object.pos + object.vel * dt + object.acc * (0.5 * dt * dt);
                object.vel = object.vel + object.acc * dt;
            }
            return true;
        }

        configure(o);
        auto& s = f.sensors.emplace();
        simone::readMotion(s, gps, f.ego.speed);
        const Ego ego{f.ego.pos, f.ego.yaw, s.speed};
        const auto capture = [&](double t) { return simone::atCapture(ego, s.yawRate, t); };
        s.cameraOK = api::GetSensorDetections(vehicle, o.camera.c_str(), &detections);
        s.cameraAge = s.cameraOK ? age(detections.timestamp) : inf;
        if (s.cameraAge >= 0 && s.cameraAge <= 0.15) {
            const auto cameraPose = capture(s.cameraAge);
            s.cameraOK = simone::translate(s.camera, detections.objects, detections.objectSize,
                                           cameraPose, Axes::World, {}, o.objectScale, false);
            SimOne_Data_LaneInfo lines{};
            if (cameraMount && api::GetSensorLaneInfo(vehicle, o.camera.c_str(), &lines) &&
                age(lines.timestamp) >= 0 && age(lines.timestamp) <= 0.15) {
                s.lineAge = age(lines.timestamp);
                const Ego observed = capture(*s.lineAge);
                s.leftLine = simone::boundary(lines.l_Line, o.lines, *cameraMount, observed, observed);
                s.rightLine = simone::boundary(lines.r_Line, o.lines, *cameraMount, observed, observed);
                // Measured solid lines can veto, but cannot grant, a map permission.
                const auto solid = [](ESimOne_Boundary_Type t) {
                    return t != ESimOne_Boundary_Type_none && t != ESimOne_Boundary_Type_broken &&
                           t != ESimOne_Boundary_Type_broken_broken;
                };
                if (solid(lines.l_Line.lineType))
                    f.road.canLeft = false;
                if (solid(lines.r_Line.lineType))
                    f.road.canRight = false;
            }
        } else
            s.cameraOK = false;

        s.radarOK = false;
        s.radarAge = inf;
        bool incomplete = false;
        for (std::size_t i = 0; i < mounts.size(); ++i) {
            if (!mounts[i] || !api::GetRadarDetections(vehicle, o.radars[i].c_str(), &radar)) {
                incomplete = true;
                continue;
            }
            const double dt = age(radar.timestamp);
            std::vector<Object> scan;
            if (!(dt >= 0 && dt <= 0.15) ||
                !simone::translate(scan, radar.detections, radar.detectNum, capture(dt), o.targets,
                                   *mounts[i], 1., o.radarRelative)) {
                incomplete = true;
                continue;
            }
            s.radarOK = true;
            if (mounts.size() == 1) {
                s.radarAge = dt;
                s.radar = std::move(scan);
            } else {
                simone::appendScan(s.radar, scan, capture(dt), ego, dt);
                s.radarAge = 0;
            }
        }
        if (incomplete || !s.cameraOK) {
            // A missing side/rear sensor must not be interpreted as free space.
            f.road.canLeft = f.road.canRight = false;
            if (o.parking)
                s.cameraOK = s.radarOK = false;
        }
        return s.imuOK && (s.cameraOK || s.radarOK);
    }
};

bool submit(const char* vehicle, Command& u, const Config& c, long long timestamp) {
    auto out = simone::control(u, c, timestamp);
    SimOne_Data_Signal_Lights lamps{};
    lamps.timestamp = timestamp;
    if (u.hazards)
        lamps.signalLights = ESimOne_Signal_Light_DoubleFlash;
    else if (u.left)
        lamps.signalLights = ESimOne_Signal_Light_LeftBlinker;
    else if (u.right)
        lamps.signalLights = ESimOne_Signal_Light_RightBlinker;
    if (out.brake > 0)
        lamps.signalLights |= ESimOne_Signal_Light_BrakeLight;
    if (u.gear == Gear::Reverse)
        lamps.signalLights |= ESimOne_Signal_Light_BackDrive;
    const bool lightOK = api::SetSignalLights(vehicle, &lamps);
    if (!lightOK) {
        std::cerr << "SetSignalLights failed\n";
        u.throttle = 0;
        u.brake = 1;
        u.left = u.right = false;
        u.hazards = true;
        out = simone::control(u, c, timestamp);
    }
    const bool driveOK = api::SetDrive(vehicle, &out);
    if (!driveOK)
        std::cerr << "SetDrive failed\n";
    return driveOK && lightOK;
}

void record(std::ostream& dst, int id, const Frame& f, const Command& u, const Telemetry& t) {
    dst << id << ',' << f.time << ',' << f.gpsOK << ',' << f.objectsOK << ',' << f.mapOK << ','
        << f.ego.pos.x << ',' << f.ego.pos.y << ',' << f.ego.yaw << ',' << f.ego.speed << ','
        << t.progress << ',' << t.lateral << ',' << t.heading << ',' << t.gap << ',' << t.collisionTime
        << ',' << t.limit << ',' << f.road.signDistance << ',' << f.road.nextLimit << ','
        << f.road.lineDistance << ',' << static_cast<int>(f.road.light) << ',' << f.road.exitDistance
        << ',' << f.road.canLeft << ',' << f.road.canRight << ',' << f.road.laneEnd << ',' << t.stalled
        << ',' << t.state << ',' << t.emergency << ',' << t.conflict << ',' << t.offset << ',' << t.target
        << ',' << u.steer << ',' << u.throttle << ',' << u.brake << ','
        << (u.gear == Gear::Reverse ? "R" : "D") << ',' << u.left << ',' << u.right << ',' << u.hazards
        << ',' << t.done << ',' << t.cameraLane << ',' << t.controlError << ',' << t.controlHeading;
    if (f.sensors) {
        const auto& s = *f.sensors;
        dst << ',' << s.cameraOK << ',' << s.radarOK << ',' << s.imuOK << ',' << s.cameraAge << ','
            << s.radarAge << ',' << s.leftLine.size() << ',' << s.rightLine.size() << ','
            << s.camera.size() << ',' << s.radar.size() << ',' << s.yawRate << ',' << s.speed;
    } else
        dst << ",,,,,,,,,,,";
    dst << '\n';
}

int run(const Options& opt) {
    const Config c = opt.config.empty() ? Config{} : Config::load(opt.config.c_str());
    std::ofstream log;
    if (!opt.log.empty()) {
        if (std::filesystem::exists(std::filesystem::u8path(opt.log)))
            throw std::runtime_error("Telemetry file already exists. Specify a new path.");
        log.open(std::filesystem::u8path(opt.log));
        if (!log)
            throw std::runtime_error("Cannot create telemetry file");
        log << std::setprecision(12)
            << "frame,time_s,gps_ok,objects_ok,map_ok,x_m,y_m,yaw_rad,speed_mps,"
               "progress_m,lateral_m,heading_rad,gap_m,ttc_s,limit_mps,sign_m,next_limit_mps,line_m,"
               "light,exit_m,left_ok,right_ok,lane_end_m,stalled_s,state,emergency,conflict,offset_m,"
               "target_mps,steer_rad,throttle,brake,gear,left,right,hazards,done,"
               "camera_lane,control_error_m,control_heading_rad,camera_ok,radar_ok,imu_ok,camera_age_s,"
               "radar_age_s,left_points,right_points,camera_objects,radar_objects,yaw_rate_rad_s,used_"
               "speed_mps\n";
    }

    const char* vehicle = opt.vehicle.c_str();
#ifdef ADAS_OFFLINE_FIXTURE
    std::cerr << "OFFLINE synthetic service, no network. Requested " << opt.host << ':' << opt.port
#else
    std::cerr << "Connecting to SimOne BridgeIO " << opt.host << ':' << opt.port
#endif
              << " vehicle=" << opt.vehicle << " frame-sync=on\n";
#ifdef ADAS_HAS_TIMED_INIT
    const bool initialized =
        api::InitSimOneAPIWithTimeOut(vehicle, true, opt.host.c_str(), opt.port, 15000);
#else
    const bool initialized = api::InitSimOneAPI(vehicle, true, opt.host.c_str(), opt.port);
#endif
    if (!initialized)
        throw std::runtime_error("Cannot initialize SimOne bridge. No offline fallback.");
    Session session;
    const auto* version = api::GetVersion();
    std::cout << "SimOne " << (version ? version : "unknown") << ", "
              << (opt.truth ? "ground truth" : opt.camera);
    for (const auto& id : opt.radars)
        std::cout << " + " << id;
    std::cout << '\n';
    api::SetDriverName(vehicle, "SimOne-ADAS");
    session.evaluation = api::InitEvaluationServiceWithLocalData(vehicle);
    if (!session.evaluation)
        throw std::runtime_error("Evaluation service unavailable");
    if (!simone::Map::load(20))
        throw std::runtime_error("HD map unavailable after 20 s");
    if (!api::SetDriveMode(vehicle, ESimOne_Drive_Mode_API))
        throw std::runtime_error("Cannot select API drive mode");

    Driver driver(c);
    simone::Map map(opt.vehicle, opt.parking, c);
    auto sensors = std::make_unique<Inputs>(opt);
    int merge = opt.merge;
    long long last = -1;
    bool outputFailure = false;
    bool observed = false, parked = false;
    int previousFrame = -1;
    unsigned running = 0, rejected = 0;
    for (;;) {
        const int id = api::Wait();
        const auto status = api::GetCaseRunStatus();
        if (status == ESimOne_Case_Status_Stop)
            break;
        if (id < 0)
            throw std::runtime_error("Wait failed");
        const FrameGuard guard{id};
        if (status == ESimOne_Case_Status_Pause)
            continue;
        if (status != ESimOne_Case_Status_Running)
            throw std::runtime_error("Unexpected simulator case status");

        if (id <= previousFrame)
            throw std::runtime_error("Repeated or regressing running frame ID");
        previousFrame = id;
        ++running;
        SimOne_Data_Gps gps{};
        Frame f;
        f.gpsOK = api::GetGps(vehicle, &gps) && !gps.isGPSLost && gps.timestamp > last &&
                  std::isfinite(gps.posX) && std::isfinite(gps.posY) && std::isfinite(gps.posZ) &&
                  std::isfinite(gps.oriZ) && std::isfinite(gps.velX) && std::isfinite(gps.velY);
        if (f.gpsOK) {
            last = gps.timestamp;
            f.ego = {{gps.posX, gps.posY}, gps.oriZ, dot({gps.velX, gps.velY}, unit(gps.oriZ))};
        }
        f.time = static_cast<double>(last) * 0.001;
        f.mapOK = map.update(driver, f, gps.posZ);
        f.objectsOK = f.gpsOK && sensors->read(opt, gps, f);
        f.road.merge = merge;
        auto cmd = driver.step(f);
        const auto& state = driver.telemetry();
        const std::string mode = state.state;
        if (f.gpsOK && f.mapOK && f.objectsOK && mode != "invalid-input" &&
            mode != "off-route" && mode != "no-route-or-reversing" && mode != "missing-stop-line")
            observed = true;
        else
            ++rejected;
        if (opt.parking)
            parked = state.done;
        if (!state.changing && state.offset * merge > 0.5 * f.road.laneWidth)
            merge = 0;
        if (!submit(vehicle, cmd, c, std::max(0LL, last)))
            outputFailure = true;
        if (log.is_open()) {
            record(log, id, f, cmd, state);
            if (!log)
                outputFailure = true;
        }
        if (state.failed) {
            std::cerr << "No feasible parking path within the configured search window\n";
            outputFailure = true; // The hold command and telemetry have already been submitted.
        }
        if (outputFailure)
            break;
    }
    std::cerr << "SimOne session running=" << running << " rejected=" << rejected
              << " last_id=" << previousFrame << '\n';
    if (opt.parking && !parked) {
        std::cerr << "Parking mission ended before completion\n";
        outputFailure = true;
    }
    if (!observed)
        std::cerr << "No valid running frame received\n";
    if (!session.close() || !observed)
        outputFailure = true;
    if (log.is_open() && !log.flush()) {
        std::cerr << "Telemetry write failed\n";
        outputFailure = true;
    }
    return outputFailure ? 2 : 0;
}
} // namespace

int adas::simone::runSession(int argc, char** argv) {
    try {
        return run(Options(argc, argv));
    } catch (const std::exception& e) {
        std::cerr << "simone_adas: " << e.what() << '\n';
        return 1;
    }
}
