// Offline only. The production session reads SDK structures here and sends
// real SimOne_Data_Control values into a numerical plant. No SDK library or
// platform process is linked. The map and perception are synthetic fixtures.
#include "adas/simone_map.hpp"
#include "world.hpp"
#include <SimOneEvaluationAPI.h>
#include <SimOnePNCAPI.h>
#include <SimOneSensorAPI.h>
#include <SimOneServiceAPI.h>

namespace {
using namespace adas;
using test::check;
constexpr double period = 0.05;
constexpr double followSpeed = 20. / 3.6;
enum class Trial { Lane, Emergency, Follow, Park };

struct Plant {
    Trial trial;
    Config c;
    Ego ego;
    test::Map road;
    Bay spot{{0, -5.9}, pi / 2, 5.6, 2.7};
    std::vector<Object> objects;
    SimOne_Data_Control cmd{};
    int limit, frames = 0, sent = 0, released = 0, lights = 0, samples = 0, saves = 0, closed = 0;
    int reversals = 0, fullStops = 0;
    bool reversed = false, sync = true;
    double steering = 0, yawRate = 0, clearance = inf, lateral2 = 0, peak = 0, station = 0;
    double first = inf, held = 0, dwell = 0, longest = 0, gapError = 0, speedError = 0;

    explicit Plant(Trial t) : trial(t), road(t == Trial::Lane ? 180 : 520, t == Trial::Lane ? 88 : 0),
                              limit(0) {
        switch (trial) {
        case Trial::Lane:
            ego = {{0, -0.1}, 0.025, 8};
            limit = 700;
            break;
        case Trial::Emergency:
            ego.speed = 10;
            limit = 180;
            break;
        case Trial::Follow:
            ego.speed = followSpeed;
            limit = 720;
            break;
        case Trial::Park:
            ego = {{-19, -0.03}, 0.012, 0};
            limit = 2100;
            break;
        }
    }
    long long stamp() const { return 50LL * frames; }
    double time() const { return (frames - 1) * period; }
    void observe() {
        objects.clear();
        const double t = time();
        if (trial == Trial::Emergency) {
            objects.push_back({{5 + 8 * t, 3.6}, {8, 0}});
            if (t < 5)
                objects.push_back({{16, 0}, {}});
        }
        if (trial == Trial::Follow && t < 32) {
            objects.push_back({{30 + followSpeed * t, 0}, {followSpeed, 0}});
            if (t >= 28) {
                const double gap = objects.front().pos.x - 2.25 - ego.pos.x - c.front;
                gapError = std::max(gapError, std::abs(gap - c.queueGap - c.headway * followSpeed));
                speedError = std::max(speedError, std::abs(ego.speed - followSpeed));
            }
        }
        if (trial == Trial::Park)
            for (double x : {-2.7, 2.7})
                objects.push_back({{x, -5.9}, {}, pi / 2});
    }
    // Decode the SDK command independently of the production output converter.
    void advance() {
        check(sent == frames && lights == frames && released == frames && sync, "frame exchange");
        check(cmd.timestamp == stamp() && cmd.throttleMode == ESimOne_Throttle_Mode_Percent &&
                  cmd.steeringMode == ESimOne_Steering_Mode_Percent &&
                  cmd.brakeMode == ESimOne_Brake_Mode_Percent, "wrong timestamp or actuator mode");
        check(cmd.throttle >= 0 && cmd.throttle <= 1 && cmd.brake >= 0 && cmd.brake <= 1 &&
                  cmd.throttle * cmd.brake == 0 && std::abs(cmd.steering) <= 1, "pedal/steering range");
        const bool reverse = cmd.gear == ESimOne_Gear_Mode_Reverse;
        check(reverse || cmd.gear == ESimOne_Gear_Mode_Drive, "gear");
        if (reverse != reversed) {
            check(std::abs(ego.speed) < 0.01 && cmd.brake == 1, "moving gear change");
            ++reversals;
            reversed = reverse;
        }
        const double angle = -cmd.steering * c.maxSteer;
        check(std::abs(angle - steering) <= period * c.steerRate + 1e-6, "steering slew");
        steering = angle;
        if (cmd.brake == 1) {
            first = std::min(first, time());
            ++fullStops;
        }
        const double h = period / 4;
        const double initialYaw = ego.yaw;
        for (int j = 1; j <= 4; ++j) {
            const double v = std::abs(ego.speed);
            const double next = std::max(0., v + (cmd.throttle * c.maxAccel - cmd.brake * c.maxBrake) * h);
            const double ds = (reverse ? -1 : 1) * (v + next) * h / 2;
            const double dYaw = ds * std::tan(angle) / c.wheelbase;
            ego.pos = ego.pos + unit(ego.yaw + dYaw / 2) * ds;
            ego.yaw = wrap(ego.yaw + dYaw);
            ego.speed = reverse ? -next : next;
            for (auto o : objects) {
                o.pos = o.pos + o.vel * (j * h);
                clearance = std::min(clearance, test::clearance(ego, c, o));
                check(clearance > 0, "vehicle contact");
            }
        }
        yawRate = wrap(ego.yaw - initialYaw) / period;
        if (trial == Trial::Emergency && time() < 5 && ego.speed < 0.04 && cmd.throttle == 0)
            held += period;
        if (trial == Trial::Lane) {
            auto p = road.path.project(ego.pos, station - 2, station + 5);
            station = p.s;
            peak = std::max(peak, std::abs(p.d));
            lateral2 += p.d * p.d;
        }
        if (trial == Trial::Park) {
            auto center = ego.pos + unit(ego.yaw) * ((c.front - c.rear) / 2);
            bool inside = std::abs(ego.speed) < 0.01 && norm(center - spot.center) < 0.5 &&
                          std::abs(wrap(ego.yaw - spot.yaw)) < 0.04;
            dwell = inside ? dwell + period : 0;
            longest = std::max(longest, dwell);
        }
    }
    void verify() const {
        check(sent == limit && released == limit && samples == limit && closed == 1 && saves == 1,
              "incomplete session");
        std::cout << "frames=" << limit << " sends=" << sent << " releases=" << released;
        if (trial == Trial::Lane) {
            double rms = std::sqrt(lateral2 / limit);
            std::cout << " LKA station_m=" << station << " rmse_m=" << rms << " peak_m=" << peak
                      << " end_m_s=" << ego.speed << '\n';
            check(std::abs(road.path.length() - station) < 0.12 && rms <= 0.15 && peak <= 0.30 &&
                      std::abs(ego.speed) < 0.01, "LKA did not track and stop");
        } else if (trial == Trial::Emergency) {
            std::cout << " AEB full_brake_s=" << first << " held_s=" << held
                      << " min_sep_m=" << clearance << " resumed_m_s=" << ego.speed << '\n';
            check(first <= 0.1 && held > 1 && ego.speed > 4, "emergency stop/restart");
        } else if (trial == Trial::Follow) {
            std::cout << " ACC speed_error_m_s=" << speedError << " gap_error_m=" << gapError
                      << " min_sep_m=" << clearance << " resumed_m_s=" << ego.speed << '\n';
            check(fullStops == 0 && speedError < 0.45 && gapError < 0.5 && clearance > 10 &&
                      ego.speed > followSpeed + 1, "follow/departure");
        } else {
            const auto error = norm(ego.pos - Vec{26, 0});
            std::cout << " APA shifts=" << reversals << " dwell_s=" << longest
                      << " min_sep_m=" << clearance << " exit_m=" << error
                      << " exit_yaw_rad=" << ego.yaw << '\n';
            check(reversals == 2 && !reversed && longest >= 10 && error < 0.1 &&
                      std::abs(ego.yaw) < 0.04 && std::abs(ego.speed) < 0.01, "APA incomplete");
        }
    }
};
std::unique_ptr<Plant> sim;
} // namespace

namespace adas::simone {
struct Map::Data {};
Map::Map(std::string, bool parking, const Config& c) : data_(std::make_unique<Data>()) {
    check(parking == (sim->trial == Trial::Park), "wrong mission");
    sim->c = c;
}
Map::~Map() = default;
bool Map::load(int seconds) { return seconds == 20; }
bool Map::update(Driver& driver, Frame& f, double) {
    if (sim->trial == Trial::Park) {
        for (const auto& o : sim->objects)
            f.bays.push_back({o.pos, o.yaw, sim->spot.length, sim->spot.width});
        f.bays.push_back(sim->spot);
        f.parkingExit = Ego{{26, 0}, 0, 0};
        return true;
    }
    f.road.limit = sim->trial == Trial::Follow ? 11.15 : 10.1;
    return sim->frames != 1 || driver.setRoute(sim->road.samples);
}
} // namespace adas::simone

namespace SimOneAPI {
bool InitSimOneAPI(const char*, bool sync, const char*, int, void (*)(), void (*)(), int) { return sync; }
const char* GetVersion() { return "OFFLINE closed-loop fixture"; }
void SetDriverName(const char*, const char*) {}
bool InitEvaluationServiceWithLocalData(const char*, bool) { return true; }
bool SetDriveMode(const char*, ESimOne_Drive_Mode mode) { return mode == ESimOne_Drive_Mode_API; }
int Wait() {
    if (sim->frames)
        sim->advance();
    if (++sim->frames <= sim->limit)
        sim->observe();
    return sim->frames;
}
ESimOne_Case_Status GetCaseRunStatus() {
    return sim->frames <= sim->limit ? ESimOne_Case_Status_Running : ESimOne_Case_Status_Stop;
}
void NextFrame(int id) {
    ++sim->released;
    sim->sync = sim->sync && id == sim->released && sim->sent == id;
}
bool GetGps(const char*, SimOne_Data_Gps* gps) {
    auto& e = sim->ego;
    gps->timestamp = sim->stamp();
    gps->posX = static_cast<float>(e.pos.x);
    gps->posY = static_cast<float>(e.pos.y);
    gps->oriZ = static_cast<float>(e.yaw);
    gps->velX = static_cast<float>(e.speed * std::cos(e.yaw));
    gps->velY = static_cast<float>(e.speed * std::sin(e.yaw));
    gps->wheelSpeedRL = gps->wheelSpeedRR = static_cast<float>(std::abs(e.speed));
    gps->imuData.angVelZ = static_cast<float>(sim->yawRate);
    return true;
}
bool GetSensorDetections(const char*, const char* id, SimOne_Data_SensorDetections* data) {
    if (std::string(id) != "fusion")
        return false;
    ++sim->samples;
    data->timestamp = sim->stamp();
    data->objectSize = 0;
    for (const auto& o : sim->objects) {
        auto& d = data->objects[data->objectSize++];
        d = {};
        d.type = ESimOne_Obstacle_Type_Car;
        d.posX = static_cast<float>(o.pos.x);
        d.posY = static_cast<float>(o.pos.y);
        d.velX = static_cast<float>(o.vel.x);
        d.velY = static_cast<float>(o.vel.y);
        d.oriZ = static_cast<float>(o.yaw);
        d.width = static_cast<float>(o.width);
        d.length = static_cast<float>(o.length);
    }
    return true;
}
bool GetSensorLaneInfo(const char*, const char*, SimOne_Data_LaneInfo*) { return false; }
bool GetSensorConfigurations(const char*, SimOne_Data_SensorConfigurations*) { return false; }
bool GetRadarDetections(const char*, const char*, SimOne_Data_RadarDetection*) { return false; }
bool GetGroundTruth(const char*, SimOne_Data_Obstacle*) { return false; }
bool SetSignalLights(const char*, SimOne_Data_Signal_Lights* lamp) {
    ++sim->lights;
    return lamp->timestamp == sim->stamp();
}
bool SetDrive(const char*, SimOne_Data_Control* u) {
    sim->cmd = *u;
    return ++sim->sent == sim->frames;
}
bool SaveEvaluationRecord() { return ++sim->saves == 1; }
bool TerminateSimOneAPI() { return ++sim->closed == 1; }
} // namespace SimOneAPI

int main() try {
    std::cout << "OFFLINE SDK structures, synthetic map, fusion targets and vehicle (50 ms)\n";
    for (auto trial : {Trial::Lane, Trial::Emergency, Trial::Follow, Trial::Park}) {
        sim = std::make_unique<Plant>(trial);
        std::vector<std::string> args{"offline", "--sensor", "fusion"};
        if (trial == Trial::Park)
            args.push_back("--parking");
        std::vector<char*> argv;
        for (auto& arg : args)
            argv.push_back(arg.data());
        check(adas::simone::runSession(static_cast<int>(argv.size()), argv.data()) == 0, "session failed");
        sim->verify();
    }
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
