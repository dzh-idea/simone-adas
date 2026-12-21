#pragma once
#include "adas/route.hpp"
#include <memory>

namespace adas {
double ttc(double gap, double closing);
struct Telemetry {
    double progress = 0, lateral = 0, heading = 0, gap = inf, target = 0, stalled = 0;
    double offset = 0, limit = inf, collisionTime = inf;
    bool failed = false, done = false, emergency = false, conflict = false, changing = false;
    bool cameraLane = false;
    double controlError = 0, controlHeading = 0;
    const char* state = "init";
};
class Driver {
    struct State;
    Config config_;
    Route route_;
    std::unique_ptr<State> state_;
    Telemetry out_;
    Command roadStep(const Frame&, double dt);

  public:
    explicit Driver(Config config = {});
    ~Driver();
    Driver(Driver&&) noexcept;
    Driver& operator=(Driver&&) noexcept;
    bool setRoute(const std::vector<Vec>& path);
    void reset();
    Command step(const Frame&);
    const Telemetry& telemetry() const { return out_; }
};
} // namespace adas
