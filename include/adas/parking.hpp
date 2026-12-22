#pragma once

#include "adas/types.hpp"
#include <cstddef>

namespace adas {

// One instance per explicit parking mission. Reconstruct on case changes.
class Parking {
  public:
    enum class Phase { Search, Approach, Enter, Hold, Depart, Finish, Done, Infeasible };

    explicit Parking(Config config = {}) : config_(config) { config_.validate(); }
    Command step(const Frame& frame);
    bool failed() const { return phase_ == Phase::Infeasible; }
    bool done() const { return phase_ == Phase::Done; }
    Phase phase() const { return phase_; }
    const std::optional<Bay>& selected() const { return bay_; }

  private:
    struct Sample {
        Ego pose;
        double curvature; // d(yaw)/d(forward distance) in 1/m, even in reverse
        double s;         // accumulated distance in direction of travel
    };
    using Path = std::vector<Sample>;
    struct Leg {
        Path path;
        Phase phase;
        Gear gear;
    };
    Config config_;
    std::optional<Bay> bay_;
    std::optional<Ego> plannedExit_;
    std::vector<Leg> legs_;
    std::size_t current_ = 0;
    Phase phase_ = Phase::Search;
    Gear gear_ = Gear::Drive;
    double lastTime_ = -inf, steer_ = 0, stoppedSince_ = inf, heldSince_ = inf;
    double searchStart_ = inf;
    double lastAccel_ = 0;
    bool moving_ = false;

    bool plan(const Frame& f);
    Path connect(Ego a, Ego b) const;
    static Path reversed(const Path& path);
    bool occupied(const Frame& f) const;
    static Path arc(Ego start, double k, double length);
    static Sample project(const Path& path, Vec pos);
    static Sample interpolate(const Path& path, double s);
    bool clear(const Frame& f, const Path& path, double s, double speed) const;
    bool parked(const Ego& ego) const;
};

} // namespace adas
