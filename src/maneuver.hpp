#pragma once
#include "traffic.hpp"

namespace adas {
// A temporary offset on the original route. No navigation points are discarded.
struct Maneuver {
    enum class Phase { Follow, Signal, Shift, Abort };
    Phase phase = Phase::Follow;
    double lane = 0, goal = 0, start = 0, span = 0, origin = 0;
    double signalSince = 0, centeredSince = inf, passedAt = 0;
    int direction = 0;
    bool permanent = false, waiting = false, escaping = false;
    int servedRequest = 0;
    double servedEnd = -inf, pendingEnd = -inf;
    double dodge = 0, dodgeUntil = -inf;
    bool endIsNew = true;
    bool active() const { return phase == Phase::Shift || phase == Phase::Abort; }
    double offset(double s) const;
    bool clearsStatic(const Track&, Projection, double heading, const Config&) const;
    void plan(const Frame&, const Traffic&, const Config&, Projection, double remaining, bool conflict);
};
} // namespace adas
