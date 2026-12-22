#pragma once
#include "adas/driver.hpp"

namespace adas {
struct Track {
    double s, d, longitudinal, lateral, accel, halfLength, halfWidth;
    Kind kind;
    double gap(const Config& c) const { return s - halfLength - c.front; }
    bool crossing() const;
    bool overlaps(double lane, const Config& c, double t = 0) const;
    bool entering(double lane, const Config& c) const;
};
struct PassRisk {
    double deceleration = 0;
    double offset = 0;
};
struct Traffic {
    std::vector<Track> tracks;
    double stop = inf; // distance from front to nearest conflict zone
    bool crosswalk = false, blockedExit = false, imminent = false;
    Traffic(const Frame&, const Config&, const Route&, Projection position);
    bool available(double lane, double speed, const Config&) const;
    PassRisk opposingRisk(double lane, const Frame&, const Config&) const;
    const Track* ahead(double lane, const Config&) const;
};
} // namespace adas
