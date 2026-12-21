#pragma once
#include "adas/types.hpp"

namespace adas {
struct Projection {
    double s = 0, d = 0, yaw = 0;
};
class Route {
    std::vector<Vec> points_;
    std::vector<double> stations_;
    std::size_t segment(double s) const;

  public:
    bool replace(const std::vector<Vec>&);
    double length() const { return stations_.empty() ? 0 : stations_.back(); }
    Vec at(double s, double offset = 0) const;
    double curvature(double s) const;
    Projection project(Vec p, double begin = -inf, double end = inf) const;
};
} // namespace adas
