#include "lka/history.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace lka {
Road::Road(std::vector<Point> path) : path_(std::move(path)), stations_{0.} {
    if (path_.size() < 2 || path_.size() > 8192)
        throw std::invalid_argument("a replay road needs 2..8192 distinct consecutive points");
    for (std::size_t i = 0; i < path_.size(); ++i) {
        const auto& p = path_[i];
        if (!(std::abs(p.x) <= 1.e7 && std::abs(p.y) <= 1.e7))
            throw std::invalid_argument("invalid road coordinates");
        if (i == 0)
            continue;
        const double length = std::hypot(p.x - path_[i - 1].x, p.y - path_[i - 1].y);
        if (length < 1.e-5)
            throw std::invalid_argument("coincident road points");
        stations_.push_back(stations_.back() + length);
    }
}
Projection Road::project(Point p) const {
    if (!(std::abs(p.x) <= 1.e7 && std::abs(p.y) <= 1.e7))
        throw std::invalid_argument("invalid projection input");
    double best = std::numeric_limits<double>::infinity();
    Projection out{};
    for (std::size_t i = 1; i < path_.size(); ++i) {
        const auto& a = path_[i - 1];
        const auto& b = path_[i];
        const auto dx = b.x - a.x, dy = b.y - a.y;
        const auto length = stations_[i] - stations_[i - 1];
        const auto along = std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / length, 0., length);
        const auto ex = p.x - a.x - dx * along / length;
        const auto ey = p.y - a.y - dy * along / length;
        const auto d2 = ex * ex + ey * ey;
        if (d2 < best) {
            best = d2;
            out = {stations_[i - 1] + along, (dx * ey - dy * ex) / length, std::atan2(dy, dx)};
        }
    }
    return out;
}
} // namespace lka
