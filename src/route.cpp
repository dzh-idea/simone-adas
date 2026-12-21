#include "adas/route.hpp"
#include <algorithm>
#include <stdexcept>

namespace adas {
bool Route::replace(const std::vector<Vec>& candidate) {
    Route next;
    double length = 0;
    for (Vec p : candidate) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y))
            return false;
        if (!next.points_.empty()) {
            double ds = norm(p - next.points_.back());
            if (ds < 1e-4)
                continue;
            length += ds;
            if (!std::isfinite(length))
                return false;
        }
        next.points_.push_back(p);
        next.stations_.push_back(length);
    }
    if (length < 0.1)
        return false;
    *this = std::move(next);
    return true;
}

std::size_t Route::segment(double s) const {
    if (stations_.empty())
        throw std::logic_error("No route");
    auto i = std::upper_bound(stations_.begin(), stations_.end(), s) - stations_.begin();
    return std::clamp<std::size_t>(i, 1, points_.size() - 1) - 1;
}
Vec Route::at(double s, double offset) const {
    auto i = segment(s);
    Vec u = (points_[i + 1] - points_[i]) * (1 / (stations_[i + 1] - stations_[i]));
    return points_[i] + u * (s - stations_[i]) + left(u) * offset;
}
double Route::curvature(double s) const {
    Vec a = at(s) - at(s - 2), b = at(s + 2) - at(s);
    return 2 * dot(left(a), b) / std::max(1e-6, norm(a) * norm(b) * norm(a + b));
}
Projection Route::project(Vec p, double begin, double end) const {
    Projection result;
    double best = inf;
    // Extending the first and last tangent avoids folding rear traffic onto s=0.
    auto last = segment(end);
    for (auto i = segment(begin); i <= last; ++i) {
        double length = stations_[i + 1] - stations_[i];
        Vec u = (points_[i + 1] - points_[i]) * (1 / length);
        Vec diff = p - points_[i];
        double l = std::clamp(dot(diff, u), 0.0, length);
        Vec delta = diff - u * l;
        double sq = dot(delta, delta);
        if (sq < best) {
            best = sq;
            if ((!i && l == 0) || (i + 2 == points_.size() && l == length))
                l = dot(diff, u);
            result = {stations_[i] + l, dot(delta, left(u)), std::atan2(u.y, u.x)};
        }
    }
    return result;
}
} // namespace adas
