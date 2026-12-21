#pragma once

#include "adas/types.hpp"
#include <algorithm>
#include <locale>
#include <sstream>
#include <string>

// Value-only checks shared by the HD-map adapter and offline contracts.
// This layer does not instantiate SSD types or import any simulator DLL.
namespace adas::mapping {
inline bool finitePoint(Vec p) {
    return std::isfinite(p.x) && std::isfinite(p.y);
}

inline std::optional<double> speedLimit(const std::string& text, const std::string& unitName) {
    double value;
    std::istringstream input(text);
    input.imbue(std::locale::classic());
    if (!(input >> value) || !std::isfinite(value) || value <= 0)
        return {};
    input >> std::ws;
    if (!input.eof())
        return {}; // A numeric prefix is not a valid sign.
    if (unitName.empty() || unitName == "km/h" || unitName == "kmh" || unitName == "kph" ||
        unitName == "kmph")
        value /= 3.6;
    else if (unitName == "mph")
        value *= 0.44704;
    else if (unitName != "m/s")
        return {};
    return value > 0 && std::isfinite(value) ? std::optional<double>(value) : std::nullopt;
}

inline std::optional<Bay> rectangle(Vec a, Vec b, Vec c, Vec d) {
    if (!finitePoint(a) || !finitePoint(b) || !finitePoint(c) || !finitePoint(d))
        return {};
    const Vec u = a - b, v = d - a;
    const double x = norm(u), y = norm(v);
    if (!(x > 0 && y > 0) || !std::isfinite(x * y) || std::abs(dot(u, v)) > 0.10 * x * y ||
        norm((b + d) - (a + c)) > 0.25)
        return {};
    const Vec axis = x > y ? u : v;
    const Vec center = (a + b + c + d) * 0.25;
    if (!finitePoint(center))
        return {};
    return Bay{center, std::atan2(axis.y, axis.x), std::max(x, y), std::min(x, y)};
}

inline bool onSide(Vec point, Vec middle, Vec tangent, Vec forward, int side) {
    return finitePoint(point) && finitePoint(middle) && finitePoint(tangent) &&
           finitePoint(forward) && (side == 1 || side == -1) &&
           dot(tangent, forward) > 0.85 * norm(tangent) * norm(forward) &&
           side * dot(middle - point, left(forward)) > 0;
}

class GoverningLight {
    int best_ = -1;
    Light phase_ = Light::None;

  public:
    void consider(bool successor, bool matchesBar, bool nextForEgo, Light state) {
        int rank = (successor ? 4 : 0) + (matchesBar ? 2 : 0) + (nextForEgo ? 1 : 0);
        if (rank > best_) {
            best_ = rank;
            phase_ = state;
        } else if (rank == best_ && state != phase_)
            phase_ = Light::Unknown;
    }
    Light result(bool hasLights) const {
        return best_ < 0 && hasLights ? Light::Unknown : phase_;
    }
};
} // namespace adas::mapping
