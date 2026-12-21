#pragma once
#include "SimOneHDMapAPI.h"
#include <cmath>
#include <stdexcept>

// Request lane-relative, not road-relative coordinates from the real SDK.
inline void SampleGetLaneST(const SSD::SimString& lane, const SSD::SimPoint3D& point, double& s, double& t) {
    if (lane.Empty() || !SimOneAPI::GetLaneST(lane, point, s, t) || !std::isfinite(s) || !std::isfinite(t))
        throw std::runtime_error("cannot project point into historical lane");
}
