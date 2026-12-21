#pragma once
#include "SimOneHDMapAPI.h"
#include <stdexcept>

// Local adapter. This is not the missing vendor sample.
inline SSD::SimString SampleGetNearMostLane(const SSD::SimPoint3D& point) {
    SSD::SimString lane;
    double s{}, t{}, roadS{}, roadT{};
    if (!SimOneAPI::GetNearMostLane(point, lane, s, t, roadS, roadT) || lane.Empty())
        throw std::runtime_error("cannot locate historical lane");
    return lane;
}
