// This module is only for compile / link inspection. The archived entry must
// never control a simulator. Only SimOne-ADAS provides the platform entry point.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <type_traits>
#include <utility>
#include <vector>
#include "SimOneServiceAPI.h"
#include "SimOnePNCAPI.h"
#include "SimOneHDMapAPI.h"
#include "SimOneSensorAPI.h"
#include "SimOneEvaluationAPI.h"
#include "UtilDriver.h"
#include "UtilMath.h"
#include "SampleGetNearMostLane.h"
#include "SampleGetLaneST.h"

namespace {
template <class Tool, class = void> struct HasPair : std::false_type {};
template <class Tool> struct HasPair<Tool, std::void_t<decltype(
    Tool::calculateSteering(std::declval<SSD::SimPoint3DVector&>(), std::declval<SimOne_Data_Gps*>()))>>
    : std::true_type {};

template <class Tool> struct SteeringAdapter {
    static double calculateSteering(SSD::SimPoint3DVector& path, SimOne_Data_Gps* gps) {
        if (!gps || path.size() < 2)
            throw std::invalid_argument("missing pose or route");
        if constexpr (HasPair<Tool>::value) {
            return Tool::calculateSteering(path, gps);
        } else {
            double heading{}, anticipation{};
            return Tool::calculateSteering(path, gps, heading, anticipation);
        }
    }
};
using BoundDriver = SteeringAdapter<UtilDriver>;
} // namespace

// Only this translation unit binds the two-argument historical call to the kit.
// The original file remains intact, including the unsafe control branches.
#define UtilDriver BoundDriver
#define main archived_simone_main
#include "archive_original.inc"
#undef main
#undef UtilDriver
