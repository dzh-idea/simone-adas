#pragma once

#include "adas/types.hpp"

namespace adas {

// Sensor observations use rear-axle axes at their own measurement time.
// update() returns lateral and heading errors of the car relative to the lane.
class Sensing {
  public:
    LaneEstimate update(Frame& f);

  private:
    LaneEstimate estimate_;
    double lastTime_ = -inf;
    double lastLine_ = -inf;
};

} // namespace adas
