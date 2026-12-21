#pragma once

#include "adas/driver.hpp"
#include <string>

namespace adas::simone {
int runSession(int argc, char** argv);

// One mission per SDK connection. No SDK types leak into the core.
class Map {
    struct Data;
    std::unique_ptr<Data> data_;

  public:
    Map(std::string vehicle, bool parking, const Config& config);
    ~Map();
    static bool load(int timeoutSeconds);
    bool update(Driver&, Frame&, double z);
};
} // namespace adas::simone
