#include "adas/types.hpp"
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>

namespace adas {
void Config::validate() const {
    for (double v : {wheelbase, front, rear, width, maxSteer, steerRate, maxAccel, maxBrake, cruise,
                     headway, gap, comfort, lateral, queueGap, horizon, panicTime, mergeTime, signalTime,
                     lineMargin, clearTime, lookTime, kp, ki, kd, headingGain, parkSearchWindow})
        if (!(v > 0 && v <= 100))
            throw std::invalid_argument("Expected a finite positive vehicle or control parameter");
    if (parkShiftBudget != 2 && parkShiftBudget != 4)
        throw std::invalid_argument("Parking shift budget must be 2 or 4");
    if (maxSteer > 1.3 || maxBrake < comfort || front < wheelbase || queueGap < gap)
        throw std::invalid_argument("Inconsistent vehicle or control limits");
}

Config Config::load(const char* path) {
    if (!path || !*path)
        throw std::invalid_argument("Missing configuration path");
    std::ifstream input(std::filesystem::u8path(path));
    if (!input)
        throw std::runtime_error("Cannot open configuration");
    Config c;
    double budget = c.parkShiftBudget;
    std::map<std::string, double*> fields = {{"parkShiftBudget", &budget},
                                             {"wheelbase", &c.wheelbase},
                                             {"width", &c.width},
                                             {"parkSearchWindow", &c.parkSearchWindow},
                                             {"front", &c.front},
                                             {"rear", &c.rear},
                                             {"maxSteer", &c.maxSteer},
                                             {"steerRate", &c.steerRate},
                                             {"maxAccel", &c.maxAccel},
                                             {"maxBrake", &c.maxBrake},
                                             {"cruise", &c.cruise},
                                             {"headway", &c.headway},
                                             {"gap", &c.gap},
                                             {"comfort", &c.comfort},
                                             {"lateral", &c.lateral},
                                             {"signalTime", &c.signalTime},
                                             {"lineMargin", &c.lineMargin},
                                             {"clearTime", &c.clearTime},
                                             {"lookTime", &c.lookTime},
                                             {"queueGap", &c.queueGap},
                                             {"horizon", &c.horizon},
                                             {"panicTime", &c.panicTime},
                                             {"mergeTime", &c.mergeTime},
                                             {"kp", &c.kp},
                                             {"ki", &c.ki},
                                             {"kd", &c.kd},
                                             {"headingGain", &c.headingGain}};
    std::string line;
    while (std::getline(input, line)) {
        std::istringstream row(line.substr(0, line.find('#')));
        std::string key, tail;
        if (!(row >> key))
            continue;
        char eq;
        double value;
        if (!(row >> eq >> value) || eq != '=' || (row >> tail) || !fields.count(key) ||
            !std::isfinite(value) || value <= 0 || value > 100)
            throw std::runtime_error("Invalid or duplicate setting: " + key);
        *fields.at(key) = value;
        fields.erase(key);
    }
    if (input.bad())
        throw std::runtime_error("Cannot read configuration");
    if (std::floor(budget) != budget)
        throw std::runtime_error("Expected an integral shift budget");
    c.parkShiftBudget = static_cast<int>(budget);
    c.validate();
    return c;
}
} // namespace adas
