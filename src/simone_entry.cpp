#include "adas/simone_map.hpp"

// Fixed C entry point at the process boundary. The compiler type-checks every
// vendor call inside this module against the selected SDK headers.
extern "C" __declspec(dllexport) int RunSimOneSession(int argc, char** argv) {
    return adas::simone::runSession(argc, argv);
}
