# Historical LKA replay

This directory preserves a comparison experiment. Its default implementation is a portable model of the observed decisions in a team competition file. The original code, helper package and simulator are external. No target in this directory controls a vehicle. Raw outputs can exceed valid actuator ranges or apply throttle and brake at the same time.

## Run from the project root

Use the [top-level build](../../README.md). The default `ADAS_BUILD_LEGACY=ON` adds the two programs below. These paths assume Ninja. With Visual Studio, insert `Release/` between `lka/` and the executable name and append `.exe`.

```sh
./build/legacy/lka/lka_replay --replay legacy/lka/examples/road.csv legacy/lka/examples/frames.csv
./build/legacy/lka/lka_compare --replay legacy/lka/examples/road.csv legacy/lka/examples/frames.csv
./build/legacy/lka/lka_compare --closed-loop --calibrated
```

- [road.csv](examples/road.csv) contains world-frame centerline points in meters. [frames.csv](examples/frames.csv) gives time, pose, speed, steering before the historical multiplier and two lane availability flags. Each object supplies `x:y:vx:vy:is_car` in world coordinates. Separate multiple objects with semicolons. Yaw is counterclockwise in radians. The recorded steering input is positive to the right.
- [history.cpp](src/history.cpp) preserves the nearest-object selection, frame counters, overrides and raw control outputs for comparison. The first ten raw decisions can be checked against the [snapshot](tests/expected.csv). The comparison process links the maintained driver. The maintained driver, offline demo and SDK client have no dependency on this experiment.
- The original two-argument steering helper is unavailable. Closed-loop tests use a proxy steering law on a constant-speed bicycle model. Calibration changes the proxy for this synthetic plant. It does not change the thresholds. Both the calibrated historical proxy and the current controller passed the nine test conditions.
- For a diagnostic failure, run `./build/legacy/lka/lka_replay --closed-loop` without calibration. It exits with status 1. The 14 m/s right turn on an 80 m radius exceeds both error thresholds. See the [comparison notes](../../docs/baseline.md).

## Optional private comparison

Authorized holders can pass `-DLKA_ARCHIVE_SOURCE=<absolute path to the original C++ file>` at configure time, using a separate build directory. The [CMake wrapper](CMakeLists.txt) verifies the exact file hash. [PrepareHistory.cmake](cmake/PrepareHistory.cmake) and [archive_binding.cpp](src/archive_binding.cpp) isolate the relevant decisions and introduce input guards. The original platform entry point is never run. A mismatched file stops configuration.

With a matching authorized x64 developer kit, `LKA_CHECK_SDK=ON` additionally checks historical imports using `SIMONE_SDK_ROOT` and the utility headers in `LKA_UTIL_ROOT`. This link check cannot recover a missing steering calibration. Keep generated private code and build artifacts outside any distribution.
