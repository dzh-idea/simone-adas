# ADAS Algorithms and Closed-Loop Vehicle Simulation with SimOne

How should a car keep its lane while the lead vehicle cuts in, brakes, or clears the road? This C++17 project uses one control loop to coordinate lane keeping, emergency braking, adaptive cruise and automated parking. Run all four with a local bicycle model, then inspect the commands that produced each maneuver. The optional Windows x64 adapter connects the controller to an authorized SimOne installation.

I led lane-keeping control in a four-person competition team. My main design problem was steering through bends without amplifying small errors in the lane estimate. Here, the same driver also has to decide when an emergency stop takes priority over following a lead vehicle.

![Measured entry paths and signed speeds for a 5.8 m parallel bay, with and without a pull-up](assets/compare.png)

In a 5.8 m bay, the 4.5 m vehicle could stop inside the markings yet miss the center by 0.6033 m. I added an optional pull-up and a speed profile that tapers before each stop. With the same initial pose the error fell to **0.0030 m**. The closest body-to-obstacle gap increased from 0.1751 to 0.2011 m. The maneuver took 20.8 s longer and used two more shifts. [Recreate this comparison](docs/parking.md).

## Run the controller

**Start offline on Windows** with the Desktop development with C++ workload and the Windows SDK. Use Visual Studio 2022 with CMake 3.21+ or Visual Studio 2026 with CMake 4.2+. Run these commands in PowerShell. Install Python 3.9+ before configuring for the complete test suite.

```powershell
git clone https://github.com/dzh-idea/simone-adas.git
cd simone-adas
.\scripts\verify.ps1
.\build\Release\adas_offline.exe --task all --config .\config\default.conf
```

The verification script builds the project and runs CTest. The executable prints four summaries and exits. To try the pull-up, run `.\build\Release\adas_offline.exe --task compact --config .\config\centred.conf`. The offline build needs no SimOne files or network access. All **41 synthetic scenario groups** passed. The adapter has been compiled and linked against a reference interface. Live competition scenarios still require the licensed platform.

![Four measured offline trajectories at 50 ms intervals, showing lateral error, stopping and restart, following gap, and a parking maneuver](assets/offline.png)

*Four independent runs at 50 ms per step.* The gap trace ends when the lead vehicle leaves. The parking plot follows the rear axle as the car reverses into a bay, waits, then drives out over part of the same path. [Recreate the plot](docs/verification.md).

## Inside one control frame

```mermaid
flowchart TD
  H["SimOne adapter / optional"] -->|Vehicle state, map and obstacles| P
  O["Offline vehicle and scene"] -->|Synthetic observations| P
  P["Time alignment, lane fit and sensor fusion"] --> R["Route projection and traffic prediction"]
  R --> L["LKA / steering PID and feed-forward"]
  R --> B["AEB / conflict and stopping distance"]
  R --> C["ACC / speed and following gap"]
  R --> A["APA / bay selection and path clearance"]
  L --> D["Driver / command arbitration"]
  B --> D
  C --> D
  A --> D
  D --> X["One command per frame plus telemetry"]
  X -->|Offline feedback| O
  X -->|API feedback when selected| H
```

- [Sensing](src/sensing.cpp) aligns object-level camera and radar detections, lane boundaries, speed and inertial observations. The camera interface consumes measurements supplied by the simulator.
- [Traffic prediction](src/traffic.cpp) and [maneuver planning](src/maneuver.cpp) use the route tangent, projected gaps and lateral occupancy to decide when to brake or change lanes.
- [Driver](src/driver.cpp) combines lateral-error PID feedback with heading damping and curvature feed-forward. Emergency braking takes precedence on the road. [Parking](src/parking.cpp) checks the swept vehicle footprint before selecting a maneuver.
- [Configuration](config/default.conf) uses SI units. The rear axle is the ego reference. Positive front-wheel steering turns left. The platform adapter converts this to the simulator's steering convention.

## Reproduce the experiments

Choose one build directory per generator. For GNU C++ with Ninja, use the following from a clean checkout.

```sh
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build --parallel 4
ctest --test-dir build --output-on-failure --output-junit results.xml
./build/adas_offline --task all --config config/default.conf --trace build/trace.csv
python scripts/measure.py build/results.xml build/measurements.md
```

Choose a fresh trace filename for each run or omit `--trace`. Select `lka`, `aeb`, `acc`, `apa` or `compact` to run one task. On Windows with MinGW, keep the matching runtime libraries on PATH or use the [static build flags](docs/verification.md). CTest registers **77 tests** with Python available, including 17 checks of the separate historical experiment. Three additional checks are available with the SDK.

| Question | Offline evidence | Details |
| --- | --- | --- |
| How does steering respond to disturbances? | Across two variants of cases 04, 05, 06 and 19, worst lateral RMSE was 0.0377 m and peak deviation was 0.1667 m. | [Scenario data](docs/offline-results.md) · [PID sweep](docs/tuning.md) |
| Does the car brake and resume? | In the short AEB demo the closest gap to the stopped car was 3.90 m. The adjacent car passed at 1.80 m. The car held still for 3.80 s and resumed driving. | [Runner](apps/offline.cpp) |
| Can it follow a moving vehicle? | The short ACC demo reached a minimum gap of 21.86 m and returned to 11.1 m/s after the lead vehicle departed. | [Control logic](docs/architecture.md) |
| Can it park, wait and exit? | All eight primary parking trials passed, with holds of 10.22–10.25 s. The centering configuration kept the error below 4 mm across 50 regression runs and 96 additional layouts and timing variants. | [Parking geometry](docs/parking.md) · [All 41 cases](docs/scenario-matrix.md) |

The [hazard tests](tests/hazards.cpp) cover a vehicle crossing the planned lane between prediction samples, invalid data entering the lane estimator and a parking request with no feasible bay. The driver keeps the brakes applied after a failed search until a new mission starts.

The [tests](tests) run 39 road groups twice and two parking groups four times each, giving **86 closed-loop trials**. Each group is counted once in CTest. A separate test covers 42 parallel parking runs with different bay lengths, orientations and time steps. These results describe the synthetic plant. Tire slip, brake delay, camera coverage and the actual map still need platform validation.

I also ran [1,000 additional road trials](docs/validation.md), including 256 held back until the road controller was fixed. The original controller completed 215 of those 256 without violating an assertion. The revised version completed 256. It slows down earlier near opposing traffic, even in some encounters where the other driver stays in lane.

## Parking replay

![Top-down simulation of the parking trajectory, vehicle footprint, signed speed and front wheel angle](assets/parking.gif)

*Offline simulation, accelerated playback.* The black dot is the rear axle reference. Green shows forward travel and amber shows reverse. In the default run the car stayed in the bay for 10.30 s, then drove out. [Recreate the animation from the CSV](docs/verification.md#parking-replay).

## Historical lane-keeping experiment

[Replay a ten-frame example or run a paired comparison](legacy/lka/README.md). The historical model preserves several problematic decisions, including a rear vehicle masking a lead vehicle. On the synthetic vehicle, the reference steering approximation met both error limits in eight of nine trials. It missed the limits on an 80 m right-hand bend at 14 m/s. Calibrating that approximation brought it to nine of nine. Its outputs are diagnostic only. The maintained controller has its own regression tests and never calls that model.

```powershell
.\build\legacy\lka\Release\lka_replay.exe --replay legacy/lka/examples/road.csv legacy/lka/examples/frames.csv
.\build\legacy\lka\Release\lka_compare.exe --closed-loop --calibrated
```

## Optional SimOne interface

Use a matching x64 developer kit in `SIMONE_SDK_ROOT` and a trusted runtime directory in `SIMONE_RUNTIME_DIR`. In PowerShell, build the adapter and check the local files before attempting a connection.

```powershell
.\scripts\verify.ps1 -WithSimOne -SdkRoot $env:SIMONE_SDK_ROOT
.\build-simone\Release\simone_adas.exe --check
```

Missing or incompatible runtime files produce exit code 3. The client leaves the bridge disconnected. See [SDK configuration and diagnostics](docs/simone.md) for the required libraries, sensor frames, timeout and logging procedure. The offline controller and SDK tests never issue commands to a physical vehicle.

## My role and project history

For the 2024 Beijing Undergraduate Engineering Practice & Innovation Competition, I processed virtual camera, radar, IMU and speed data, designed and tuned the steering PID, and helped integrate longitudinal control, braking and parking. The team received **First Prize in Beijing**. The competition project recorded lateral RMSE at or below 0.15 m and peak deviation at or below 0.30 m.

This repository reconstructs the control stack and adds a repeatable offline test harness. The [historical record](docs/baseline.md) and current synthetic results use different conditions. The competition results apply to the original system. The [CI workflow](.github/workflows/offline.yml) covers the portable C++ build on Linux and Windows. The licensed adapter is tested separately.

## Use and attribution

See [third-party notices](THIRD_PARTY_NOTICES.md) and [technical sources](docs/references.md). The SDK, competition maps, original team files and runtime binaries are external. No general license to redistribute the project is granted here. Use this software for simulation research only.
