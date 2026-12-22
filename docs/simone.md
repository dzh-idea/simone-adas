# Building and validating the NEVC SimOne adapter

The Windows adapter runs the same driver as the [offline simulation](../README.md). **The reference build checks C++ declarations, linking and behavior under synthetic inputs. A live NEVC session is still unverified.** To validate the platform, use an authorized installation with the matching runtime, BridgeIO service, vehicle, map, evaluation service and competition cases.

## Which interface was checked?

The reference build used Windows x64, Visual Studio 2022 Community 17.12.3, MSVC 19.42.34435 and CMake 3.29.5-msvc4. Both Release and Debug configurations compiled and linked. The comparison covered the Service, Sensor, PNC, HDMap and Evaluation declarations and the three x64 import libraries from [revision 7ea2611](https://github.com/D-Zed-529/simone-autodrive-competition/tree/7ea2611b3d93631da4833a556a0d848017a38175) of a public competition project. The [SimOneIOStruct.h header](https://github.com/D-Zed-529/simone-autodrive-competition/blob/7ea2611b3d93631da4833a556a0d848017a38175/include/Service/SimOneIOStruct.h) in that revision has SHA-256 `b7d02f2d64843c28dafa6ca2ceac48f8a60a2ffd6e06397ee1fad7bea43d2d3d`.

The public project is a reference for the interface. It cannot establish which SDK the organizers distributed or whether the runtime has a compatible binary interface. The SDK carries separate rights notices. Obtain the kit from the provider or organizer. This repository distributes the adapter and tests without proprietary headers, import libraries, DLLs or maps. See the [source notes](references.md), [third-party notices](../THIRD_PARTY_NOTICES.md) and [historical LKA replay](../legacy/lka/README.md).

## Build and test without connecting

Run the following in an x64 Developer PowerShell at the repository root. Install the Visual Studio 2022 Desktop development with C++ workload, Windows SDK and CMake 3.21 or later. Python 3.9 or later supports the launcher and test utilities.

```powershell
$kit = Read-Host 'NEVC SimOne SDK root'
.\scripts\verify.ps1 -WithSimOne -SdkRoot $kit
```

The [verification script](../scripts/verify.ps1) configures the project, builds it and runs CTest. To inspect the configure and test steps individually, use these equivalent commands in a fresh build directory.

```powershell
$kit = Read-Host 'NEVC SimOne SDK root'
cmake -S . -B build-simone -G "Visual Studio 17 2022" -A x64 -DADAS_WITH_SIMONE=ON -DBUILD_TESTING=ON "-DSIMONE_SDK_ROOT=$kit"
cmake --build build-simone --config Release --parallel 4
ctest --test-dir build-simone -C Release --output-on-failure
```

[SimOne.cmake](../cmake/SimOne.cmake) checks the supplied directory, its `SimOneAPI` subdirectory and `SimOne/SimOneAPI`. Supply the headers in `include` and the x64 import libraries together in `WinLibs` or one of the alternate locations listed there. Select `SimOneAPI.lib`, `HDMapModule.lib` and `SSD.lib` from one kit. The finder also recognizes the name `HDMapModule2.0.lib`. Its compatibility with the older interface remains unverified.

Set `SIMONE_SDK_ROOT` in the environment before the first configuration if you omit the CMake cache argument. Use a new build directory when switching kits. Both build configurations use `/MD` and `_ITERATOR_DEBUG_LEVEL=0` with the SDK. Debug keeps its symbols and disables optimization. Install the vendor-specified Microsoft VC++ x64 runtime. With `ADAS_WITH_SIMONE=OFF`, the core, `adas_offline` and their tests build without the kit.

| CTest name | What runs locally |
| --- | --- |
| [sdk_conversion](../tests/simone_conversion.cpp) | Constructs actual SDK data structures for a northbound ego car, lane boundaries, a lead car and rear radar facing approximately π radians from forward. An 18 km/h lead car relative to a 10 m/s ego car gives −5 m/s longitudinal velocity. Other checks include a 100 ms radar delay, overlapping detections and brake priority. |
| [sdk_session](../tests/simone_session.cpp) | Compiles the production frame loop against the reference declarations. In-process functions provide service responses and a straight map. The test exercises frame progression, failures and cleanup. |
| [sdk_closed_loop](../tests/simone_driving.cpp) | Feeds synthetic GPS, structured detections and map observations into the session. Decodes its output commands, applies them to a kinematic vehicle and returns the next measurements. Checks include timestamps, synchronization and shutdown. |

The session tests do not link the SDK import libraries or open a network connection. The deployed [front end](../src/simone_main.cpp) loads `simone_nevc.dll`, enters [RunSimOneSession](../src/simone_entry.cpp) and calls [runSession](../src/simone.cpp). The deployed client uses the real [map adapter](../src/simone_map.cpp). Test services are compiled only into the test targets.

## Prepare an authorized session

1. Check the assigned ego vehicle ID, BridgeIO host and port, sensor IDs, sample rates, fields of view and allowed data sources for the round. The original training material listed `NEVC_AEB`, `NEVC_LKA`, `NEVC_APA` and a general autonomous driving vehicle. Use the exact IDs from the installed scenario. The defaults are vehicle `0` and port `23789`.
2. Select a trusted directory with the matching `SimOneAPI.dll`, `HDMapModule.dll` or the selected map variant, `SSD.dll` and all indirect dependencies. Keep the installation intact. The [launcher](../scripts/run_simone.py) sets `SIMONE_RUNTIME_DIR` only for the child process. A direct invocation requires the same absolute path in the environment.
3. Run the file check first. This reads the PE headers of the local adapter and the three required DLLs. It loads no SDK code. It cannot establish licensing, ABI compatibility, full dependency resolution or service availability.

```powershell
$runtime = Read-Host 'Authorized x64 SimOne runtime directory'
$exe = ".\build-simone\Release\simone_adas.exe"
& $exe --help
python .\scripts\run_simone.py --client $exe --runtime-dir "$runtime" --check
if ($LASTEXITCODE) { throw 'Missing or invalid x64 files. Check the local SDK installation.' }
```

For a manual session, start the case on the platform and wait until it expects a controller. Replace the example sensor IDs and bridge address with the actual configuration. Always use a new telemetry file.

```powershell
$log = Join-Path $env:TEMP ("simone-" + (Get-Date -Format 'yyyyMMdd-HHmmss-fff') + ".csv")
python .\scripts\run_simone.py --client $exe --runtime-dir "$runtime" --timeout 420 -- --config .\config\default.conf --host 127.0.0.1 --port 23789 --vehicle 0 --camera camera1 --radar radar1 --log "$log"
```

For platform-managed sessions, register the start and stop scripts under the controller entry in the local resource library. Refresh after updating the controller. Let the platform start a single client from the repository root. The stop script should manage only that instance and allow the platform to issue `Stop` so the client can save the evaluation. Keep deployment paths and credentials local.

Run training cases one at a time from the test case library. Start a fresh process for each to reset filters and control state. Confirm API control and advancing frames in the monitor. Save the `GetVersion()` output, vehicle model, sensor calibration, configuration, case variant, time base, CSV and evaluation record together.

## Select observations and a mission

| Client option | Behavior |
| --- | --- |
| `--camera camera1 --radar radar1` | The default uses `GetSensorLaneInfo` and `GetSensorDetections` from an object-level camera, `GetRadarDetections` from radar and `GetGps` for pose, IMU, velocity and wheel speeds. There is no RGB segmentation stage. |
| `--radar front --radar rear` | Repeat with distinct IDs. The adapter aligns each scan to a common time using its mounting pose and removes duplicate detections. With multiple radars, `radar_age_s` refers to the aligned scan. A single forward sensor cannot establish rear coverage. |
| `--sensor sensorFusion1` | Select a platform fusion sensor in place of `--camera`. This disables the separate radar unless explicitly requested. Whether this sensor supplies lane lines depends on the installation. |
| `--truth` | Select the historical `GetGroundTruth` channel for authorized comparison runs only. It excludes camera, fusion and radar options. It supplies no camera lane estimate. The driver never falls back to this mode automatically. |
| `--lane-frame world` and `--radar-frame sensor` | Each accepts `world` for OpenDRIVE map coordinates, `sensor` for the sensor axes or `body` for the rear-axle frame. These examples show the defaults. Camera objects always use world coordinates. |
| `--object-speed mps` | Camera, fusion and truth objects default to m/s. Use `kmh` only after confirming the units. This option does not rescale ego or radar velocities. |
| `--radar-velocity relative` | Radar velocities are in m/s. The default assumes ego translation has already been removed. Select `absolute` for absolute velocity. A derivative in a rotating frame also needs rotation and lever-arm compensation. |
| `--merge left` or `--merge right` | Request one lane change from external navigation. Markings, direction, available gaps and predicted occupancy still govern the decision. |
| `--parking` | Select a parking mission instead of `--merge`. Supply the four corners of each mapped bay and a final waypoint on the finish line. Align the last segment with the exit aisle. With one waypoint, the initial rear axle defines the other end of that segment. |

### Calibrate before evaluating a case

- **Object velocity.** The [Sensor API overview](https://simone-docs.51sim.com/en/20_Developer_Manual/08_API_Function_Support/08_2_SensorAPI/) lists km/h for detection velocity, while the [C++ field guide](https://simone-docs.51sim.com/en/SimOneCpp/struct_sim_one___data___sensor_detections___entry/index.html) gives world-frame `velX` in m/s. Compare the raw value and its value divided by 3.6 with time-aligned position differences from a constant-speed target. On a straight road, check that a lead car at the same speed has near-zero closing speed and a stationary object has longitudinal velocity about equal to negative ego speed. Verify radar heading and acceleration in the selected frame. Range rate alone cannot supply a velocity vector.
- **Axes and lane points.** Verify the [mounting pose](https://simone-docs.51sim.com/en/SimOneCpp/struct_sim_one___data___sensor_configuration/index.html) from `GetSensorConfigurations` in meters and radians. At the rear axle, X points forward and Y points left. The [lane array](https://simone-docs.51sim.com/SimOneCpp/struct_sim_one___data___lane_line_info/index.html) in the reference interface has no separate valid-point count. [Conversion code](../include/adas/simone_conversion.hpp) iterates over its capacity and filters padding, nonfinite values, outliers and successive duplicates. On a centered straight run, check the signs of left and right Y, sample counts, `camera_lane`, `control_error_m` and `control_heading_rad`. Exclude map fallback from camera-accuracy statistics.
- **Motion and timing.** Project GPS velocity along the longitudinal axis. If its magnitude exceeds 0.2 m/s and the positive mean rear-wheel speed agrees to within 0.5 m/s, the wheel contribution is 25%. The [IMU](https://simone-docs.51sim.com/SimOneCpp/struct_sim_one___data___i_m_u/index.html) reports yaw rate as `angVelZ` in rad/s. Verify that the reference millisecond timestamps follow simulation time through pause, speed changes and resume.
- **Stale or missing data.** Accepted observations are 0–150 ms old relative to GPS. Lane lines carry a separate timestamp. The filter skips repeated exposures. In truth mode, objects are advanced to the ego observation time using world velocity and acceleration. Missing camera data or any requested radar blocks a new lane change. Road driving can use the remaining valid object source. Parking invalidates both streams and requests braking. Test GPS loss, complete detection loss and route failure explicitly. An empty detection list cannot prove that a blind spot is clear.
- **Steering and actuation.** The core uses front-wheel radians, positive left. Check whether the vehicle turns left for negative normalized steering. The adapter sends `clamp(-steer / maxSteer, -1, 1)`. Verify this linear approximation on the actual vehicle model. Throttle and brake use fractions in [0, 1]. Braking clears throttle. Drive and reverse use SDK enums. Use low-speed straight runs, circles, stationary gear changes and braking to check wheelbase, bumper offsets, steering limits, steering rate and longitudinal response.

## Route, clearance and signal checks

The [map adapter](../src/simone_map.cpp) checks for waypoint changes once per second and defers updates during a lane change. With one waypoint it aligns the lane centerline to the initial heading. For several waypoints, it requires a generated route that preserves every required index in order. A failed refresh suspends normal driving until a valid route is available. Restart the case if the platform replaces a parking mission mid-maneuver.

Parking uses the mapped bay corners and observed neighboring vehicles. The exit target for the rear axle is `front + lineMargin` short of the final waypoint along the approach direction. The map adapter does not turn every curb into a collision rectangle. Verify coverage of both parked cars and the roadside before interpreting clearance measurements. See [parking geometry](parking.md).

During road driving, the adapter looks ahead 110 m and queries lanes at roughly 4 m intervals. A neighbor must be on the requested side, have the same direction and allow crossing. Camera markings can veto a map permission. At a lane without a successor, the lane end and remaining route help identify narrowing. Speed signs are filtered by type, lane, orientation, value and unit.

A signal must match the lane, stop line, route successor and vehicle. Conflicting states yield `Unknown`. In the CSV, `light` values 0–4 mean no signal, red, yellow, green and unknown, respectively. Subtract `front` from `line_m` to obtain bumper clearance. Pay particular attention to short connectors, multilevel roads, multiple turning signals on one lane and missing sign associations.

## Frame handling and diagnostics

The session initializes evaluation, allows 20 s for map loading and selects API drive mode. Each running frame produces a separate light request and one `SetDrive` request. A light failure replaces that frame's drive request with braking while preserving gear and steering. If `SetDrive` fails, the braking effect is unknown. A scope guard calls `NextFrame` for running and paused frames. The loop rejects repeated or regressing running-frame IDs, unexpected case states and existing telemetry paths. After `Stop` it checks evaluation saving and termination separately.

CMake probes both declaration and linkage for `InitSimOneAPIWithTimeOut`. When available, the timeout is 15,000 ms. The reference kit uses the older `InitSimOneAPI`. Legacy initialization and `Wait()` can block. The launcher timeout is **wall time for the entire process**. Allow extra time for long routes, simulation speed and startup. Select a BridgeIO port between 1 and 65535.

| Exit code | Meaning |
| ---: | --- |
| 0 | The requested check or session finished. For a road session, inspect the platform evaluation separately. |
| 1 | Client initialization, options or session exception. |
| 2 | Client output, evaluation, logging or cleanup failed, no valid driving frame arrived, or a parking mission remained incomplete. |
| 3 | Launcher or client startup failed, such as a missing, invalid or unloadable DLL. The client has no offline fallback. |
| 124 or 130 | Launcher timeout or manual interrupt. Only the child client is stopped. Confirm the case status before restarting. Evaluation saving and cleanup are unconfirmed. |

For each [scenario](scenario-matrix.md), compare the telemetry with the platform event log. Check speed at the sign, crossing priority, red-light clearance and dwell, minimum gap and speed after a cut-in, rear traffic during a merge, stability afterward and each prolonged stop on the long route. For LKA, measure lateral RMSE and the absolute peak against an independent road reference. Compare with `lateral_m` and report camera availability, observation window, initial disturbance and sampling interval. Exclude lane changes and parking from continuous centering statistics. Retain the platform's own collision, line-crossing and score records.
