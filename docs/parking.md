# Parking, alignment and exit

A vehicle can satisfy the four-corner containment test and still stop too far from the center of a tight parallel bay. I kept the original two-shift maneuver as a control and added a second policy that can reposition the vehicle after it stops. The planner selects a path from the observations. Neither policy reads a stored trajectory.

![Measured trajectories, parked poses and speed profiles in the same compact bay](../assets/compare.png)

## Run the comparison

Use the [Ninja build](../README.md#reproduce-the-experiments). On a Visual Studio build, the corresponding executable is `build/Release/adas_offline.exe`. The plotting step needs Python 3.9+ and Matplotlib. Choose fresh file names for the traces and image.

```sh
./build/adas_offline --task compact --config config/default.conf --trace build/direct.csv
./build/adas_offline --task compact --config config/centred.conf --trace build/centred.csv
python -m pip install "matplotlib>=3.6"
python scripts/compare_parking.py build/direct.csv build/centred.csv build/compare.png
ctest --test-dir build -C Release -R "^parking_" -V
```

The plot follows the body center during entry. Each cross marks the target. The two speed traces include entry, wait and exit at 50 ms intervals. The [CLI](../apps/offline.cpp) and the [test harness](../tests/parking.cpp) time the dwell separately. The comparison below uses the test harness throughout.

## One tight bay

The bay is 5.8 × 2.5 m. Both runs use the same 4.5 × 1.8 m vehicle and occupied neighbors. Body-center offsets use the bay axes. The exit uses the rear axle.

| Measurement | Two shifts | Four shifts allowed |
| --- | ---: | ---: |
| Signed longitudinal offset (m) | −0.5480 | −0.0029 |
| Signed lateral offset (m) | +0.2524 | +0.0007 |
| Center error (m) | 0.6033 | 0.0030 |
| Absolute heading error (rad) | 0.0020 | 0.0004 |
| Minimum body-to-obstacle gap (m) | 0.1751 | 0.2011 |
| Minimum road-edge margin (m) | 0.5239 | 0.2736 |
| Peak absolute acceleration (m/s²) | 3.5704 | 1.7398 |
| Peak discrete jerk (m/s³) | 71.4078 | 4.0000 |
| Continuous hold (s) | 10.25 | 10.25 |
| Exit position error (m) | 0.0010 | 0.0029 |
| Total time (s) | 57.15 | 77.95 |

The extra positioning improves the parked pose. It also consumes road-edge margin, adds 20.80 s and slightly increases the final exit error. Use the default configuration when the shift count matters. See [competition rules](rules.md) and check the shift and time limits for the actual event.

## How the planner works

1. The [input frame](../include/adas/types.hpp) gives bay centers, headings, lengths and widths in meters and radians. Positive angles turn left. The ego pose is at the rear axle. The [planner](../src/parking.cpp) transforms the scene to aisle coordinates, ranks usable bays and rejects blocked, undersized or disconnected candidates.
2. A finite geometric search checks straight segments and circular arcs against the vehicle dimensions, turning radius and obstacle rectangles. Parallel entry uses opposing arcs. The perpendicular case has its own approach geometry. Planned static clearance is 0.16 m. The moving obstacle check uses 0.08 m. Painted lines are separate from physical obstacles. The final parked body must fit inside the bay.
3. The [default configuration](../config/default.conf) permits two shifts. The [alignment configuration](../config/centred.conf) permits four. An extra forward pull-up needs free space in front of the stopped car and a feasible retreat before departure. All direction changes occur at rest. The planner still selects two shifts where the direct route suffices.
4. On a clear alignment leg the reference speed is `cap × tanh(2 × remaining / cap)`. The controller combines the derivative of that curve with speed feedback. It limits the nominal change in acceleration to `4 × dt` in SI units. Immediate braking takes precedence during loss of observations or an obstruction. A shift, saturation or discrete stop can also produce a larger finite difference.
5. The car must hold continuously for at least 10 s. It follows the departure path to the requested exit and stops before the finish line. The independent vehicle model integrates four substeps per control period and checks the full oriented body, neighboring cars, pedestrians and road edges.

## Repeatability and limits

The eight [primary trials](offline-results.md#scenario_07) and 42 additional parallel runs retain their original two-shift assertions. `parking_centred` reuses all 50 configurations. Eighteen ran with two shifts and 32 used four. Both policies passed all 50. Mean center error fell from 0.2504 to 0.002934 m, while mean duration rose from 59.27 to 79.99 s. The mean minimum obstacle gap grew from 0.2259 to 0.2652 m. Eleven individual gaps decreased by up to 0.0049 m. The smallest measured gap was 0.1646 m before and 0.1644 m after. Two deliberate sensor and obstruction interventions in the alignment set reached 460 m/s³. They remain in the results.

The table reports RMS center error, maximum absolute center error and maximum absolute heading error at rest. The second set uses [36 additional inputs](../tests/validation.hpp) with changes to pitch, starting offset, heading, orientation, reflection and sampling period. These inputs are fixed for regression. Both modes completed all 36. A third set of 60 was drawn only after the control code was frozen. Both modes completed all 60.

| Set | Count | Center RMS (m), direct → aligned | Peak (m) | Peak heading (rad) |
| --- | ---: | ---: | ---: | ---: |
| Primary perpendicular | 4 | 0.00655 → 0.00307 | 0.0079 → 0.0037 | 0.0011 → 0.0009 |
| Primary and extra parallel | 46 | 0.35537 → 0.00293 | 0.6033 → 0.0033 | 0.0045 → 0.0018 |
| Additional perpendicular | 12 | 0.00590 → 0.00288 | 0.0083 → 0.0030 | 0.0002 → 0.0001 |
| Additional parallel | 24 | 0.45224 → 0.00291 | 0.6277 → 0.0032 | 0.0044 → 0.0017 |
| Final perpendicular | 20 | 0.00480 → 0.00281 | 0.0081 → 0.0030 | 0.0003 → 0.0001 |
| Final parallel | 40 | 0.44769 → 0.00291 | 0.6350 → 0.0033 | 0.0040 → 0.0018 |

Across the final 60 runs the smallest obstacle gap grew from 0.1449 to 0.1860 m. Peak acceleration fell from 8 to 1.7682 m/s² and peak discrete jerk from 340.38 to 10.58 m/s³. Both peak values refer to unobstructed entries and exits. The 0.16 m static planning margin applies to candidate geometry. Closed-loop tracking can reduce that margin. The tests independently enforce an actual obstacle and road-edge gap above 0.08 m throughout every run.

Run the 96 additional inputs with both configurations to reproduce the comparison. Rows 0–35 are the first set and 36–95 are the final set.

```sh
./build/parking_tests holdout config/default.conf
./build/parking_tests holdout config/centred.conf
```

The tests use a kinematic model with accurate local poses. They cannot establish millimeter accuracy under tire slip, imperfect dimensions, actuator lag or real localization noise. No platform parking score is available.

## Failure behavior

If a bay becomes occupied during approach, the driver brakes and waits at rest before choosing a new feasible bay. `parking_reselect` introduces a blocker while the car is moving. A displaced exit, reverse roll against the selected gear or overshoot at the endpoint causes a guarded stop. The driver keeps its selected gear while braking. If the search window expires (8 s by default), `park-infeasible` latches the hazard lights. A late observation cannot start the car again. Reset for a new mission. The [hazard tests](../tests/hazards.cpp) exercise failure and reset.

## Technical references

The [SimOne ADAS example](https://simone-docs.51sim.com/20_Developer_Manual/12_Call_Example/12_1_algorithm-examples/12_1_1_adas-algorithm-example/) and [parking map interface](https://simone-docs.51sim.com/en/api/cpp/hdmap/parking/index.html) describe the platform inputs. I compared the geometric approach in [Autoware, TIER IV](https://github.com/autowarefoundation/autoware_universe/blob/0ecf0e0e3593354d18584d290b68fb7547e8d7aa/planning/behavior_path_planner/autoware_behavior_path_planner_common/src/utils/parking_departure/geometric_parallel_parking.cpp) (Apache-2.0) with the grid search and collision checks in [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics/blob/ef64608ceb0012f2a0b3d532fddc80243e807cfa/PathPlanning/HybridAStar/hybrid_a_star.py) and its [vehicle model](https://github.com/AtsushiSakai/PythonRobotics/blob/ef64608ceb0012f2a0b3d532fddc80243e807cfa/PathPlanning/HybridAStar/car.py) by Atsushi Sakai and contributors ([MIT](https://github.com/AtsushiSakai/PythonRobotics/blob/ef64608ceb0012f2a0b3d532fddc80243e807cfa/LICENSE)). This implementation uses a bounded search in aisle coordinates with oriented rectangles. It includes no source or binaries from either planner.
