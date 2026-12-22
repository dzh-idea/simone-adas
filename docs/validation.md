# Closed-loop road experiments

The [41-group regression](scenario-matrix.md) checks the cases that motivated the controller. I used a second experiment to find failures that a fixed route could miss. The [fixtures](../tests/validation.hpp) store only physical inputs. The [test program](../tests/validation.cpp) drives the [kinematic plant](../tests/world.hpp) through the same public driver interface for both revisions.

## What changed

- The driver limits steering travel on the first sample even when no previous time stamp is available. In cases 04, 05, 06 and 19, worst lateral RMSE increased from 0.0355 to 0.0377 m and peak deviation from 0.1530 to 0.1667 m. Both remain inside the original limits. The cost is slower correction immediately after a heading disturbance.
- When a lead leaves sensor range, cruise control ramps the return to positive acceleration. A new target, a speed envelope or emergency braking can override it. In the 214 lead-change trials completed by both versions, the mean of each run's peak jerk fell from 52.16 to 9.19 m/s³. The worst fell from 118.13 to 33.35 m/s³. The minimum measured gap was 13.4185 and 13.4186 m respectively.
- When one oncoming car is about to pass another with little side clearance, the driver checks the space behind the rear bumpers and the available escape corridor. It can decelerate before an incursion and move within the free part of its lane. It checks both sides before steering. An observed intrusion and a projected close pass have distinct command priorities. An immediate hazard, insufficient braking reserve or a concurrent conflict can request full braking.

## A constrained encounter

Case [39](offline-results.md#scenario_39) illustrates the difference between **first brake demand** and **AEB takeover**. In both variants preventive deceleration now starts at 0 s instead of 1.20 s. Emergency takeover remains at 1.20 s. Peak deceleration magnitude remains 8 m/s².

| Quantity | 50 ms, previous → current | 80 ms, previous → current |
| --- | ---: | ---: |
| Closest body separation (m) | 0.4823 → 1.9467 | 0.4884 → 1.9446 |
| Smallest corridor margin (m) | 0.4015 → 0.5848 | 0.8334 → 0.8535 |
| Peak lateral displacement (m) | 0.3260 → 0.2032 | 0.3338 → 0.2044 |
| Lateral RMSE (m) | 0.1715 → 0.1133 | 0.1765 → 0.1131 |
| Peak absolute discrete jerk (m/s³) | 160 → 64 | 100 → 64 |
| Duration (s) | 18.25 → 19.55 | 18.24 → 19.52 |

Across all 78 original road runs, the largest peak fell from 160 to 122.5 m/s³. A laterally yielding maneuver contributes to displacement even when deliberately commanded. The [lane-tracking study](tuning.md) measures steering separately.

## Additional inputs and failures

Each row of inputs drives four trials. Type 0 tracks a bend. Type 1 loses the lead vehicle for 0.65 s and reacquires a different one. Type 2 introduces an oncoming incursion with traffic on the opposite side. Type 3 keeps the oncoming cars in their lanes and checks for an unnecessary stop or emergency takeover. The last set was drawn after I froze the road controller. The first three sets informed development, including a collision discovered while testing the in-lane correction.

| CTest group | Seed | Previous passes | Current passes |
| --- | ---: | ---: | ---: |
| `road_validation` | 86422017 | 91/120 | 120/120 |
| `passing_validation` | 571290 | 174/240 | 240/240 |
| `exposure_validation` | 279253 | 289/384 | 384/384 |
| `unseen_validation` | 79207 | 215/256 | 256/256 |
| **Total** | | **769/1,000** | **1,000/1,000** |

The previous version stopped at a steering violation 144 times and at body contact 87 times. These are first failures. The independent set accounts for 24 and 17 respectively. There were no contacts or departures from the permitted corridor in the current 1,000 runs. Across the **215 matched completions** in the final set, mean duration rose from 21.79 to 22.99 s. Trials terminated by an assertion count as failures and do not supply comparable end-of-run times.

| Current test, all four sets | Runs | Max lateral RMSE (m) | Max displacement (m) | Max heading error (rad) | Min clearance (m) | Peak acceleration (m/s²) | Peak jerk (m/s³) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Curve | 250 | 0.0367 | 0.1683 | 0.0322 | No obstacle | 3.625 | 70.18 |
| Lead change | 250 | 0.0336 | 0.1681 | 0.0322 | 13.4186 | 3.625 | 35.13 |
| Incursion | 250 | 0.2187 | 0.3833 | 0.0862 | 0.2733 | 8 | 202.84 |
| Close pass without incursion | 250 | 0.1744 | 0.3231 | 0.0510 | 1.7794 | 8 | 202.84 |

**Residual cost.** A tight pass can trigger strong preventive braking even if nobody crosses the line. All 250 negative controls avoided a full stop and emergency takeover. In the 58 matched negative controls in the final set, mean travel time grew from 12.81 to 16.36 s. I tested applying the gradual pressure ramp even at the maximum projected braking demand. This reduced the peak jerk of the negative controls in the development sets to 64 m/s³, but minimum separation during an incursion fell from 0.2733 to 0.2164 m in the exposure set. I kept the earlier braking response. None of these finite differences predict physical occupant comfort.

## Reproduction

Run from a clean full clone using [the portable build](../README.md#reproduce-the-experiments). The current measurements are printed by the test executables. For a controlled comparison, compile this version of the test program against the previous static library. On a Unix-like system with GNU C++, CMake and Git, the following uses a fresh subdirectory under `build`. The prior version exits with status 1 on these additional tests. Check the per-trial reasons in the logs. A compiler error, a crash or missing output is a failed reproduction.

```sh
ctest --test-dir build -C Release -R "_validation$" -V
mkdir build/previous
git archive c1132d4cad9e | tar -x -C build/previous
cmake -S build/previous -B build/old-build -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build/old-build --target adas --parallel 4
c++ -O3 -std=c++17 -Ibuild/previous/include tests/validation.cpp build/old-build/libadas.a -o build/prior
./build/prior unseen > build/prior-unseen.log
```

For the first three sets call `./build/prior` with no argument, `passing` or `exposure`. Use the same arguments with `./build/road_validation`. Each record includes the input index, type, outcome and first assertion failure if present. The reference archive has its own primary scenario runner. Compare case 39 at variant 0 and variant 1 using the native runner from each revision. The controller uses the same vehicle dimensions and actuator limits throughout. The experiments model idealized inputs and vehicle dynamics. [Platform testing](simone.md) needs an authorized installation and a matched scenario set.
