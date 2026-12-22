# Lane keeping under a heading disturbance

The maintained driver stayed within **0.15 m lateral RMSE** and **0.30 m peak error** on all four synthetic routes. Its largest RMSE was 0.037266 m. The steering proxy recovered faster on both straights. On the two bends the driver recovered from the second disturbance in 0.95 s and 1.12 s, compared with 9.05 s and 6.32 s for the proxy.

These measurements come from the [C++ steering experiment](../tests/tuning.cpp). They describe the complete lateral control loop on a kinematic vehicle. The [historical comparison](baseline.md) uses a different steering calibration, bend radius and observation window.

## Reproduce the sweep

From the repository root, use CMake and a C++17 compiler. The executable uses the [built-in Config defaults](../include/adas/types.hpp) without an external calibration file or SimOne SDK.

```sh
cmake -S . -B build -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release --target tuning
ctest --test-dir build -C Release -R "^pid_sweep$" -V
```

The test prints both trajectories' metrics, a stationary saturation check, the worst RMSE for each gain combination and the grid summary. A failed assertion returns a nonzero status.

## What the two controllers receive

**PID** uses [Driver::step](../src/driver.cpp), including [lane estimation](sensing.md), cross-track PID, heading damping and curvature feedforward. At the first road sample, a measured frame interval is unavailable. The driver allows at most 5 ms of steering travel, or 0.00375 rad at the default rate. Subsequent commands use the elapsed interval.

**Proxy** approximates the missing two-argument steering helper. Its geometry follows the [older Micuks/AutoPilot preview method](https://github.com/Micuks/AutoPilot/blob/f92f5415ddcbb3b5731fc70b585628ad6bb6ec25/include/util/UtilDriver.h) with the factor of 1.5 observed in the team program. The proxy was implemented independently. See [source and license notes](references.md). It receives position, heading, speed and a sampled map. It has no camera or IMU correction.

Starting at the nearest discrete point, the proxy chooses the first point at least `max(3 m, 0.8 s × v)` away or uses the last point. For a target at lateral position `y` in body axes and Euclidean distance `L`, the steering calculation is

```text
angle  = atan2(2 × 2.85 × y, L²)
demand = 0.55 × clamp(1.5 × 36 / (7π) × angle, −1, 1)
```

The two conversions between left-positive wheel angles and right-positive normalized steering cancel. The 2.85 m wheelbase appears only in the proxy formula. Both vehicles use a 2.7 m wheelbase, the same [map generator](../tests/world.hpp), initial pose, perturbations, speed readings and actuator limits. The proxy uses the full fixture interval from its first command. Sensor processing, feedforward and startup behavior all affect the comparison, so the measured difference cannot be attributed to a single gain.

## Test conditions

- **Geometry.** The lane is 3.6 m wide. The 300 m reference is sampled at 0.5 m intervals. Where present, a 50 m radius bend starts at 30 m, lasts for 110 m and returns to a straight. The noisy roads use a rotated, translated map. Negating world Y produces the right bend.
- **Motion.** The clean runs use 30 km/h at 50 ms per update. The noisy runs use 36 km/h at 80 ms. The bicycle model advances four substeps per interval for 24 s at constant speed. Only steering affects this experiment.
- **Disturbances.** The clean runs start 0.12 m left of center with +2° yaw error. The noisy runs reverse both signs. At 8 s the plant receives a 2° yaw step opposite the initial error. Controller state is preserved. The test does not inject the step into the yaw-rate measurement.
- **Sensors.** At each exposure the fixture samples both lane boundaries at 1 m intervals from 1 m behind the rear axle to 11 m ahead along the route. The noisy cases add sinusoidal offsets of 24 mm varying with time and station, plus 20 mm common bias. Speed and yaw-rate disturbances have amplitudes of 0.08 m/s and 0.003 rad/s. The camera drops out from 7.84 s up to 8.32 s. Radar remains valid with no targets.
- **Measurement.** Project the actual rear axle onto the reference centerline. Compute `sqrt(mean(d²))` and `max(abs(d))` over all 481 or 301 samples, including both endpoints and the outage. Recovery starts at the first sample of an interval lasting at least 1 s with absolute lateral error at most 0.05 m and absolute heading error at most 1°. The table reports the time from each disturbance to that sample.
- **Acceptance.** Both methods must advance more than 98% of the nominal distance and stay within ±0.55 rad and ±0.75 rad/s. The PID must additionally meet the lateral thresholds, keep all four corners inside the lane, recover within 4 s after each disturbance and use the lane estimate in over 95% of cycles. Noisy runs must show prediction, map fallback and reacquisition in that order.

## Release results

The paired recovery values refer to startup and the 8 s disturbance. Corner clearance is the smallest signed distance from any vehicle corner to its lane boundary. Angle and rate are absolute maxima.

| Road | Method | RMSE (m) | Peak (m) | Recovery (s) | Corner clearance (m) | Angle (rad) | Rate (rad/s) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Straight | Proxy | 0.030289 | 0.157202 | 1.30 / 0.75 | 0.654910 | 0.052042 | 0.750000 |
| Straight | PID | 0.034024 | 0.164062 | 1.55 / 0.95 | 0.642553 | 0.069058 | 0.750000 |
| Left, 50 m | Proxy | 0.105872 | 0.157202 | 1.30 / 9.05 | 0.654910 | 0.092094 | 0.750000 |
| Left, 50 m | PID | 0.035120 | 0.164062 | 1.55 / 0.95 | 0.633138 | 0.088918 | 0.750000 |
| Straight, noisy | Proxy | 0.031026 | 0.159536 | 1.28 / 0.88 | 0.654910 | 0.047977 | 0.599708 |
| Straight, noisy | PID | 0.036744 | 0.173787 | 1.60 / 1.12 | 0.631398 | 0.062151 | 0.730016 |
| Right, 50 m, noisy | Proxy | 0.135260 | 0.213263 | 1.28 / 6.32 | 0.654910 | 0.086644 | 0.599708 |
| Right, 50 m, noisy | PID | 0.037266 | 0.173787 | 1.60 / 1.12 | 0.596168 | 0.097091 | 0.730016 |

The PID used its lane estimate for 480 of 480 clean cycles and 297 of 300 noisy cycles, including brief inertial predictions. A separate stationary test held heading inputs of +1, −1 and 0 rad for 2 s each. The wheel reached both limits, attained 0.750000 rad/s and returned to 0 rad. This test contributes no driving samples.

## Sensitivity to feedback gains

The sweep multiplies each of `Kp = 0.17`, `Ki = 0.012` and `Kd = 0.065` by 0.8, 1.0 or 1.2. Heading gain remains 1.25. Each table entry gives the **largest RMSE across the four roads** when only the named gain varies.

| Gain | 0.8× (m) | Default (m) | 1.2× (m) |
| --- | ---: | ---: | ---: |
| Kp | 0.041112 | 0.037266 | 0.034716 |
| Ki | 0.037079 | 0.037266 | 0.037433 |
| Kd | 0.037409 | 0.037266 | 0.037171 |

All **108 runs** passed across 27 gain combinations. The worst RMSE per combination ranged from 0.034542 to 0.041479 m. Across the grid, peak error reached 0.176009 m, minimum corner clearance was 0.589417 m and the longest recovery took 2.00 s.

Proportional gain had the largest effect here. The lowest worst-case RMSE occurred at `(0.204, 0.0096, 0.078)`, on the boundary of the grid. The defaults remain unchanged. Two speeds and one bend radius provide limited evidence for changing the calibration, particularly without tire slip, variable friction, steering delay or measured sensor noise.
