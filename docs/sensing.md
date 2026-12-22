# From virtual sensors to steering and braking

The controller receives lane boundary points, object-level camera and radar detections, yaw rate and speed. It fits a local lane, aligns observations to a common time and passes the resulting objects to the driver. The inputs are already structured. Image segmentation and radar point-cloud detection are outside this pipeline.

[Driver::step](../src/driver.cpp) copies a frame containing `Frame.sensors` before calling [Sensing::update](../src/sensing.cpp). The caller keeps the original observations. The driver uses the resulting lane estimate and world-frame objects for that control step. In direct world-object mode, it uses the supplied list and the map reference instead. The [SimOne adapter](../src/simone.cpp) handles device IDs and source selection. Its [conversion functions](../include/adas/simone_conversion.hpp) handle mounting poses, axes and units.

## Coordinate and time conventions

| Field | Meaning at the sensing interface |
| --- | --- |
| `Frame.time` | Current simulation time in seconds. Age is current time minus capture time. |
| `Frame.ego` | World position and yaw of the rear axle center. In sensor mode, `Sensors.speed` supplies signed longitudinal speed in m/s. |
| `leftLine` and `rightLine` | Points in rear-axle axes at the lane exposure. X points forward and Y left, in meters. |
| `camera` and `radar` | Object centers in body axes at their own capture times. Length and width describe the full box. Yaw is relative to the vehicle. |
| `Object.vel` | Object velocity minus ego translation at capture, expressed in body axes, in m/s. If a device reports derivatives in rotating axes, compensate the rotation before using this convention. |
| `Object.acc` | Absolute object acceleration resolved along the capture-time body axes, in m/s². |
| `yawRate` | Yaw rate in rad/s, positive counterclockwise. |

Camera and radar ages must be between 0 and 150 ms. IMU age must be between 0 and 100 ms. A lane exposure can have its own `lineAge`. A synchronized fixture that omits it inherits `cameraAge`. A current camera packet cannot make a stale lane measurement fresh. A repeated exposure cannot correct the estimate a second time.

## Recovering lane geometry

1. **Filter points.** Keep finite coordinates with X between −4 and 20 m and absolute Y below 14 m. Sort by X, breaking ties by Y. The nearest longitudinal sample must be no farther forward than 6 m, and the points must span at least 3 m. Two points define a straight line.
2. **Fit a boundary.** For three or more points, take up to nine evenly spaced samples from the ordered list. Form quadratic candidates from triples with sufficient separation. Minimize the sum of squared residuals capped at (0.18 m)² per point. At least 60% of observations must lie within 0.18 m of the seed. Recheck longitudinal coverage, then refit by least squares with weight `1 / (1 + (x / 10)²)`. Reject singular fits.
3. **Project to the rear axle.** For `y = a + bx + cx²`, solve `x + y y′ = 0` for the nearest point using five Newton steps. Take the signed distance along the left normal and add the signed boundary offset, positive half-width on the left and negative half-width on the right. Heading error is `−atan(y′)`. Convert boundary curvature `k` to centerline curvature using `k / (1 + offset × k)`.
4. **Check consistency.** The map lane width must be 2–6 m. One valid boundary can supply an estimate using this width. With both boundaries, reject an update when their implied center offsets differ by more than 0.8 m or headings by more than 0.15 rad. Otherwise average the two estimates. Positive lateral error means the vehicle lies left of the reference.

## Predicting through a missed exposure

Let `e` be lateral error, `ψ` heading error, `κ` curvature, `v` longitudinal speed and `ω` yaw rate. Between observations the predictor uses

```text
de/dt = v sin(ψ)
dψ/dt = ω − κ v cos(ψ) / (1 − κ e)
```

The integrator uses substeps of at most 20 ms and rejects a denominator below 0.25. Each valid lane measurement is advanced from its exposure time to the current frame. Corrections use gain `1 − exp(−Δexposure / 0.12 s)`. A lateral discrepancy above 1.6 m restarts the estimate. Prediction expires 0.30 s after the last accepted exposure.

The driver checks that lateral and heading differences from the local reference are below 0.65 m and 0.18 rad. A lane change, evasive offset or inconsistent estimate keeps steering on the planned reference. In telemetry, `camera_lane` means the lane estimate contributed to control. It can include a short inertial prediction. `control_error_m` and `control_heading_rad` give the errors actually used by the steering loop. The [steering study](tuning.md) evaluates the resulting trajectory independently.

## Aligning and matching objects

Reconstruct the rear-axle pose at capture by integrating backwards at constant speed and yaw rate. Add ego translation to the relative velocity before rotating into world axes. Propagate each object's position and velocity to the control time using its acceleration. This places asynchronous detections on a common time base.

A candidate pair must have the same class, center separation below 1.5 m and velocity difference below 4 m/s. Lateral separation must be at most 0.65 m and lateral velocity disagreement at most 1.5 m/s. The lateral checks help keep a sudden cut-in separate from a car traveling alongside.

Sort pairs by `distance + 0.18 s × velocity difference` and accept the lowest-cost still-unassigned pair at each step. Radar contributes 75% of longitudinal position, 25% of lateral position, 80% of velocity and 75% of acceleration. The camera supplies the matched heading. Use the larger length and width. Keep unmatched detections immediately. The algorithm makes one-frame associations without maintaining multi-frame identities. Misclassification can leave duplicates.

During normal road driving, one usable object stream can carry the frame. A valid empty list is distinct from a failed stream. Loss of both streams, invalid inertial data or a non-increasing clock triggers braking. The driver discards the lane filter after an invalid input so that a rejected measurement cannot seed the next prediction. The [platform adapter](simone.md) also checks completeness before authorizing lane changes or parking. Verify actual side and rear coverage before interpreting a clear detection list.

## Reproduce the measurements

After the [offline build](../README.md), run the focused tests from the repository root.

```sh
ctest --test-dir build -C Release -R "^(sensing|hazard_regression)$" -V
```

The [sensor test](../tests/sensing.cpp) generates points from world geometry and vehicle pose. It never passes the desired lateral or heading error to the estimator. These values come from the Release run.

| Input | Measured output |
| --- | --- |
| Straight road, one outlier on each side, left boundary in reverse order | Lateral error 0.3400 m and heading error 0.0450 rad |
| No new boundaries for 120 ms at 8 m/s and 0.2 rad/s yaw rate | Predicted lateral error 0.394689 m. The estimate expired by 340 ms. |
| Left bend of radius 50 m | Fitted curvature 0.0204705 m⁻¹ |
| Alternating ±0.10 m boundary bias at 40 ms intervals | Filtered RMSE 0.0165467 m over the last 70 of 80 samples |
| GPS offset −0.20 m and camera estimate +0.26 m, followed 50 ms later by a radar object 6 m ahead | First steering command −0.00375 rad. The next frame requested full braking and zero throttle. |

The first steering command reflects the 5 ms startup limit. The tests also reverse radar order, inject a cut-in and contradicting lateral observations, rotate the vehicle during a delayed detection and distinguish missing data from valid empty lists. [Hazard checks](../tests/hazards.cpp) confirm that a rejected frame leaves no lane prediction. The [parking tests](parking.md) use body-frame observations of adjacent vehicles and boundaries. These are synthetic measurements. Vehicle geometry, sensor coverage, clock alignment and steering sign still require platform calibration.

## Method reference

[OpenCV 4.11.0 fitLine2D](https://github.com/opencv/opencv/blob/4.11.0/modules/imgproc/src/linefit.cpp#L310-L415) illustrates iterative line fitting with robust M-estimator weights. Its implementation carries the [original Intel notice](https://github.com/opencv/opencv/blob/4.11.0/modules/imgproc/src/linefit.cpp#L1-L37) alongside the project's [Apache-2.0 license](https://github.com/opencv/opencv/blob/4.11.0/LICENSE). The deterministic quadratic candidates, weighted refit and parallel-curve conversion here were implemented independently. No OpenCV code or library is required.
