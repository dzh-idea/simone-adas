# What the historical lane-keeping replay can show

A 17,400-byte C++ file retained by the team records the waypoint, frame, obstacle, indicator and evaluation logic of an earlier controller. Its two-argument steering helper and vehicle calibration are unavailable. The [historical replay](../legacy/lka/README.md) reproduces observable decisions. The [maintained driver](../src/driver.cpp) implements its own lateral PID, heading damping, curvature feedforward and longitudinal control. It has no runtime dependency on the replay.

| Experiment | Input and scope |
| --- | --- |
| Decision replay | Feed identical recorded-format synthetic frames to a portable behavioral model. The examples include a steering input before the original multiplier. |
| Steering proxy | Supply a geometric preview law for the missing helper. Compare a reference scaling with an explicit calibration for the synthetic bicycle model. |
| Current controller | Run the maintained C++ driver on its own vehicle state, or feed it the same recorded states to compare commands. No original controller code runs in this path. |

See the [source notes](references.md) for attribution. The optional historical adapter accepts an authorized original only after a file hash check. It isolates the relevant decisions behind input guards. The original platform entry point, screenshots, SDK, credentials and generated source remain outside the distribution.

## Replay the decisions

Use the [offline build](../README.md) with the default `ADAS_BUILD_LEGACY=ON`. The [replay instructions](../legacy/lka/README.md) include direct executable commands for single- and multi-configuration builds.

```sh
ctest --test-dir build -C Release -R "^(archive_file|current_side_by_side|snapshot_outputs|archive_closed_loop|current_closed_loop)$" -V
```

The public [ten-frame input](../legacy/lka/examples/frames.csv) and [road](../legacy/lka/examples/road.csv) produce the [expected output](../legacy/lka/tests/expected.csv) within 10⁻⁶. The replay counted three missing-target guards and one equal-speed guard. At 0.10 s the historical model requested raw brake 23.6000004 alongside throttle 0.05. At 0.45 s its normalized steering request reached 1.2. These signals are diagnostic values outside the valid command contract. They must never be forwarded to an actuator.

An earlier private comparison of the guarded original and portable model matched on the ten-frame example and a separate 6,000-frame boundary test, including cumulative values. The public CTest suite checks the portable model. Reproducing the private comparison requires the authorized source. Agreement on those inputs cannot establish equivalence for other histories or recover the missing steering calibration.

## Constant-speed comparison

The [comparison harness](../legacy/lka/src/cli.cpp) runs a straight road and left and right bends of radius 80 m at 5, 10 and 14 m/s. Each trial covers 320 steps at 50 ms and includes the final point for **321 samples**. The rear axle starts 0.12 m left of center with a +2° heading error. A −2° step is applied at 6 s. Four integration substeps advance the bicycle model per command.

The reference proxy uses the historical 1.5 multiplier after a preview calculation with an assumed 2.85 m wheelbase and normalized steering scale. Running `lka_replay --closed-loop` without `--calibrated` reproduces a diagnostic failure. It passes **8/9** conditions and exits with code 1. At 14 m/s on the right bend it reaches **0.1633208 m RMSE** and **0.3259457 m peak error**, above both thresholds.

With `--calibrated` the proxy uses the synthetic plant's 2.7 m wheelbase and compensates for the multiplier and sign convention. This changes only the assumed steering input. The acceptance thresholds are unchanged. Each trial requires RMSE at most 0.15 m, absolute peak error at most 0.30 m, no lane departures, at least 98% nominal progress and steering rate within 0.75 rad/s.

The following values are from the Release `current_closed_loop` test. Each controller advances an independent trajectory. The last column is a separate comparison on shared inputs. It measures the RMS difference in requested steering when a second instance of the maintained driver sees the historical model's states.

| Road | Speed (m/s) | Calibrated proxy RMSE (m) | Proxy peak (m) | Current RMSE (m) | Current peak (m) | Shared-state steering RMS difference (rad) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Straight | 5 | 0.0366926 | 0.1479405 | 0.0456994 | 0.1555988 | 0.0076087 |
| Straight | 10 | 0.0476736 | 0.1795268 | 0.0432779 | 0.1740538 | 0.0045410 |
| Straight | 14 | 0.0602857 | 0.2146357 | 0.0497710 | 0.1937205 | 0.0032650 |
| Left, 80 m | 5 | 0.0356105 | 0.1479405 | 0.0457288 | 0.1555988 | 0.0079057 |
| Left, 80 m | 10 | 0.0566665 | 0.1795268 | 0.0447626 | 0.1740538 | 0.0074606 |
| Left, 80 m | 14 | 0.0822325 | 0.2146357 | 0.0532075 | 0.1937205 | 0.0061105 |
| Right, 80 m | 5 | 0.0386232 | 0.1479405 | 0.0457130 | 0.1555988 | 0.0079327 |
| Right, 80 m | 10 | 0.0567945 | 0.1795268 | 0.0422201 | 0.1740538 | 0.0075196 |
| Right, 80 m | 14 | 0.0819004 | 0.2146357 | 0.0474831 | 0.1937205 | 0.0069865 |

Both the calibrated proxy and the current driver passed **9/9**. The proxy had lower RMSE at 5 m/s on all three roads. The maintained driver had lower RMSE at 10 and 14 m/s. The [separate PID sensitivity study](tuning.md) tests 50 m bends, a different perturbation time and noisy lane observations. Its results should be read separately.

## How historical decisions became regression tests

The line numbers below refer to the retained file. The tests in this repository specify the desired behavior of the current implementation.

| Original location | Failure or ambiguity | Regression coverage |
| --- | --- | --- |
| Line 66, waypoints | A successful query with no points could still reach `back()`. A single waypoint could produce an empty centerline. | [Contracts](../tests/unit.cpp) reject empty, one-point, repeated or nonfinite route geometry without losing the previous route. The SDK map adapter first resolves a single mission waypoint to a centerline. |
| Lines 110–154, input validity | Processing continued after acquisition failed. An index equal to the valid count could refer to unused storage. | Separate missing data, valid empty lists and detections behind or beside the car. [SDK conversion tests](../tests/simone_conversion.cpp) check capacities, coordinates and time. |
| Lines 130–175, object selection | A car 7 m behind could mask one 30 m ahead under nearest-distance selection. The original comparison uses increasing route station to identify a forward object. | Project signed station and filter by forward clearance. Vary ordering, bends and headings in the unit tests and cases 14, 15 and 23. |
| Lines 215–330, maneuvers | Frame counters and object counts changed the gear and brake branches. A lane switch could discard intermediate waypoints. | Cases 13, 16, 21 and 26–29 check timing, markings, predicted occupancy, rechecks and subsequent merges. Road driving stays in drive. |
| Lines 264–280 and after 317, braking | Equal speeds could produce a zero denominator. Later logic could restore throttle or clear braking. | [Boundary checks](../tests/regression.cpp) exercise front, adjacent and rear objects together. A nonpositive gap gives zero TTC. With positive clearance, only a closing target has finite TTC. Check mutually exclusive pedals and release after the hazard clears. |
| Line 331, steering | The 1.5 multiplier alone cannot identify the original steering law. | Compare both proxy scalings and independently enforce the current driver's angle and rate limits. |
| Session lifecycle | Map loading could wait indefinitely. Route failure could end the program early. Several paths could submit commands. | The [adapter](simone.md) bounds map loading, submits one drive request per running frame and checks evaluation saving and termination separately. Official platform behavior remains unverified. |

## Limits of the historical record

The [training records](rules.md) show 23 distinct cases, 18 passes and five unsuccessful runs. Case 24 passed with a 50-point deduction. Case 41 timed out and received 511 points after prorating. The other 18 cases are unobserved. These records do not include matching per-frame pose, speed, braking and body geometry for a paired analysis. A percentage improvement in historical tracking, clearance, parking, collision rate or run time cannot be inferred. The [current trial records](offline-results.md) describe the reconstructed offline implementation.
