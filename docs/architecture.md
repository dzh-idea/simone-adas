# How the driver chooses one command per frame

[Driver::step](../src/driver.cpp) accepts a [Frame](../include/adas/types.hpp) and returns one `Command` with steering, pedals, gear and lights. Road driving combines a local path with speed constraints and emergency checks. Only an explicit parking mission can select reverse. Both entry points share the vehicle dimensions and actuator limits in [Config](../config/default.conf).

The C++ core has no SimOne dependency. The [optional session](../src/simone.cpp), [map adapter](../src/simone_map.cpp) and [field conversions](../include/adas/simone_conversion.hpp) supply SDK data. In offline tests, the [vehicle model](../tests/world.hpp) integrates the commanded pedals and wheel angle to generate the next pose. The scenario cannot directly set a control output. The [historical LKA replay](baseline.md) is a separate experiment.

## From a measurement to a road reference

1. **Check time and health.** The first road update uses 50 ms for calculations that require a time step. Steering has a smaller startup allowance. Subsequent intervals must be positive and at most 0.5 s. Invalid pose, map or object data trigger braking and clear the sensing and feedback history. During road driving the hold retains the last steering angle. Reset the driver and load a new route between independent cases.
2. **Align observations.** With a sensor packet, [Sensing](sensing.md) reconstructs the capture pose, advances objects to the current time and fits lane boundaries. The lane estimate can propagate for up to 0.30 s without a new exposure. If it expires, a valid map can still guide the car. Losing both detection streams triggers braking.
3. **Project onto the route.** [Route](../src/route.cpp) removes adjacent duplicates and accumulates arc length. A projection gives station `s`, left-positive displacement `d` and tangent heading. The first projection searches the route. Subsequent searches focus on 6 m behind to 30 m ahead of the previous station. Extending the end tangents keeps rear traffic from collapsing onto the start point. A rejected replacement preserves the stored route. The adapter withholds normal driving after a failed mission refresh.
4. **Evaluate traffic.** [Traffic](../src/traffic.cpp) projects each object's velocity and oriented box onto its local tangent. The [maneuver planner](../src/maneuver.cpp) chooses a corridor. The driver then checks that corridor, limits speed, computes steering and arbitrates braking. The SDK session sends one `SetDrive` request per running frame. Lighting and evaluation use separate calls.

## Steering and lane keeping

Let `e` be the rear axle's signed error to the desired path and `ψ` its yaw relative to the tangent. During a lane change or evasive offset the shifted reference defines both errors. For ordinary tracking the driver can use the lane estimate if lateral and heading disagreement stay below 0.65 m and 0.18 rad. While that estimate remains active, the controller tracks the slowly varying difference with a 0.6 s time constant and removes 65% of the estimated lateral bias. A persistent map error can therefore influence the result.

```text
q = clamp(8.33 / max(v, 2), 0.45, 1.15)
δ = atan(L × κ) − q × [Kh × ψ + q × (Kp × e + Kd × filtered_rate) + Ki × proposed_integral]
```

- The wheelbase `L` is 2.7 m. Road curvature comes from the previewed route. When curvature estimates agree within 0.02 m⁻¹, the driver blends 80% map with 20% camera curvature. During a shift, it samples the local path to estimate curvature.
- The derivative input is limited to ±4 m/s and filtered with a 0.12 s time constant. A reference change supplies zero raw derivative on that step. The candidate integral is limited to ±1.2 m·s. The driver clears accumulated error during a shift and below 0.15 m/s. At steering saturation it stores a new integral only when the error helps unwind saturation.
- Default gains are `Kp = 0.17`, `Ki = 0.012`, `Kd = 0.065` and `Kh = 1.25`. An observed oncoming intrusion can raise proportional gain by up to 50% while the front corner has room to move within the chosen corridor. See the [gain sweep](tuning.md).
- Front-wheel angle is limited to ±0.55 rad and its rate to ±0.75 rad/s. At the first road projection after initialization or a route replacement, steering travel uses at most **5 ms**. From zero this permits **0.00375 rad**. The next samples use the measured interval. The [SDK conversion](simone.md) still needs vehicle-specific calibration.

## Longitudinal control and braking priority

For an object ahead, the projected bumper gap `g` is its relative station minus its projected half-length and the rear-axle-to-front-bumper distance. A forward object must occupy or be entering the relevant corridor. The driver also checks lateral overlap at predicted bumper contact so that a fast cut-through between forecast samples can trigger braking. Among eligible targets the smaller gap wins, with slower longitudinal speed breaking ties.

### Speed constraints and normal following

The plan combines cruise speed, posted and upcoming limits, curvature, route end, signals, traffic and remaining braking distance. A speed envelope reserves one control interval before the next update. The nominal service deceleration is 2.5 m/s². The current speed limit has a 0.05 m/s margin. An upcoming reduction reserves 1 m and 0.12 m/s. Curvature limits speed to `sqrt(2.6 / |κ|)` over a preview of up to 85 m.

For lead speed `u`, clipped to zero when negative, the moving-lead feedback is

```text
desired_gap   = 11.3 m + 1.9 s × u
follow_speed  = max(0, u + 0.46 × (g − desired_gap))
target_speed  = min(speed_envelope, follow_speed)
```

Ordinary ACC approaches the speed request over 0.5 s. It limits the change in net acceleration to 4 m/s³, then enforces the independent speed ceiling. A straddling lead that may obscure cross traffic, an active or signaled lane change, a stop-line request or a crossing conflict bypasses this smoothing. Pedal conversion compensates for grade using `9.81 × sin(grade)`.

After more than 4 s of qualifying close following, a car can enter queue behavior. Discontinuities in target timing, gap or speed reset the accumulated following time. A stopped queue uses an 11.3 m target with a 0.25 m braking allowance. An isolated stationary obstacle uses 0.8 m. These are different stopping tasks. The queue detector uses continuity of motion and can confuse similar cars in dense traffic.

If the lead disappears, the speed request cannot exceed current speed for the first 0.35 s. For a recently lost moving lead, the driver marks the return to cruise during the first 1.25 s outside a maneuver. Positive acceleration then rises at up to 4 m/s³ and tapers near the target. The same restart logic applies after emergency braking. This upper bound on acceleration never delays a stronger braking request.

### Close passes, actual intrusions and immediate threats

A close pass between two oncoming vehicles can develop into an intrusion. The controller distinguishes three situations.

| Observation | Decision |
| --- | --- |
| Two oncoming cars may pass very close to each other | Outside an active shift, `Traffic::opposingRisk` checks the nearest exposed car on each side and a faster car passing it farther out. It evaluates projected lateral overlap and both vehicles' tails. A legal escape lane must remain available at both current and possible resumed speed. With no such escape the driver can remove throttle and brake toward 2 m/s under the default calibration. A one-sided exposure may shift the reference halfway into a clear strip within the lane. A blocked strip or threats on both sides suppress that bias. |
| An oncoming target is entering the driving corridor | The planner checks for a permitted, unoccupied escape lane. If unavailable, it holds an in-lane avoidance request and brakes. For a tracked oncoming car with sufficient stopping reserve, the emergency branch may build pressure progressively. This requires a grade magnitude below 0.02 rad, an interval of 5–100 ms, no line stop or yield, and room for braking, response delay, one sample of travel and the gap margin. |
| A footprint conflict, critical closing target or imminent crossing appears | Request zero throttle and full braking immediately. A second urgent obstacle overrides a pressure ramp regardless of detection order. Losing the critical detection on the next sample cannot release the full-brake hold. Invalid input also produces a braking command. |

For a positive gap, time to collision is `g / (v − u_signed)` only when closing speed exceeds 0.0001 m/s. Otherwise it is infinite. A nonpositive gap gives zero. The emergency check combines overlap, a 1.15 s threshold, closing speed and braking distance. The time threshold alone does not determine the command. Emergency and full-brake holds have separate timers, each renewed for 0.45 s when its condition applies. A stationary hazard still overlapping the path within 5 m can renew the hold even after the car stops.

The opposing-pass response can strengthen ordinary braking but never weaken it. Progressive pressure uses a nominal 64 m/s³ ramp in the simulated actuator. Immediate hazards, transitions and other constraints can exceed that value. Neither 4 nor 64 m/s³ is a global jerk guarantee.

## Intersections, lane changes and parking

**Crossings.** Intersect each target's lateral occupancy interval with its longitudinal reachability over a 6 s horizon. Occupancy stays relevant even after braking changes the ego arrival time. An occupied crossing or blocked exit can require waiting on green. The desired bumper gap at a stop line is 0.24 m. Red or unresolved lights without a usable line trigger braking. A distant red light constrains speed while allowing an earlier maneuver when enough room remains.

**Lane changes.** Project traffic every 0.2 s through the nominal 3.5 s maneuver plus a short buffer, limiting longitudinal acceleration estimates to −6 through +5 m/s². An ordinary change requires permission, a usable gap and 1 s of signaling. Overlay the quintic displacement `10z³ − 15z⁴ + 6z⁵` on the original route, where `z` is normalized distance through the transition. For nearby static obstacles, sweep the oriented vehicle rectangle in 0.15 m steps. Recheck the destination as the car moves. After the early portion of the shift, returning also requires permission and a clear original lane.

A shift settles near its endpoint with less than 0.22 m lateral error, less than 0.055 rad heading error, remaining route and 0.35 s of stability. A temporary pass permits a return once clear. A requested merge retains the new lane. Progress time resets after more than 0.5 m of advance. Waiting cannot override emergency braking, and there is no general network rerouter for a blocked road.

**Parking.** The [parking planner](../src/parking.cpp) runs only when a parking exit is supplied. The default budget permits two changes of direction, drive → reverse → drive. [Centered parking](../config/centred.conf) allows up to four. When needed, a parallel maneuver adds a forward alignment before the dwell and a short reverse segment before departure. A direct path can still use only two changes. Both profiles use the same vehicle dimensions and collision margins. The centered profile also tapers the target speed with remaining distance, adds feedforward from the slope of that speed profile and limits nominal acceleration changes to 4 m/s³ on a clear path. A failed clearance check requests braking immediately.

Before shifting, the vehicle must settle below 0.01 m/s for at least 0.2 s with steering aligned. The brake remains applied across the shift. The stationary dwell lasts at least 10.2 s. An occupied target can trigger reselection after stopping on approach. The parking controller rejects update gaps above 0.25 s and restarts its dwell timer after an interruption. Eight seconds of valid observations without a feasible bay end the default search in a braked failure state. See the [parking tests and clearance measurements](parking.md) for differences between the two budgets.

## Checks to reproduce

After the [offline build](../README.md), run the focused tests.

```sh
ctest --test-dir build -C Release -R "^(sensing|hazard_regression|scenario_14|scenario_25|scenario_39|parking_centred)$" -V
```

[Hazard regressions](../tests/hazards.cpp) exercise both sides, reverse the detection order, block potential escape strips, add an urgent second target and remove a moving lead at 50 and 80 ms intervals. These examples from the Release [scenario runs](offline-results.md) use the first variant at 50 ms.

| Case | Observation |
| --- | --- |
| 14, steady following | Minimum reported lead gap 21.8437 m. Peak discrete longitudinal jerk 4.0000 m/s³. |
| 25, stop and restart | Minimum lead gap 11.5303 m. One stop. Peak jerk 4.2779 m/s³. |
| 39, opposing traffic | Braking began at 0 s. Emergency mode began at 1.2000 s. Minimum body clearance 1.9467 m, peak jerk 64.0000 m/s³, zero contacts and zero edge exits. |
| 40, traffic straddling the lane | Braking began at 0 s without entering emergency mode. Peak jerk reached 122.5000 m/s³. |

The road fixture computes jerk from successive realized longitudinal accelerations, including the stop at zero speed. Its planar geometry, sampled clearances and simplified actuators limit what these runs demonstrate. Tight turns, stacked roads and overlapping route segments still require validation against the actual platform and map.
