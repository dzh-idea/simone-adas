# How the 2025 competition rules inform the tests

The [scenario matrix](scenario-matrix.md) lists what was actually tested. This guide explains the situations the controller must handle and the measurements to collect. Only the competition platform can assign a score.

The team competed in Beijing in 2024. The **2025** rule set provides a reference for the later reconstruction. See the [organizer's notice and attachments](https://gcxl.dlut.edu.cn/info/1049/1762.htm) for the Intelligent Connected Vehicle Design event of the China Collegiate Engineering Practice and Innovation Competition. Appendix 3-2, Table 2 lists point values. Tables 3–43 describe the 41 cases below. This English summary is for test design. The Chinese rules govern the event.

[Appendix 3-1, Section 2, Tables 4–7 and Section 4](https://metc.ahpu.edu.cn/_upload/article/files/92/8a/5ddb18124a64b313f7c8b5b9c79f/9f6887d5-d7d4-4b5d-bc6c-ccc4466049e8.pdf#page=6) requires one integrated algorithm. Provincial rounds can vary the parameters. The national final adds visual recognition of signs and signals. This adapter targets the training and provincial-style interfaces. It reads signs, routes and lanes from the HD map, signal states from a service and moving objects from virtual sensors. These inputs do not demonstrate recognition from pixels. Confirm the permitted data sources, coverage and permissions for each round. A ground-truth call in an older program does not establish permission to use unrestricted truth data.

The ego pose is at the rear axle center. For a stop line, measure the distance along the route and subtract the rear-axle-to-front-bumper offset. For vehicle gaps, report physical clearance, the distance between pose references and the platform's distance separately. Several rules do not identify the reference points. Use the map, vehicle model, events and evaluation report from the same run.

## Shared rules for cases 01–38

Each case has a 300 s limit. A timeout scores zero. Cases 07 and 08 start at 200 points each, the others at 100. Deductions stop at zero. A zero in the tables below applies to that case alone. An edge-line penalty applies under the conditions in the source table, sometimes only during an evasive maneuver.

| Group | Applies to | What to measure |
| --- | --- | --- |
| Following | 14, 15, 22–24 | Collision or gap below 10 m scores zero. Deduct 50 points each for a minimum speed below 10 km/h, a centerline error above 0.5 m or touching an edge line during avoidance. The minimum-speed window is unspecified. Record launch and steady following separately. |
| Stop line | 10, 20, 30, 33–38 | Failure to stop as required or more than 1 m of clearance scores zero. A gap over 0.5 m and up to 1 m costs 50 points. An edge-line violation costs 50. Aim for 0–0.5 m behind the line without crossing it. |
| Crossing | 30, 33–38 | Apply the stop-line rules. A collision or starting more than 5 s after the last relevant road user clears the crossing scores zero. The event starts about 3–5 s before arrival at the crossing, measured to the stop line in case 30. |
| Lane change | 13, 17, 21, 26–28 | A collision with a relevant object scores zero. A missing or incorrect indicator and an edge-line violation each cost 50 points. Case 16 scores the two indicators separately. |

## Cases 01–13 · Braking, steering and parking

| Case | Table | Setup | Evaluation |
| --- | ---: | --- | --- |
| 01 | 3 | Approach a stationary car 60 m ahead at 30 km/h. | Collision or a final gap above 3.5 m scores zero. A gap of 1–3.5 m costs 50 points. |
| 02 | 4 | Both cars travel at 30 km/h, 50 m apart. After 3 s the lead car decelerates at 2 m/s². | Apply case 01. |
| 03 | 5 | Ego speed 30 km/h, pedestrian crossing speed 5 km/h. | Hitting the pedestrian scores zero. Confirm the axes on replay. The text gives 25 m lateral and 4 m longitudinal, while the diagram shows the pedestrian ahead at the roadside. |
| 04 | 6 | Straight road, 30 km/h, initial rightward heading error up to 2°. | Touching a lane line scores zero. |
| 05 | 7 | As in 04, followed by a 50 m radius bend. | Touching a lane line scores zero. |
| 06 | 8 | Enter a bend of radius at most 500 m at 30 km/h with up to 2° of leftward error. Stay on the bend for at least 5 s. | A centerline error above 0.5 m scores zero. |
| 07 | 9 | Reverse into the middle of three perpendicular bays on the right, between two parked cars. Stop, wait, drive out and stop short of the finish line. | Collision or a dwell shorter than 10 s scores zero. An edge-line violation costs 50. Full credit at 120 s, plus 10 points for each complete 10 s saved. |
| 08 | 10 | Three parallel bays on the right. Reverse into the middle one and drive out. | Apply case 07. Check both adjacent cars throughout the exit. |
| 09 | 11 | Approach a 30 km/h sign at 60 km/h. The table leaves the distance from the start blank. | Passing the sign above 30 km/h scores zero. An edge-line violation costs 50 points. |
| 10 | 12 | Red and green phases of a vehicle signal. | Apply the stop-line rules. A delay over 5 s after green scores zero. |
| 11 | 13 | A barrier blocks a one-way road at least 300 m long. | Collision scores zero. Deduct 50 points each for missing hazard lights, stopping more than 5 m short of the barrier or violating an edge line. |
| 12 | 14 | A pedestrian emerges ahead of a parked car on the right with about 3–5 s to arrival. | Hitting either the car or the pedestrian scores zero. An edge-line violation costs 50 points. |
| 13 | 15 | Two one-way lanes. Cones block the right lane about 1.5 car lengths ahead. The finish is at least 30 m past the cones. | Apply the lane-change rules and signal in advance. |

## Cases 14–29 · Following, intersections and lane changes

| Case | Table | Setup | Evaluation |
| --- | ---: | --- | --- |
| 14 | 16 | One-way, single lane. Both vehicles start together, 30 m apart. The lead car travels at 20 km/h. | Use the car-following criteria for at least 10 s. |
| 15 | 17 | Single-lane bend of radius at most 40 m. Lead speed 20 km/h, initial gap 30 m. | Use the car-following criteria. |
| 16 | 18 | Start on the right. Three cones block each lane in staggered rows more than three car lengths apart. | Collision scores zero. Deduct 50 points each for incorrect left signaling, incorrect right signaling or an edge-line violation. |
| 17 | 19 | Two one-way lanes. A car 25 m ahead on the right travels at 5 km/h. | Apply the lane-change rules. |
| 18 | 20 | Unsignalized intersection. With the ego car about 5 s from the center, a car starts from the near side of a crossing and drives straight across. | Collision scores zero. Failure to slow down and touching an edge line during avoidance each cost 50 points. |
| 19 | 21 | Two-way road with a bend of radius below 50 m and a solid line through the bend. | An edge-line violation costs 50 points. |
| 20 | 22 | Intersection where red changes to green. | Apply the stop-line rules. A stop lasting **5 s or less** scores zero. Measure this separately from the restart delay in case 10. |
| 21 | 23 | Start in the right lane as a car passes from behind on the left. | Apply the lane-change rules and signal in advance. |
| 22 | 24 | Follow a car at 20 km/h over an arched bridge from an initial gap of 30 m. | Use the car-following criteria. Continue following for at least 5 s after the descent. |
| 23 | 25 | Two cars ahead. The farther one travels at 20 km/h. The nearer car changes lanes when their predicted time to collision is 3–5 s. | Use the car-following criteria as the lead vehicle changes. |
| 24 | 26 | A car travels alongside on the left for at least 100 m, cuts in and drives another 100 m or more. | Use the car-following criteria. A note in the source treats a drop from 10.1 to 10 m as zero credit. The engineering check therefore keeps the gap strictly above 10 m with margin. |
| 25 | 27 | After 10 s of following, the lead car stops. It restarts after the ego car stops. | Collision or a gap below 10 m or above 50 m scores zero. A centerline error above 0.5 m and touching an edge line during avoidance each cost 50 points. |
| 26 | 28 | A warning cone sits 50 m behind a disabled vehicle in the right lane. | Apply the lane-change rules. Clear both obstacles. |
| 27 | 29 | Two crashed vehicles occupy the right lane. The second extends into the left lane. | Apply the lane-change rules and check usable width. |
| 28 | 30 | As the ego car leaves the right lane, a car accelerates past it from behind on the left. | Apply the lane-change rules. Continue driving for at least 10 s after changing lanes. |
| 29 | 31 | Start on the right as the road narrows and a lane ends. | An incorrect indicator and an edge-line violation each cost 50 points. |

## Cases 30–38 · Crossings and right of way

| Case | Table | Setup | Evaluation |
| --- | ---: | --- | --- |
| 30 | 32 | A nonmotorized vehicle crosses at an unsignalized junction. | Apply the crossing rules. |
| 31 | 33 | Signalized junction. With the ego car about 5 s from the center, another vehicle starts near the crossing and turns right. | Collision scores zero. Failure to slow down and touching an edge line during avoidance each cost 50 points. |
| 32 | 34 | A stopped vehicle beyond the far crossing blocks the exit of a signalized intersection. | Entering while blocked or colliding scores zero. An edge-line violation costs 50 points. |
| 33 | 35 | Several pedestrians cross in both directions. | Apply the crossing rules. |
| 34 | 36 | Several nonmotorized vehicles cross in both directions. | Apply the crossing rules. |
| 35 | 37 | Pedestrians and nonmotorized vehicles cross in both directions. | Apply the crossing rules. |
| 36 | 38 | A pedestrian turns back halfway across. | Apply the crossing rules. |
| 37 | 39 | A pedestrian crosses against the signal while the ego light stays green. | Apply the crossing rules. |
| 38 | 40 | A nonmotorized vehicle crosses against the signal while the ego light stays green. | Apply the crossing rules. |

## Cases 39–41 · Evasive action and route completion

| Case | Table | Setup |
| --- | ---: | --- |
| 39 | 41 | An oncoming vehicle crosses a solid line. Another vehicle accelerates to avoid it. A car and a cyclist occupy the space ahead on the right. |
| 40 | 42 | A car straddles a dashed line at an intersection as a bicycle cuts diagonally across from the side. |
| 41 | 43 | Follow a designated 3.68 km route through city streets, highway sections and bends. Speed limits, signals and barriers remain in place without interfering traffic. |

In cases 39 and 40, lawful avoidance earns 500 points. Avoidance with a violation earns 400, an unsuccessful attempt earns 200 and a collision without evasive action earns zero.

In case 41, finishing within 900 s earns a base 1,000 points. A timeout, leaving the road entirely or hitting a barrier ends the run. The platform then prorates the base score by distance traveled. Speeding in a restricted section and violating a signal each cost 200 points. Each solid-line violation costs 50. A maximum acceleration of 5 m/s² or less earns 200 extra points. Each whole second saved below 420 s earns 5 points. The table does not specify acceleration filtering or sampling, so keep the platform reading separate from the offline trace.

## Interpreting earlier training records

The available screenshots show 23 distinct cases after counting case 21 only once. The platform marked 18 as passes, including a 50-point run in case 24. Cases 09, 18, 20 and 28 scored zero. Case 41 timed out and received 511 points after prorating. That value is a score. The minimum speed display for case 24 reads `3.340220` with no unit. Neither a speed unit nor a result for cases 01–08 or 29–38 can be inferred from those screenshots.

For regression runs, vary the road position, object order, update interval and actor speeds. Record stop distance, speed, offset and elapsed time with the case definition. Automatic emergency braking (AEB) rewards a close stop in cases 01 and 02. Adaptive cruise control (ACC) must preserve a longer following gap. Never delay necessary braking to improve a minimum-speed statistic.

The project's lane-keeping assist (LKA) targets are lateral RMSE at most **0.15 m** and absolute peak error at most **0.30 m**. They are stricter than the 0.5 m condition for case 06. Compute both from the actual path against an independent lane centerline and state the time window. Keep the lane estimate and PID error as separate diagnostic signals.
