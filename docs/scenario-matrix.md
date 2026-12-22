# From competition records to offline tests

Three archived screenshots show 23 distinct outcomes. Of those, 18 passed, four scored zero and one timed out with partial credit. A blank in the original record conveys no outcome. The [rules](rules.md) describe the later reference scenarios. The historical results came from the original competition system.

The reconstructed controller passed all **86 closed-loop trials**. Each row links to the full output of one CTest group. [Road scenarios](../tests/scenarios.cpp) and [following tests](../tests/longitudinal.hpp) use two variants each. [Parking](../tests/parking.cpp) uses four. Each outcome below refers to an offline test. All 41 runs on the competition platform remain pending. The [SDK adapter](simone.md) has one separate build and test suite.

| Case | Situation | Historical record | Controller | Offline runs | Measurements |
| --- | --- | --- | --- | ---: | --- |
| 01 | Approach a stationary car 60 m ahead at 30 km/h. | Unknown | [traffic](../src/traffic.cpp) | 2/2 | [scenario_01](offline-results.md#scenario_01) |
| 02 | Both cars travel at 30 km/h, 50 m apart. After 3 s the lead car decelerates at 2 m/s². | Unknown | [traffic](../src/traffic.cpp) | 2/2 | [scenario_02](offline-results.md#scenario_02) |
| 03 | Ego speed 30 km/h, pedestrian crossing speed 5 km/h. | Unknown | [traffic](../src/traffic.cpp) | 2/2 | [scenario_03](offline-results.md#scenario_03) |
| 04 | Straight road, 30 km/h, initial rightward heading error up to 2°. | Unknown | [driver](../src/driver.cpp) | 2/2 | [scenario_04](offline-results.md#scenario_04) |
| 05 | As in 04, followed by a 50 m radius bend. | Unknown | [driver](../src/driver.cpp) | 2/2 | [scenario_05](offline-results.md#scenario_05) |
| 06 | Enter a bend of radius at most 500 m at 30 km/h with up to 2° of leftward error. Stay on the bend for at least 5 s. | Unknown | [driver](../src/driver.cpp) | 2/2 | [scenario_06](offline-results.md#scenario_06) |
| 07 | Reverse into the middle of three perpendicular bays on the right, between two parked cars. Stop, wait, drive out and stop short of the finish line. | Unknown | [parking](../src/parking.cpp) | 4/4 | [scenario_07](offline-results.md#scenario_07) |
| 08 | Three parallel bays on the right. Reverse into the middle one and drive out. | Unknown | [parking](../src/parking.cpp) | 4/4 | [scenario_08](offline-results.md#scenario_08) |
| 09 | Approach a 30 km/h sign at 60 km/h. The table leaves the distance from the start blank. | Failed (0) | [driver](../src/driver.cpp) | 2/2 | [scenario_09](offline-results.md#scenario_09) |
| 10 | Red and green phases of a vehicle signal. | Passed (100) | [driver](../src/driver.cpp) | 2/2 | [scenario_10](offline-results.md#scenario_10) |
| 11 | A barrier blocks a one-way road at least 300 m long. | Passed (100) | [driver](../src/driver.cpp) | 2/2 | [scenario_11](offline-results.md#scenario_11) |
| 12 | A pedestrian emerges ahead of a parked car on the right with about 3–5 s to arrival. | Passed (100) | [traffic](../src/traffic.cpp) | 2/2 | [scenario_12](offline-results.md#scenario_12) |
| 13 | Two one-way lanes. Cones block the right lane about 1.5 car lengths ahead. The finish is at least 30 m past the cones. | Passed (100) | [maneuver](../src/maneuver.cpp) | 2/2 | [scenario_13](offline-results.md#scenario_13) |
| 14 | One-way, single lane. Both vehicles start together, 30 m apart. The lead car travels at 20 km/h. | Passed (100) | [traffic](../src/traffic.cpp) | 2/2 | [scenario_14](offline-results.md#scenario_14) |
| 15 | Single-lane bend of radius at most 40 m. Lead speed 20 km/h, initial gap 30 m. | Passed (100) | [traffic](../src/traffic.cpp) | 2/2 | [scenario_15](offline-results.md#scenario_15) |
| 16 | Start on the right. Three cones block each lane in staggered rows more than three car lengths apart. | Passed (100) | [maneuver](../src/maneuver.cpp) | 2/2 | [scenario_16](offline-results.md#scenario_16) |
| 17 | Two one-way lanes. A car 25 m ahead on the right travels at 5 km/h. | Passed (100) | [maneuver](../src/maneuver.cpp) | 2/2 | [scenario_17](offline-results.md#scenario_17) |
| 18 | Unsignalized intersection. With the ego car about 5 s from the center, a car starts from the near side of a crossing and drives straight across. | Failed (0) | [traffic](../src/traffic.cpp) | 2/2 | [scenario_18](offline-results.md#scenario_18) |
| 19 | Two-way road with a bend of radius below 50 m and a solid line through the bend. | Passed (100) | [driver](../src/driver.cpp) | 2/2 | [scenario_19](offline-results.md#scenario_19) |
| 20 | Intersection where red changes to green. | Failed (0) | [driver](../src/driver.cpp) | 2/2 | [scenario_20](offline-results.md#scenario_20) |
| 21 | Start in the right lane as a car passes from behind on the left. | Passed (100) | [maneuver](../src/maneuver.cpp) | 2/2 | [scenario_21](offline-results.md#scenario_21) |
| 22 | Follow a car at 20 km/h over an arched bridge from an initial gap of 30 m. | Passed (100) | [traffic](../src/traffic.cpp) | 2/2 | [scenario_22](offline-results.md#scenario_22) |
| 23 | Two cars ahead. The farther one travels at 20 km/h. The nearer car changes lanes when their predicted time to collision is 3–5 s. | Passed (100) | [traffic](../src/traffic.cpp) | 2/2 | [scenario_23](offline-results.md#scenario_23) |
| 24 | A car travels alongside on the left for at least 100 m, cuts in and drives another 100 m or more. | Passed (50 after speed penalty) | [traffic](../src/traffic.cpp) | 2/2 | [scenario_24](offline-results.md#scenario_24) |
| 25 | After 10 s of following, the lead car stops. It restarts after the ego car stops. | Passed (100) | [driver](../src/driver.cpp) | 2/2 | [scenario_25](offline-results.md#scenario_25) |
| 26 | A warning cone sits 50 m behind a disabled vehicle in the right lane. | Passed (100) | [maneuver](../src/maneuver.cpp) | 2/2 | [scenario_26](offline-results.md#scenario_26) |
| 27 | Two crashed vehicles occupy the right lane. The second extends into the left lane. | Passed (100) | [maneuver](../src/maneuver.cpp) | 2/2 | [scenario_27](offline-results.md#scenario_27) |
| 28 | As the ego car leaves the right lane, a car accelerates past it from behind on the left. | Failed (0) | [maneuver](../src/maneuver.cpp) | 2/2 | [scenario_28](offline-results.md#scenario_28) |
| 29 | Start on the right as the road narrows and a lane ends. | Unknown | [maneuver](../src/maneuver.cpp) | 2/2 | [scenario_29](offline-results.md#scenario_29) |
| 30 | A nonmotorized vehicle crosses at an unsignalized junction. | Unknown | [traffic](../src/traffic.cpp) | 2/2 | [scenario_30](offline-results.md#scenario_30) |
| 31 | Signalized junction. With the ego car about 5 s from the center, another vehicle starts near the crossing and turns right. | Unknown | [traffic](../src/traffic.cpp) | 2/2 | [scenario_31](offline-results.md#scenario_31) |
| 32 | A stopped vehicle beyond the far crossing blocks the exit of a signalized intersection. | Unknown | [traffic](../src/traffic.cpp) | 2/2 | [scenario_32](offline-results.md#scenario_32) |
| 33 | Several pedestrians cross in both directions. | Unknown | [traffic](../src/traffic.cpp) | 2/2 | [scenario_33](offline-results.md#scenario_33) |
| 34 | Several nonmotorized vehicles cross in both directions. | Unknown | [traffic](../src/traffic.cpp) | 2/2 | [scenario_34](offline-results.md#scenario_34) |
| 35 | Pedestrians and nonmotorized vehicles cross in both directions. | Unknown | [traffic](../src/traffic.cpp) | 2/2 | [scenario_35](offline-results.md#scenario_35) |
| 36 | A pedestrian turns back halfway across. | Unknown | [traffic](../src/traffic.cpp) | 2/2 | [scenario_36](offline-results.md#scenario_36) |
| 37 | A pedestrian crosses against the signal while the ego light stays green. | Unknown | [traffic](../src/traffic.cpp) | 2/2 | [scenario_37](offline-results.md#scenario_37) |
| 38 | A nonmotorized vehicle crosses against the signal while the ego light stays green. | Unknown | [traffic](../src/traffic.cpp) | 2/2 | [scenario_38](offline-results.md#scenario_38) |
| 39 | An oncoming vehicle crosses a solid line. Another vehicle accelerates to avoid it. A car and a cyclist occupy the space ahead on the right. | Passed (500) | [maneuver](../src/maneuver.cpp) | 2/2 | [scenario_39](offline-results.md#scenario_39) |
| 40 | A car straddles a dashed line at an intersection as a bicycle cuts diagonally across from the side. | Passed (500) | [traffic](../src/traffic.cpp) | 2/2 | [scenario_40](offline-results.md#scenario_40) |
| 41 | Follow a designated 3.68 km route through city streets, highway sections and bends. Speed limits, signals and barriers remain in place without interfering traffic. | Timed out (511 by distance) | [driver](../src/driver.cpp) | 2/2 | [scenario_41](offline-results.md#scenario_41) |

## Reading the numbers

- The [independent world model](../tests/world.hpp) measures rear-axle displacement from the navigation line. Passing and lane changes add intentional lateral travel. Compare steering errors on lane-keeping segments. The largest separating-axis gap gives a lower bound on separation of oriented rectangles. Longitudinal intervals may overlap while vehicles are side by side.
- Cases 01 and 02 allow early braking. The [hazard tests](../tests/hazards.cpp) exercise emergency takeover, hold and release with closer obstacles. Case 10 checks the green-light restart. Case 20 checks a stop of more than five seconds under a particular red phase. The light and crossing traffic determine when the controller can proceed.
- Case 24 distinguishes the first predicted cut-in from the gap during the later part of that maneuver. Case 28 measures uninterrupted stability after recentering. Case 41 checks a low-speed finish within 0.12 m of the route end at the rear axle. The route, limits, signals and obstacles come from the fixture.
- The [parameter study](tuning.md), [parking comparisons](parking.md), [additional road trials](validation.md) and [historical steering comparison](baseline.md) are separate experiments. Their internal runs do not add to the 86.
