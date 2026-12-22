# Reproducing the offline results

Start in a clean checkout. Run one of the builds in the [main guide](../README.md). On Windows, verify that the executable matches the configured generator. A Visual Studio build places the demo in `build/Release/`. A single-configuration Ninja build uses `build/`. Never reuse a build tree across generators or development kits.

The [Windows verification script](../scripts/verify.ps1) discovers the x64 C++ workload with `vswhere` and checks the available generators. Visual Studio 2022 needs CMake 3.21+ here. The [Visual Studio 2026 generator](https://cmake.org/cmake/help/latest/generator/Visual%20Studio%2018%202026.html) requires CMake 4.2 or later. When the CMake on `PATH` lacks the generator, the script also checks the bundled copy. The SDK comparison below used Visual Studio 2022.

## Tested configurations

| Build | Test count with Python | Coverage |
| --- | ---: | --- |
| GNU C++ 15.2, Ninja, Release | 77 | Standard library core, offline scenarios, legacy comparisons |
| GNU C++ 9.3, Ubuntu 20.04, Ninja, Release | 77 | Offline Linux build, legacy comparison, plots and parking demo |
| MSVC 19.42 x64, Release | 77 | Same suite, native Windows paths |
| MSVC x64 with reference import libraries, Release and Debug | 80 each | Adds SDK conversion, session lifecycle and synthetic closed-loop driving |

The offline suite consists of 41 scenario groups, 19 other core tests and 17 legacy checks. Three legacy tests need Python. Disabling `ADAS_BUILD_LEGACY` removes all 17. CTest includes intentional CLI rejection checks. A missing runtime is checked separately.

On Windows, MSYS2 UCRT64 may report `Illegal byte sequence` when the assembler opens an intermediate file in a non-ASCII temporary directory. CMake may also report an unknown compiler. Keep `TEMP` and `TMP` on an ASCII-only path for that shell and configure a fresh build tree, or use the options below from the first configure step. The source path can still contain Chinese characters. The `-pipe` option passes assembly through a pipe. Static linking avoids dependencies on GNU runtime DLLs at launch. Run with the matching g++ on PATH.

```sh
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON -DCMAKE_CXX_FLAGS=-pipe -DCMAKE_EXE_LINKER_FLAGS=-static
cmake --build build --parallel 4
ctest --test-dir build --output-on-failure --output-junit results.xml
```

## Measurements

CTest writes the XML file inside the build directory. The [measurement utility](../scripts/measure.py) checks every group and every variant before emitting [the per-case report](offline-results.md). It requires Python 3.9+. The [chart utility](../scripts/plot_trace.py) additionally uses Matplotlib, tested with Python 3.13 and Matplotlib 3.11. Use a fresh PNG and trace path. The first two commands below assume a Visual Studio Release build.

```powershell
.\build\Release\adas_offline.exe --task all --config .\config\default.conf --trace .\build\trace.csv
.\build\Release\scenarios.exe 24 1 .\build\cut-in.csv
python scripts/measure.py build/results.xml build/measurements.md
python scripts/plot_trace.py build/trace.csv build/overview.png
```

The demo CSV includes four separate clocks. It has 475 lane-keeping, 180 emergency braking, 720 cruise and 1,223 parking samples with the default configuration. The lane trace records `lateral_m` before each control action, including the initial 0.10 m offset. Its RMS value is 0.010646 m. The launch summary measures road displacement after the plant advances. It reports an RMSE of 0.009606 m and a peak of 0.086697 m. In the braking demo, `min_sep_m` includes the adjacent car (1.80 m). The nearest approach to the stopped vehicle ahead is 3.90 m. The [41-group matrix](scenario-matrix.md) covers a different set of trials.

For detailed diagnosis, filter CTest by `scenario_24` for cut-in behavior, `boundary_regression` for the historical edge cases, `pid_sweep` for the 108-run grid or `-L legacy` for replay. Road variants 0 and 1 use 50 ms and 80 ms steps. Parking groups 07 and 08 each contain four trials. To inspect each of the 42 additional parallel parking runs, use
`ctest --test-dir build -C Release -R "^parking_clearance$" -V`. The extra sweep varies the bay length from 5.8 to 6.8 m, mirrors the approach and uses 20, 50 and 80 ms time steps. In the 6.3 and 6.4 m bays it also checks a centre offset below 0.24 m and a minimum clearance above 0.19 m. For tighter bays, check all four corners against the bay and inspect `bay_center_error_m` separately from `final_error_m` at the exit.

In scenario 39, early deceleration reduces peak discrete longitudinal jerk from 160 to 64 m/s³ at a 50 ms time step. The maximum across the 78 primary road trials is 122.5 m/s³, in cases 21 and 40. The driver can still request immediate full braking. See the [additional experiments](validation.md) for the larger peaks under short sampling intervals. These values are finite differences in the model. Motor, tire and occupant dynamics are outside the experiment.

The legacy model's uncalibrated negative example is reported [separately](baseline.md).

## Parking replay

After creating `build/trace.csv` with the default configuration, install Pillow 10.1+ in a separate Python environment. Run `python scripts/parking_gif.py build/trace.csv build/parking.gif`. The output path must be unused. The renderer samples the 20 Hz log every tenth row plus the final sample. It draws a 4.5 m by 1.8 m vehicle, including 0.9 m behind the rear axle, using the pose and gear fields. It uses the bay dimensions and occupied neighbors from [the default parking fixture](../apps/offline.cpp). The inset plots the signed speed over the entire maneuver. Other vehicle geometries need corresponding changes to the renderer.

## Failure cases

Run `ctest --test-dir build -R hazard_regression --output-on-failure`. A crossing vehicle may enter and leave the collision corridor between successive forecasts. The driver also projects lateral occupancy at estimated front-to-rear contact and checks closing speed and direction. Lateral departure and distant approaches provide negative controls. Invalid map or observation frames clear the short-term lane estimate. The [parking search](parking.md) brakes on infeasibility and latches failure after the configured observation window.

## Integration boundary

The [optional SDK build](simone.md) compiles against actual declarations and links a platform adapter. Its three extra tests use synthetic input, including an in-process service implementation. They exercise data layout, state changes, command encoding, cleanup and the frame loop without connecting to a simulator. A successful link cannot establish sensor coverage, steering calibration, timing or a competition score. The [SDK preflight](../src/simone_main.cpp) refuses to connect when matching runtime libraries are absent.
