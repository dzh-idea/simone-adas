# Dependencies and attribution

The offline program is built from the C++ sources in this repository and the compiler's standard library. The synthetic scenarios, lane fixtures and the four-panel figure are generated from the local test harness. The historical example uses artificial frames. No competition map, original simulator asset or SDK binary is included.

| Component | Role | Terms and source |
| --- | --- | --- |
| [CMake and CTest](https://cmake.org/licensing/) | Configure, build and test | BSD 3-Clause. Build tools are installed separately. |
| [Ninja](https://github.com/ninja-build/ninja/blob/master/COPYING) | Optional single-configuration build | Apache-2.0. |
| [Python](https://docs.python.org/3/license.html) | Test utilities, launcher and report generation | Python Software Foundation license and component notices. |
| [Matplotlib](https://matplotlib.org/stable/project/license.html) | Optional plot rendering | Matplotlib license. The plotting tool uses the default bundled font. |
| [SimOne](https://simone-docs.51sim.com/en/api/cpp/index.html) | Optional Windows platform adapter | Obtain the SDK, runtime, maps, evaluation tools and access rights from the provider or organizer. Follow their specific agreements. No rights to these materials are conveyed here. |

The [reference interface snapshot](https://github.com/D-Zed-529/simone-autodrive-competition/tree/7ea2611b3d93631da4833a556a0d848017a38175) was used to check C++ declarations and the x64 link interface. A top-level repository license does not establish permission to copy a proprietary distribution. No runtime from that snapshot is loaded. The adapter and synthetic tests are maintained here.

The [technical bibliography](docs/references.md) identifies the examples and algorithms consulted, with their authors or repositories and revisions. Older sample implementations and official problem statements remain external. The [historical replay](legacy/lka/README.md) is a behavioral model. An optional, hash-checked local adapter is available to authorized holders of the team's source. Do not distribute the original or generated excerpts with a build.

The project retains the rights of its respective contributors. This notice grants no project-wide open-source license.

## Optional animation tool

[Pillow](https://github.com/python-pillow/Pillow/blob/main/LICENSE) is an optional, separately installed dependency for rendering the simulation GIF from CSV. It is distributed under the MIT-CMU license. The renderer reads system fonts at runtime. No font files are included.
