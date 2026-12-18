# Core-first layout (2026-12)

Goal: the ROS-free core is the product, in the repository's layout as it already is in its
install (`pip install lidarslam`, no ROS 2 needed). ROS 2 stays as a thin integration layer for
live robots and Autoware users; it is no longer the centre of the repository.

Decisions (maintainer):

- **Option A**, not a full removal (2026-12-07): the ROS-free core (`lidarslam_core/`, `pip
  install lidarslam`) becomes the primary product, and the ROS 2 packages stay as an adapter.
  Removing them (live input straight from sensor SDKs, dropping the Humble/Jazzy matrix) is out
  of scope.
- **The name stays lidar_slam** (2026-12-16). Robot developers want both a map and localization
  in it, and SLAM, simultaneous localization and mapping, is the word they use for both. Renames
  were considered and dropped: "LiDAR Mapping" (reads as only half of what robot developers
  need) and a later "Studio" name (LiDAR SLAM Studio, Mapping Studio). Mapping uses beyond robots
  (surveying, construction, digital twins, 3DGS scenes, Autoware maps) are described in the
  README, not in the name. No rename is planned.

What does not change: the repository name, `pip install lidarslam`, `import lidarslam`,
`lidarslam-map`, the ROS 2 package names (`lidarslam`, `lidarslam_msgs`, `scanmatcher`,
`graph_based_slam`, `lidarslam_*`; a published interface, and the bloom/rosdistro release in
`docs/rosdistro-release.md` is under review with them), C++ namespaces, CMake options,
`LIDARSLAM_*` variables, and the map outputs.

If a rename is ever revisited, do it once and rename the repository, the PyPI distribution, the
import and the command together: a repository rename breaks what GitHub does not redirect (the
GitHub Pages URL, linked from 222 files; the `lidarslam` PyPI Trusted Publisher, which names the
repository; the `ghcr.io` image path, which follows `github.repository`), and this repository has
been renamed once already (`lidar_slam_ros2` → `lidar_slam`, v0.13.0).

## Milestones

### M1, the core at the top, ROS 2 under `ros/`

Target tree:

```
core/            # was lidarslam_core/: C++ core, Python package, wheel build
ros/             # the colcon workspace content
  lidarslam/  lidarslam_msgs/  scanmatcher/  graph_based_slam/
  lidarslam_active/  lidarslam_registration_loader/
  lidarslam_plugin_interfaces/  lidarslam_default_plugins/  lidarslam_fake_registration_plugins/
lidarslam_benchmark_tools/   # stays at the root: a Python package over scripts/, not a ROS package
web/  scripts/  tools/  configs/  docs/  Thirdparty/
```

- **M1a, move the ROS 2 packages into `ros/` and `lidarslam_core/` to `core/`**, in one PR so
  paths change once. colcon discovers packages recursively, so `colcon build` from the root
  still works; what changes is every path that names a package directory:
  `lidarslam_core/CMakeLists.txt` (`GBS_ROOT`), `pyproject.toml`, CI workflows, `scripts/`,
  `run_default_ci_checks.sh`, Dockerfiles, `docs/repository-layout.md`, AGENTS.md. `git mv`
  only, plus path edits.
  *Status (2026-12-16):* done on `claude/busy-cerf-43ooy5`. Root-relative paths in code, CI,
  scripts, tests and current docs point at `ros/` and `core/`; files under `ros/` that find the
  repository root by depth (`Path(__file__).parents[N]`, `${CMAKE_CURRENT_SOURCE_DIR}/..`) look
  one level higher. Historical records keep the paths they were written with (`docs/evidence/`
  except the machine-checked open-issue triage proposal, `docs/research/`, `docs/roadmap/`,
  `docs/releases/`, `bench_report/`, CHANGELOGs). The canonical NDT transition patch names the
  new paths and its SHA-256 changed with it. `scripts/check_install_upgrade.py` builds a baseline
  release from either layout. Checks: the ROS-free Python tests of `ros/graph_based_slam`,
  `ros/lidarslam` and `core` give the same result per test before and after the move (no test
  that passed fails; the remaining failures need ROS 2 or network access in both), `mkdocs build
  --strict` passes, and the ROS-free backend core builds from `core/` and passes its unit tests.
  The colcon build and the ROS 2 tests run in CI.
- **M1b, the shared C++ sources belong to the core.** Today `lidarslam_core/CMakeLists.txt`
  names `graph_based_slam/` sources and include directories 22 times (the ROS-free backend).
  Move those into `core/` and let `graph_based_slam` build against them, so the ROS package is
  the adapter and the core no longer reaches into it. `test_lidarslam_core_build.py`, which
  keeps the two builds in step, changes direction accordingly.
  *Status (2026-12-17):* done on `claude/busy-cerf-43ooy5`. The 82 ROS-free headers moved to
  `core/include/graph_based_slam/`, the 11 library sources both builds compile to
  `core/src/graph_based_slam/`, small_gicp to `core/third_party/small_gicp`, and the 55 unit
  tests both builds run to `core/test/gtest/`. `ros/graph_based_slam` keeps the three headers
  that use ROS messages (`cloud_compression.hpp`, `graph_based_slam_component.h`,
  `graph_state_store.hpp`), the ROS adapters, the CLI mains and the ROS-only tests; its
  CMakeLists names the core through `../../core` with the same variables as `core/CMakeLists.txt`
  (`GBS_CORE_SRC`, `GBS_CORE_INCLUDE`, `GBS_CORE_TEST`) and installs the core headers into the
  same `include/graph_based_slam` tree as before. `core/CMakeLists.txt` no longer names
  `ros/graph_based_slam`; it still reads the plugin interface, registration loader and default
  plugin headers from `ros/lidarslam_*`, which a later step can move the same way. The sync test
  now checks that the core gtests live in `core/` and that both builds run them, that no core
  file includes a ROS header, and that only the ROS headers stay in the package. Open for the
  binary release: bloom releases a package from its own directory, so `graph_based_slam` needs
  the core as a package of its own (or a copy) first (`docs/rosdistro-release.md`).
- **M1c, the product files belong to the Python package.** The wheel installs the product
  scripts and schemas from the ROS package `lidarslam/` (`product-runtime-files.txt`,
  `product-schema-files.txt`) and `scripts/`. Make the Python package the owner of that list,
  and the ROS package install from it.

### M2, README: the core first

The README leads with the ROS-free install (`pip install lidarslam`, `lidarslam-map start`) and
what it is for: a map and localization in it for robots, and maps for surveying, construction,
3DGS scenes and Autoware. The ROS 2 packages follow as the integration for live robots.
`docs/repository-layout.md` and AGENTS.md describe the new tree.

### M3, release

One minor release (v0.14.0) carries M1-M2. Release notes say what moved (`core/`, `ros/`) and what
did not change (the list above).

## Checks per milestone

Every PR of this plan must leave the outputs byte-identical. The references are the runs
recorded in `docs/roadmap/ros-free-core-2026-11.md`:

| Check | Command | Expected |
| --- | --- | --- |
| ROS 2 build and tests | `bash scripts/run_default_ci_checks.sh` (Humble and Jazzy in CI) | pass |
| ROS-free build | `.github/workflows/ros-free-core.yml` | pass, 49 backend unit tests |
| Wheels | `.github/workflows/wheels.yml` (cp310-cp313, x86_64/aarch64/macOS arm64) | build, install on clean runners, package tests pass |
| Core map bytes | `lidarslam-map run --engine core` on HILTI exp14 | the same 24 data files as M6 step 3 |
| ROS 2 runner bytes | `graph_slam_offline_runner` on MapsHD calibration-room 2 | the same 7 files |
| Determinism gates | `run_offline_determinism_check.sh`, `run_frontend_determinism_check.sh` | byte-identical N runs |
| Release gate | `run_release_readiness_checks.sh` | APE RMSE <= 0.10 m, Autoware map check |

## Open questions

- `core/` and `ros/` as directory names, or `src/` / `ros2/`?
