# LiDAR Mapping, then a Studio: the ROS-free core becomes the product (2026-12)

Goal: the project is presented and laid out as a LiDAR mapping application that turns a sensor
log into an Autoware map without a ROS 2 install. ROS 2 stays as a thin integration layer for
live robots and Autoware users; it is no longer the centre of the repository. The rename happens
in two stages: **LiDAR Mapping** now, and a *Studio* name once there is a studio to show.

Decisions (maintainer):

- **Option A**, not a full removal (2026-12-07): the ROS-free core (`lidarslam_core/`, `pip
  install lidarslam`) becomes the primary product, and the ROS 2 packages stay as an adapter.
  Removing them (live input straight from sensor SDKs, dropping the Humble/Jazzy matrix) is out
  of scope.
- **Two-stage name** (2026-12-16): stage 1 is **LiDAR Mapping**, a descriptive name: the project
  does more than SLAM (Autoware map bundles, multi-session joins, 3DGS scenes), and it is found
  through its maintainer and its repository, so the name only has to say what it does. Stage 2
  adds *Studio* (**LiDAR Mapping Studio** or **Mapping Studio**, decided when stage 2 starts)
  once the product has one visual front door.
- **Package names change once.** A repository rename breaks what GitHub does not redirect (see
  M0), and this repository has been renamed before (`lidar_slam_ros2` → `lidar_slam`, v0.13.0).
  So stage 1 renames only the display name and the repository; the PyPI distribution, the Python
  import and the product command keep their `lidarslam` names until stage 2 renames them, once,
  to the final name. Users migrate their installs and scripts at most once.
- **Repository names use underscores** (2026-12-16): `lidar_mapping`, as `lidar_slam` and the
  ROS 2 package names do. The PyPI distribution names stay hyphenated, as PyPI normalizes them.

## Names

| Surface | Today | Stage 1: LiDAR Mapping | Stage 2: Studio |
| --- | --- | --- | --- |
| Display name (README, docs, CITATION) | lidar_slam | **LiDAR Mapping** | **LiDAR Mapping Studio** or **Mapping Studio** |
| GitHub repository | `rsasaki0109/lidar_slam` | `rsasaki0109/lidar_mapping` | `lidar_mapping_studio` or `mapping_studio` |
| Docs site | `rsasaki0109.github.io/lidar_slam/` | `rsasaki0109.github.io/lidar_mapping/` | follows the repository |
| Release images | `ghcr.io/rsasaki0109/lidar_slam` | `ghcr.io/rsasaki0109/lidar_mapping` (follows `github.repository`) | follows the repository |
| PyPI distribution | `lidarslam` | unchanged | `lidar-mapping-studio` or `mapping-studio` |
| Python import | `lidarslam` (`python -m lidarslam`) | unchanged | `lidar_mapping_studio` or `mapping_studio` |
| Product command | `lidarslam-map` | unchanged | the distribution name |
| ROS 2 packages | `lidarslam`, `lidarslam_msgs`, `scanmatcher`, `graph_based_slam`, `lidarslam_*` | unchanged | unchanged |
| C++ namespaces, CMake options, `LIDARSLAM_*` variables | as today | unchanged (internal) | unchanged (internal) |

All candidate PyPI names (`lidar-mapping-studio`, `mapping-studio`, and `lidar-mapping`) were
free on 2026-12-16.

The ROS 2 package names stay because they are a published interface: `lidarslam_msgs`
(`MapArray`, `SubMap`) is used by downstream code, launch files are named in user scripts, and
the bloom/rosdistro release (`docs/rosdistro-release.md`) is under review with these names.
Renaming them is a separate decision for after v1.

## Stage 1: LiDAR Mapping

### M0, pre-checks (no code)

1. List what a repository rename does not redirect, and plan for each:
   - the GitHub Pages URL: 222 files link `rsasaki0109.github.io/lidar_slam`;
   - the Trusted Publisher of the `lidarslam` PyPI project, which names the repository;
   - the `ghcr.io` image path, which follows `github.repository`.
2. Search GitHub for an active `lidar_mapping` repository or product called "LiDAR Mapping"
   that users could confuse with this one. Record the result here. (A descriptive name is not
   expected to be a trademark; stage 2 does the trademark search for the Studio name.)

### M1, layout: the core at the top, ROS 2 under `ros/`

Target tree:

```
core/            # was lidarslam_core/: C++ core, Python package, wheel build
ros/             # the colcon workspace content
  lidarslam/  lidarslam_msgs/  scanmatcher/  graph_based_slam/
  lidarslam_active/  lidarslam_benchmark_tools/  lidarslam_registration_loader/
  lidarslam_plugin_interfaces/  lidarslam_default_plugins/  lidarslam_fake_registration_plugins/
web/  scripts/  tools/  configs/  docs/  Thirdparty/
```

- **M1a, move the ROS 2 packages into `ros/` and `lidarslam_core/` to `core/`**, in one PR so
  paths change once. colcon discovers packages recursively, so `colcon build` from the root
  still works; what changes is every path that names a package directory:
  `lidarslam_core/CMakeLists.txt` (`GBS_ROOT`), `pyproject.toml`, CI workflows, `scripts/`,
  `run_default_ci_checks.sh`, Dockerfiles, `docs/repository-layout.md`, AGENTS.md. `git mv`
  only, plus path edits.
- **M1b, the shared C++ sources belong to the core.** Today `lidarslam_core/CMakeLists.txt`
  names `graph_based_slam/` sources and include directories 22 times (the ROS-free backend).
  Move those into `core/` and let `graph_based_slam` build against them, so the ROS package is
  the adapter and the core no longer reaches into it. `test_lidarslam_core_build.py`, which
  keeps the two builds in step, changes direction accordingly.
- **M1c, the product files belong to the Python package.** The wheel installs the product
  scripts and schemas from the ROS package `lidarslam/` (`product-runtime-files.txt`,
  `product-schema-files.txt`) and `scripts/`. Make the Python package the owner of that list,
  and the ROS package install from it.

### M2, display name and repository rename

1. README, docs, `mkdocs.yml` (`site_name`, `site_url`, `repo_url`), `CITATION.cff`, the
   browser app's title, social images: "LiDAR Mapping". The first README line says what it is
   ("LiDAR mapping to Autoware maps, without ROS 2") and that ROS 2 packages are included.
   `pip install lidarslam` and `lidarslam-map` stay the documented install and command.
2. Rename the repository on GitHub to `lidar_mapping`. GitHub redirects git and web URLs;
   Pages does not, so the same PR updates every `github.io/lidar_slam` link, and the release
   notes give the new site.
3. Update the `lidarslam` project's Trusted Publisher (PyPI and TestPyPI) to the new repository
   name before the next tag, or its publish job fails.
4. `pyproject.toml` `[project.urls]`, and the product schemas: accept the old and new repository
   and docs URLs; `$id`s do not change (as in the v0.13.0 rename).
5. Release images: from the stage 1 release on, `ghcr.io/rsasaki0109/lidar_mapping`; older
   images keep their names. The release checker and the `lidarslam-map-docker` launcher pick the
   image name from the version, as they already do for `lidar_slam_ros2`.
6. rosdistro: update the source and release repository URLs in the pending entries (the old
   URLs work through the redirect meanwhile).

### M3, release

One minor release (v0.14.0) carries M1-M2. Release notes lead with the new name and the new
docs site, and say what did not change: `pip install lidarslam`, `lidarslam-map`, the ROS 2
packages, the map outputs.

## Stage 2: Studio

Starts when the product has one visual front door, so the name describes something users can
open. `lidarslam-map` with no command already opens an interactive home
(`docs/cli-compatibility.md`); the browser app, the map editor and the map review are the
visual side. A separate plan decides whether they become one local app (`<command> ui`); this
plan only covers the rename.

### S0, choose and reserve the name

1. Choose **LiDAR Mapping Studio** or **Mapping Studio**. The first continues stage 1; the
   second is shorter and still fits if camera and 3DGS work grows.
2. Search GitHub, PyPI and a trademark database (J-PlatPat, USPTO, EUIPO) for the chosen name in
   mapping or GIS software. Record the result here.
3. Reserve the PyPI name with a *pending* Trusted Publisher on PyPI and TestPyPI (owner
   `rsasaki0109`, the stage 2 repository name, workflow `wheels.yml`, environments `pypi` /
   `testpypi`).

### S1, Python package and command rename

- `core/python/lidarslam/` → `core/python/<import name>/`; the shim `core/python/lidarslam/`
  re-exports it (`sys.modules` aliasing for submodules, so `lidarslam.io.SensorLog` is the same
  object as `<import name>.io.SensorLog`).
- `pyproject.toml`: the new distribution name, scripts `<command>` and `lidarslam-map` (same
  entry point), URLs to the new repository.
- A second, pure-Python `pyproject` for the `lidarslam` compatibility distribution, built and
  published by `wheels.yml` with the same version.
- `contracts/cli-v1.json` and `docs/cli-compatibility.md`: `<command>` is the product command;
  `lidarslam-map` is a documented alias.
- The ROS 2 `lidarslam` package keeps installing `lidarslam-map` (the Docker images and the ROS
  path call it), and also installs `<command>`.

### S2, display name and repository rename

As stage 1's M2, with the Studio name and the stage 2 repository name.

### S3, release

One minor release carries S1-S2. Release notes lead with the new name, the install line
`pip install <distribution>`, and the compatibility list below. Then: `pip install lidarslam`
installs the new distribution; `lidarslam-map --version` and `<command> --version` print the
same version.

### Compatibility promises (stage 2)

Everything a user types or imports keeps working through v1, as `docs/cli-compatibility.md`
requires for `lidarslam-map`:

- `lidarslam-map` stays an installed command, the same entry point as `<command>`, and is
  listed in `contracts/cli-v1.json` as a deprecated alias (no warning until v1, then a one-line
  notice on stderr).
- `import lidarslam` and `python -m lidarslam` keep working through the shim (same objects, not
  copies).
- The PyPI project `lidarslam` keeps receiving releases: an empty distribution that depends on
  `<distribution>==<same version>`, so `pip install -U lidarslam` lands on the new package.
- `LIDARSLAM_*` environment variables are read as they are today; new spellings are added only
  for a variable that is user-facing and documented.

## Checks per milestone

Every layout and rename PR, in both stages, must leave the outputs byte-identical. The
references are the runs recorded in `docs/roadmap/ros-free-core-2026-11.md`:

| Check | Command | Expected |
| --- | --- | --- |
| ROS 2 build and tests | `bash scripts/run_default_ci_checks.sh` (Humble and Jazzy in CI) | pass |
| ROS-free build | `.github/workflows/ros-free-core.yml` | pass, 49 backend unit tests |
| Wheels | `.github/workflows/wheels.yml` (cp310-cp313, x86_64/aarch64/macOS arm64) | build, install on clean runners, package tests pass |
| Core map bytes | `lidarslam-map run --engine core` on HILTI exp14 | the same 24 data files as M6 step 3 |
| ROS 2 runner bytes | `graph_slam_offline_runner` on MapsHD calibration-room 2 | the same 7 files |
| Determinism gates | `run_offline_determinism_check.sh`, `run_frontend_determinism_check.sh` | byte-identical N runs |
| Release gate | `run_release_readiness_checks.sh` | APE RMSE <= 0.10 m, Autoware map check |
| Links (M2, S2) | a link check over README and `docs/` | no `github.io/<old name>` link left |
| Compatibility (S1 on) | `lidarslam-map --version`, `python -m lidarslam inspect <log>`, `import lidarslam` in the package tests | same output as the new command and import |

## Open questions

- Stage 2 name: LiDAR Mapping Studio or Mapping Studio (decided at S0).
- Shim lifetime: drop `import lidarslam`, `lidarslam-map` and the `lidarslam` PyPI shim at v1,
  or keep them through v1.x?
- `core/` and `ros/` as directory names, or `src/` / `ros2/`?
