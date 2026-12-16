# Core-first layout, then a Studio (2026-12)

Goal: the ROS-free core is the product, in the repository's layout as it already is in its
install (`pip install lidarslam`, no ROS 2 needed). ROS 2 stays as a thin integration layer for
live robots and Autoware users; it is no longer the centre of the repository. The project keeps
its name, **lidar_slam**, until it has a studio to show; then it is renamed once.

Decisions (maintainer):

- **Option A**, not a full removal (2026-12-07): the ROS-free core (`lidarslam_core/`, `pip
  install lidarslam`) becomes the primary product, and the ROS 2 packages stay as an adapter.
  Removing them (live input straight from sensor SDKs, dropping the Humble/Jazzy matrix) is out
  of scope.
- **Keep the name lidar_slam for now** (2026-12-16). Robot developers want both a map and
  localization in it, and SLAM, simultaneous localization and mapping, is the word they use for
  both. A descriptive rename to "LiDAR Mapping" was considered and dropped: it reads as only half
  of what robot developers need, and a rename has a cost (below) that buys nothing until the
  product changes shape. Mapping uses beyond robots (surveying, construction, digital twins,
  3DGS scenes, Autoware maps) are described in the README, not in the name.
- **Rename once, at the Studio stage.** A repository rename breaks what GitHub does not redirect:
  the GitHub Pages URL (222 files link `rsasaki0109.github.io/lidar_slam`), the Trusted
  Publisher of the `lidarslam` PyPI project (it names the repository) and the `ghcr.io` image
  path (it follows `github.repository`). This repository has been renamed before
  (`lidar_slam_ros2` → `lidar_slam`, v0.13.0). So the next rename happens once, when the product
  has one visual front door, and renames the repository, the PyPI distribution, the Python import
  and the product command together. Users migrate their installs and scripts at most once.
- **Repository names use underscores**, as `lidar_slam` and the ROS 2 package names do; PyPI
  distribution names stay hyphenated, as PyPI normalizes them.

The ROS 2 package names (`lidarslam`, `lidarslam_msgs`, `scanmatcher`, `graph_based_slam`,
`lidarslam_*`) do not change in either stage: they are a published interface. `lidarslam_msgs`
(`MapArray`, `SubMap`) is used by downstream code, launch files are named in user scripts, and the
bloom/rosdistro release (`docs/rosdistro-release.md`) is under review with these names. Renaming
them is a separate decision for after v1. C++ namespaces, CMake options and `LIDARSLAM_*`
variables are internal and stay too.

## Stage 1: core-first layout (no rename)

### M1, the core at the top, ROS 2 under `ros/`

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

### M2, README: the core first

The README leads with the ROS-free install (`pip install lidarslam`, `lidarslam-map start`) and
what it is for: a map and localization in it for robots, and maps for surveying, construction,
3DGS scenes and Autoware. The ROS 2 packages follow as the integration for live robots.
`docs/repository-layout.md` and AGENTS.md describe the new tree.

### M3, release

One minor release (v0.14.0) carries M1-M2. Release notes say what moved (`core/`, `ros/`) and what
did not change: the name, `pip install lidarslam`, `lidarslam-map`, the ROS 2 package names, the
map outputs.

## Stage 2: Studio (the one rename)

Starts when the product has one visual front door, so the name describes something users can
open. `lidarslam-map` with no command already opens an interactive home
(`docs/cli-compatibility.md`); the browser app, the map editor and the map review are the visual
side. Localization in a stored map (today: startup relocalization against a long-term store,
`relocalization.py`, `startup_relocalization.hpp`) is the other half robot developers need. A
separate plan decides whether these become one local app (`<command> ui`); this plan only covers
the rename.

### S0, choose and reserve the name

| Candidate | Repository | PyPI distribution | Import |
| --- | --- | --- | --- |
| **LiDAR SLAM Studio** | `lidar_slam_studio` | `lidar-slam-studio` | `lidar_slam_studio` |
| LiDAR Mapping Studio | `lidar_mapping_studio` | `lidar-mapping-studio` | `lidar_mapping_studio` |
| Mapping Studio | `mapping_studio` | `mapping-studio` | `mapping_studio` |

All three PyPI names were free on 2026-12-16. LiDAR SLAM Studio continues the current name and
says both mapping and localization; the other two put mapping first.

1. Choose the name.
2. Search GitHub, PyPI and a trademark database (J-PlatPat, USPTO, EUIPO) for it in mapping,
   robotics or GIS software. Record the result here.
3. Reserve the PyPI name with a *pending* Trusted Publisher on PyPI and TestPyPI (owner
   `rsasaki0109`, the new repository name, workflow `wheels.yml`, environments `pypi` /
   `testpypi`).

### S1, Python package and command rename

- `core/python/lidarslam/` → `core/python/<import name>/`; the shim `core/python/lidarslam/`
  re-exports it (`sys.modules` aliasing for submodules, so `lidarslam.io.SensorLog` is the same
  object as `<import name>.io.SensorLog`).
- `pyproject.toml`: the new distribution name, scripts `<command>` and `lidarslam-map` (same entry
  point), URLs to the new repository.
- A second, pure-Python `pyproject` for the `lidarslam` compatibility distribution, built and
  published by `wheels.yml` with the same version.
- `contracts/cli-v1.json` and `docs/cli-compatibility.md`: `<command>` is the product command;
  `lidarslam-map` is a documented alias.
- The ROS 2 `lidarslam` package keeps installing `lidarslam-map` (the Docker images and the ROS
  path call it), and also installs `<command>`.

### S2, display name and repository rename

1. README, docs, `mkdocs.yml` (`site_name`, `site_url`, `repo_url`), `CITATION.cff`, the browser
   app's title, social images: the new name.
2. Rename the repository on GitHub. GitHub redirects git and web URLs; Pages does not, so the
   same PR updates every `github.io/lidar_slam` link, and the release notes give the new site.
3. Update the `lidarslam` project's Trusted Publisher (PyPI and TestPyPI) to the new repository
   name before the next tag, or its publish job fails.
4. Product schemas accept the old and new repository and docs URLs; `$id`s do not change (as in
   the v0.13.0 rename).
5. Release images: from this release on, under the new repository name; older images keep
   theirs. The release checker and the `lidarslam-map-docker` launcher pick the image name from
   the version, as they already do for `lidar_slam_ros2`.
6. rosdistro: update the source and release repository URLs (the old URLs work through the
   redirect meanwhile).

### S3, release

One minor release carries S1-S2. Release notes lead with the new name, the install line
`pip install <distribution>`, and the compatibility list below. Then: `pip install lidarslam`
installs the new distribution; `lidarslam-map --version` and `<command> --version` print the same
version.

### Compatibility promises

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
| Links (S2) | a link check over README and `docs/` | no `github.io/<old name>` link left |
| Compatibility (S1 on) | `lidarslam-map --version`, `python -m lidarslam inspect <log>`, `import lidarslam` in the package tests | same output as the new command and import |

## Open questions

- Stage 2 name (decided at S0).
- Shim lifetime: drop `import lidarslam`, `lidarslam-map` and the `lidarslam` PyPI shim at v1,
  or keep them through v1.x?
- `core/` and `ros/` as directory names, or `src/` / `ros2/`?
