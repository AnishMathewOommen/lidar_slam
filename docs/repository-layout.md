# Repository layout

The repository root is reserved for project metadata and primary entry-point
documents. Runtime code, generated evidence, and one-off recovery utilities do
not belong at the root.

| Path | Contents |
| --- | --- |
| `core/` | ROS-free core: the backend's sources, headers and unit tests (`src/graph_based_slam`, `include/graph_based_slam`, `test/gtest`, vendored small_gicp), their plain-CMake build with the RKO-LIO frontend, and the `lidarslam` Python package (`pip install ./core`) |
| `ros/` | ROS 2 packages (colcon discovers them from the repository root) |
| `ros/lidarslam/` | Integrated ROS 2 launch package |
| `ros/scanmatcher/` | LiDAR odometry frontend |
| `ros/graph_based_slam/` | ROS 2 adapter of the backend in `core/` (component, node, offline runner, CLI tools); builds the core sources from `core/` |
| `ros/lidarslam_msgs/` | ROS 2 interfaces |
| `ros/lidarslam_*/` | Registration plugin interfaces and implementations, active SLAM |
| `lidarslam_benchmark_tools/` | Python package that exposes `scripts/` benchmark and report tools (installed by the ROS 2 packages) |
| `Thirdparty/` | Submodules and vendored third-party packages (rko_lio, ndt_omp_ros2, 3d_bbs) |
| `web/` | WebAssembly build of the odometry for the browser demo (`docs/demo/`) |
| `scripts/` | Maintained command-line workflows and automation |
| `tools/` | Offline processing libraries and specialized tooling |
| `configs/` | Versioned runtime and benchmark configurations |
| `docs/research/` | Research records and historical plans |
| `docs/research/artifacts/` | Small, reviewable research-result artifacts |
| `tests/` | Repository-level research-contract tests |

Build products such as `build/`, `install/`, `log/`,
`symlink_install_manifest.txt`, generated maps, and benchmark run directories
must remain untracked. New Python programs belong under `scripts/`, `tools/`,
or a Python package; JSON evidence belongs beside its owning contract or under
`docs/research/artifacts/`.
