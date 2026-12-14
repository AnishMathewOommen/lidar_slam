#!/usr/bin/env bash
# Builds the browser demo's WebAssembly module: RKO-LIO odometry (Thirdparty/rko_lio core and
# driver), web/slam_web.cpp and the Velodyne packet decoder (web/velodyne_web.cpp with
# lidarslam_core's vendored velodyne_pointcloud), single-threaded, with web/tbb_shim standing in
# for oneTBB.
#
#   web/build_wasm.sh --include-dir DIR --out-dir DIR [--target web|node] [--threads]
#
# DIR (--include-dir) holds the header-only dependencies: Eigen/, sophus/, tsl/ (robin-map)
# and nlohmann/. --target web (default) writes slam_web.js + slam_web.wasm for the page;
# --target node writes a single slam_web_node.js for web/replay_node.js.
#
# --threads builds the multi-threaded variant (slam_web_mt.js + .wasm + .worker.js, or
# slam_web_mt_node.js): Emscripten pthreads, with web/tbb_shim's loops and deterministic
# reductions on web/threads/web_parallel.h. Its poses and maps are bit for bit the serial build's.
# The page uses it when it is cross-origin isolated.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
INCLUDE_DIR=""
OUT_DIR=""
TARGET="web"
THREADS=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --include-dir) INCLUDE_DIR="$(cd "$2" && pwd)"; shift 2 ;;
    --out-dir) OUT_DIR="$2"; shift 2 ;;
    --target) TARGET="$2"; shift 2 ;;
    --threads) THREADS=1; shift ;;
    -h|--help) sed -n '2,15p' "$0"; exit 0 ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
  esac
done
[[ -n "${INCLUDE_DIR}" && -n "${OUT_DIR}" ]] || { echo "need --include-dir and --out-dir" >&2; exit 2; }
command -v em++ >/dev/null || { echo "em++ (Emscripten) not found" >&2; exit 2; }
mkdir -p "${OUT_DIR}"

RKO="${REPO_ROOT}/Thirdparty/rko_lio"
# Velodyne packets: lidarslam_core's vendored velodyne_pointcloud decoder (web/velodyne_web.cpp).
VELODYNE="${REPO_ROOT}/lidarslam_core/third_party/velodyne_pointcloud"
SOURCES=(
  "${RKO}/rko_lio/core/lio.cpp"
  "${RKO}/rko_lio/core/bump_image_map.cpp"
  "${RKO}/rko_lio/core/direct_visual_odometry.cpp"
  "${RKO}/rko_lio/core/photometric_features.cpp"
  "${RKO}/rko_lio/core/photometric_image.cpp"
  "${RKO}/rko_lio/core/voxel_hash_map.cpp"
  "${RKO}/rko_lio/core/voxel_down_sample.cpp"
  "${RKO}/rko_lio/core/process_timestamps.cpp"
  "${RKO}/rko_lio/core/preprocess_scan.cpp"
  "${RKO}/rko_lio/core/point_to_plane_diagnostics.cpp"
  "${RKO}/rko_lio/driver/driver_config.cpp"
  "${RKO}/rko_lio/driver/offline_driver.cpp"
  "${RKO}/rko_lio/driver/point_cloud.cpp"
  "${REPO_ROOT}/web/slam_web.cpp"
  "${VELODYNE}/src/rawdata.cpp"
  "${VELODYNE}/src/calibration.cpp"
  "${REPO_ROOT}/web/velodyne_web.cpp"
)
# -fexceptions: Emscripten drops C++ exceptions by default; the page needs slam_create and
# slam_add_cloud to report a bad parameter or cloud instead of aborting.
CXXFLAGS=(-std=c++20 -O3 -msimd128 -msse -fexceptions -DNDEBUG -DSOPHUS_USE_BASIC_LOGGING -DSLAM_WEB_NO_MAIN
          -I"${REPO_ROOT}/web/tbb_shim" -I"${RKO}" -I"${VELODYNE}/include" -I"${INCLUDE_DIR}")
EXPORTS="['_slam_create','_slam_add_imu','_slam_add_scan','_slam_add_cloud','_slam_output_count','_slam_output_pose',\
'_slam_output_point_count','_slam_output_points','_slam_clear_outputs','_slam_output_diagnostics',\
'_slam_warning_count','_slam_warning_time','_slam_warning_text','_slam_clear_warnings','_velodyne_create',\
'_velodyne_decode','_velodyne_cloud','_velodyne_fields_json','_malloc','_free']"
LDFLAGS=(-O3 -msimd128 -fexceptions -s ALLOW_MEMORY_GROWTH=1 -s MODULARIZE=1 -s EXPORT_NAME=createSlamModule
         -s "EXPORTED_FUNCTIONS=${EXPORTS}"
         -s "EXPORTED_RUNTIME_METHODS=['ccall','UTF8ToString','stringToUTF8','lengthBytesUTF8','HEAPU8','HEAPF64','HEAPF32']")
SUFFIX=""
if [[ "${THREADS}" == 1 ]]; then
  CXXFLAGS+=(-pthread -I"${REPO_ROOT}/web/threads")
  # As in web/build_wasm_backend.sh: shared memory stops at MAXIMUM_MEMORY (iOS Safari allows at
  # most 1 GiB), and the pool's workers are spawned up front.
  LDFLAGS+=(-pthread -s MAXIMUM_MEMORY=1GB -s PTHREAD_POOL_SIZE=7)
  SUFFIX="_mt"
fi

OBJ_DIR="$(mktemp -d)"
trap 'rm -rf "${OBJ_DIR}"' EXIT
pids=()
for src in "${SOURCES[@]}"; do
  em++ "${CXXFLAGS[@]}" -c "${src}" -o "${OBJ_DIR}/$(basename "${src%.cpp}").o" &
  pids+=($!)
done
for pid in "${pids[@]}"; do wait "${pid}"; done

case "${TARGET}" in
  web) em++ "${OBJ_DIR}"/*.o "${LDFLAGS[@]}" -s ENVIRONMENT=web,worker -o "${OUT_DIR}/slam_web${SUFFIX}.js" ;;
  node) em++ "${OBJ_DIR}"/*.o "${LDFLAGS[@]}" -s ENVIRONMENT=node -s SINGLE_FILE=1 \
          -o "${OUT_DIR}/slam_web${SUFFIX}_node.js" ;;
  *) echo "unknown --target ${TARGET}" >&2; exit 2 ;;
esac
ls -l "${OUT_DIR}"/slam_web*
