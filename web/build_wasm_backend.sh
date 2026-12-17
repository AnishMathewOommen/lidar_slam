#!/usr/bin/env bash
# Builds the browser demo's backend module: graph_based_slam's GraphSlamApplication (loop search,
# NDT/GICP loop registration, g2o pose-graph optimization), web/slam_backend_web.cpp and the map
# quality metrics (web/map_quality_web.cpp),
# single-threaded, with web/omp_shim standing in for OpenMP.
#
#   web/build_wasm_backend.sh --include-dir DIR --out-dir DIR [--target web|node] [--threads]
#
# DIR (--include-dir) is what web/install_wasm_toolchain.sh gathers: Eigen, Boost, FLANN, lz4,
# nlohmann/json and the g2o and PCL sources. PCL is used from its headers alone (PCL_NO_PRECOMPILE,
# web/wasm_config/pcl/pcl_config.h) plus its console printer; g2o's core, stuff, slam3d types and
# Eigen solver are compiled with web/wasm_config/g2o/config.h (no OpenGL, static).
# --target web (default) writes slam_backend.js + slam_backend.wasm for the page; --target node
# writes a single slam_backend_node.js for web/replay_node.js --backend.
#
# --threads builds the multi-threaded variant (slam_backend_mt.js + .wasm + .worker.js, or
# slam_backend_mt_node.js): Emscripten pthreads, and NDT-OMP's per-point loop, the backend's
# hot spot, on web/threads/web_parallel.h instead of OpenMP (web/patches/ndt_omp_threads.patch,
# applied to a copy of the submodule). The page uses it when it is cross-origin isolated.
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

G2O="${INCLUDE_DIR}/.g2o-20230806"
PCL="${INCLUDE_DIR}/.pcl-1.14.0"
LZ4="${INCLUDE_DIR}/.lz4-1.9.4"
CORE="${REPO_ROOT}/core"
NDT="${REPO_ROOT}/Thirdparty/ndt_omp_ros2"
OBJ_DIR="$(mktemp -d)"
trap 'rm -rf "${OBJ_DIR}"' EXIT
THREAD_FLAGS=()
SUFFIX=""
if [[ "${THREADS}" == 1 ]]; then
  mkdir -p "${OBJ_DIR}/ndt"
  cp -r "${NDT}/include" "${NDT}/src" "${OBJ_DIR}/ndt/"
  patch -s -d "${OBJ_DIR}/ndt" -p1 < "${REPO_ROOT}/web/patches/ndt_omp_threads.patch"
  NDT="${OBJ_DIR}/ndt"
  THREAD_FLAGS=(-pthread -I"${REPO_ROOT}/web/threads")
  SUFFIX="_mt"
fi
for dir in "${G2O}" "${PCL}" "${LZ4}"; do
  [[ -d "${dir}" ]] || { echo "${dir} missing: run web/install_wasm_toolchain.sh" >&2; exit 2; }
done

PCL_INCLUDES=()
for module in common filters kdtree search registration features octree sample_consensus; do
  PCL_INCLUDES+=(-I"${PCL}/${module}/include")
done
# web/wasm_config comes first: its g2o/config.h and pcl/pcl_config.h replace the generated ones.
# -fexceptions: Emscripten drops C++ exceptions by default; backend_create/backend_add_frame catch
# them to report an error to the page instead of aborting.
COMMON=(-O3 -fexceptions "${THREAD_FLAGS[@]}" -DNDEBUG -I"${REPO_ROOT}/web/wasm_config" -I"${G2O}" "${PCL_INCLUDES[@]}"
        -I"${INCLUDE_DIR}")
BACKEND_FLAGS=(-std=c++17 "${COMMON[@]}" -include "${REPO_ROOT}/web/omp_shim/omp.h"
               -I"${REPO_ROOT}/web/omp_shim" -DG2O_USE_VENDORED_CERES
               -I"${CORE}/include" -I"${CORE}/third_party/small_gicp/include"
               -I"${REPO_ROOT}/ros/lidarslam_plugin_interfaces/include" -I"${NDT}/include")

BACKEND_SOURCES=(
  "${CORE}/src/graph_based_slam/graph_slam_application.cpp"
  "${CORE}/src/graph_based_slam/three_d_bbs_loop_verifier.cpp"
  "${CORE}/third_party/small_gicp/src/small_gicp/registration/registration.cpp"
  "${NDT}/src/pclomp/ndt_omp.cpp"
  "${NDT}/src/pclomp/gicp_omp.cpp"
  "${NDT}/src/pclomp/voxel_grid_covariance_omp.cpp"
  "${REPO_ROOT}/web/slam_backend_web.cpp"
  "${REPO_ROOT}/web/map_quality_web.cpp"
)
G2O_SOURCES=()
for src in "${G2O}"/g2o/core/*.cpp "${G2O}"/g2o/stuff/*.cpp "${G2O}"/g2o/types/slam3d/*.cpp \
           "${G2O}"/g2o/solvers/eigen/*.cpp; do
  case "$(basename "${src}")" in
    # OpenGL drawing, and a file only #included by dquat2mat.cpp.
    opengl_primitives.cpp|dquat2mat_maxima_generated.cpp) continue ;;
  esac
  G2O_SOURCES+=("${src}")
done

JOBS="$(nproc)"
compile() {  # compile OUT.o COMPILER FLAGS... SOURCE
  local out="$1"; shift
  "$@" -c -o "${out}" &
  while [[ "$(jobs -rp | wc -l)" -ge "${JOBS}" ]]; do wait -n; done
}
for src in "${BACKEND_SOURCES[@]}"; do
  compile "${OBJ_DIR}/backend_$(basename "${src%.cpp}").o" em++ "${BACKEND_FLAGS[@]}" "${src}"
done
for src in "${G2O_SOURCES[@]}"; do
  rel="${src#"${G2O}"/g2o/}"
  compile "${OBJ_DIR}/g2o_${rel//\//_}.o" em++ -std=c++17 "${COMMON[@]}" "${src}"
done
compile "${OBJ_DIR}/pcl_print.o" em++ -std=c++17 "${COMMON[@]}" "${PCL}/common/src/print.cpp"
compile "${OBJ_DIR}/lz4.o" emcc -O3 "${LZ4}/lib/lz4.c"
compile "${OBJ_DIR}/lz4hc.o" emcc -O3 "${LZ4}/lib/lz4hc.c"
while [[ "$(jobs -rp | wc -l)" -gt 0 ]]; do wait -n; done

EXPORTS="['_backend_create','_backend_add_frame','_backend_submap_count',\
'_backend_submap_odometry_pose','_backend_submap_optimized_pose','_backend_correction',\
'_backend_loop_count','_backend_loop_pair','_backend_optimization_count',\
'_backend_loop_fitness','_backend_loop_manual','_backend_loop_source','_backend_loop_correction','_backend_reject_loop','_backend_add_loop',\
'_backend_last_registration',\
'_backend_trajectory_tum','_quality_compute','_quality_report_yaml','_quality_points',\
'_quality_values','_malloc','_free']"
LDFLAGS=(-O3 -fexceptions -s ALLOW_MEMORY_GROWTH=1 -s MAXIMUM_MEMORY=4GB -s MODULARIZE=1
         -s EXPORT_NAME=createBackendModule -s ERROR_ON_UNDEFINED_SYMBOLS=1
         -s "EXPORTED_FUNCTIONS=${EXPORTS}"
         -s "EXPORTED_RUNTIME_METHODS=['ccall','UTF8ToString','HEAPU8','HEAPF64','HEAPF32','HEAP32']")
if [[ "${THREADS}" == 1 ]]; then
  # Shared memory cannot grow past MAXIMUM_MEMORY, and iOS Safari refuses a shared maximum above
  # 1 GiB; the loop clip peaks well under it. The workers are spawned up front: a worker started
  # on demand needs the browser's main thread, which the pool must not wait on.
  LDFLAGS+=(-pthread -s MAXIMUM_MEMORY=1GB -s PTHREAD_POOL_SIZE=7)
fi
case "${TARGET}" in
  web) em++ "${OBJ_DIR}"/*.o "${LDFLAGS[@]}" -s ENVIRONMENT=web,worker \
         -o "${OUT_DIR}/slam_backend${SUFFIX}.js" ;;
  node) em++ "${OBJ_DIR}"/*.o "${LDFLAGS[@]}" -s ENVIRONMENT=node -s SINGLE_FILE=1 \
          -o "${OUT_DIR}/slam_backend${SUFFIX}_node.js" ;;
  *) echo "unknown --target ${TARGET}" >&2; exit 2 ;;
esac
ls -l "${OUT_DIR}"/slam_backend*
