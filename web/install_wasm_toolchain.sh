#!/usr/bin/env bash
# Installs Emscripten and gathers the dependencies of web/build_wasm.sh (odometry) and
# web/build_wasm_backend.sh (graph_based_slam backend) into one directory (Ubuntu 24.04, as on
# the GitHub runners):
#   web/install_wasm_toolchain.sh INCLUDE_DIR
#
# Header-only libraries are linked in from Ubuntu packages; Sophus, g2o, lz4 and the PCL modules
# the backend uses are cloned at fixed tags (PCL as a sparse checkout of its headers and the one
# source file the backend needs).
set -euo pipefail
INCLUDE_DIR="${1:?usage: install_wasm_toolchain.sh INCLUDE_DIR}"
SUDO=""
[[ "$(id -u)" -eq 0 ]] || SUDO="sudo"
${SUDO} apt-get update -q
${SUDO} env DEBIAN_FRONTEND=noninteractive apt-get install -y -q --no-install-recommends \
  emscripten libeigen3-dev robin-map-dev nlohmann-json3-dev libboost-dev libflann-dev \
  liblz4-dev git ca-certificates
# Emscripten writes its system-library cache next to the package.
${SUDO} chown -R "$(id -u):$(id -g)" /usr/share/emscripten/cache
mkdir -p "${INCLUDE_DIR}"
INCLUDE_DIR="$(cd "${INCLUDE_DIR}" && pwd)"

clone() {  # clone URL TAG DIR
  [[ -d "$3" ]] || git clone -q --depth 1 -b "$2" "$1" "$3"
}
clone https://github.com/strasdat/Sophus.git 1.22.10 "${INCLUDE_DIR}/.sophus-1.22.10"
# The g2o, PCL and FLANN versions of Ubuntu 24.04 (libg2o-dev, libpcl-dev, libflann-dev).
clone https://github.com/RainerKuemmerle/g2o.git 20230806_git "${INCLUDE_DIR}/.g2o-20230806"
clone https://github.com/lz4/lz4.git v1.9.4 "${INCLUDE_DIR}/.lz4-1.9.4"
PCL_DIR="${INCLUDE_DIR}/.pcl-1.14.0"
if [[ ! -d "${PCL_DIR}" ]]; then
  git clone -q --depth 1 --filter=blob:none --sparse -b pcl-1.14.0 \
    https://github.com/PointCloudLibrary/pcl.git "${PCL_DIR}"
  git -C "${PCL_DIR}" sparse-checkout set --no-cone \
    '/common/include/' '/common/src/print.cpp' '/filters/include/' '/kdtree/include/' \
    '/search/include/' '/registration/include/' '/features/include/' '/octree/include/' \
    '/sample_consensus/include/' '/LICENSE.txt'
fi

ln -sfn /usr/include/eigen3/Eigen "${INCLUDE_DIR}/Eigen"
ln -sfn /usr/include/eigen3/unsupported "${INCLUDE_DIR}/unsupported"
ln -sfn "${INCLUDE_DIR}/.sophus-1.22.10/sophus" "${INCLUDE_DIR}/sophus"
ln -sfn /usr/include/tsl "${INCLUDE_DIR}/tsl"
ln -sfn /usr/include/nlohmann "${INCLUDE_DIR}/nlohmann"
ln -sfn /usr/include/boost "${INCLUDE_DIR}/boost"
ln -sfn /usr/include/flann "${INCLUDE_DIR}/flann"
ln -sfn "${INCLUDE_DIR}/.lz4-1.9.4/lib/lz4.h" "${INCLUDE_DIR}/lz4.h"
ln -sfn "${INCLUDE_DIR}/.lz4-1.9.4/lib/lz4hc.h" "${INCLUDE_DIR}/lz4hc.h"
em++ --version | head -1
