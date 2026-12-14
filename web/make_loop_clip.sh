#!/usr/bin/env bash
# Writes the browser demo's loop clip, docs/demo/clip_mid360_loop.lswc2.gz (about 20 MB, not
# committed): the whole public Livox MID-360 recording (277 s, 1.1 km, back to its start), every
# 8th point. The docs site build runs it; the page offers the clip when it is there.
#
#   web/make_loop_clip.sh CACHE_DIR [OUT]
#
# CACHE_DIR keeps the downloaded bag (517 MB zip, Zenodo 14841855, CC BY 4.0) between runs.
# Needs python3 with numpy and rosbags (pip install numpy rosbags).
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CACHE_DIR="${1:?usage: make_loop_clip.sh CACHE_DIR [OUT]}"
OUT="${2:-${REPO_ROOT}/docs/demo/clip_mid360_loop.lswc2.gz}"
BAG=rosbag2_2024_04_16-14_17_01
URL="https://zenodo.org/records/14841855/files/${BAG}.zip?download=1"
MD5=0836c50859bb1af591966b69da166186  # Zenodo's checksum of the zip
mkdir -p "${CACHE_DIR}"
ZIP="${CACHE_DIR}/${BAG}.zip"
if [[ ! -s "${ZIP}" ]]; then
  curl -fL --retry 4 --retry-delay 10 -o "${ZIP}.part" "${URL}"
  mv "${ZIP}.part" "${ZIP}"
fi
echo "${MD5}  ${ZIP}" | md5sum -c -
WORK="$(mktemp -d)"
trap 'rm -rf "${WORK}"' EXIT
python3 -c "import sys, zipfile; zipfile.ZipFile(sys.argv[1]).extractall(sys.argv[2])" "${ZIP}" "${WORK}"
python3 "${REPO_ROOT}/web/make_clip.py" "${WORK}/${BAG}" "${OUT}" --duration 300 --keep-every 8 \
  --meta '{"dataset": "Livox MID-360 public driving SLAM recording rosbag2_2024_04_16-14_17_01", "source": "https://zenodo.org/records/14841855", "license": "CC BY 4.0"}'
ls -l "${OUT}"
