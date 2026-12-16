#!/bin/bash
# Build a simulated-variant archive (scripts/sim_variants/README.md).
#
#   make_variants.sh SPLAT.ply GROUND.grd POSES_LIDAR.tum SOURCE_BAG OUT_DIR [D ...]
#
# Needs RobotNativeEngine example 165 (RNE_165) and visloc-rs gsplat_render_server (RENDER_SERVER) built, and a
# Vulkan device (lavapipe works: VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/lvp_icd.json). For each sideways offset D
# (metres, + = left; default 0 1 -1): OUT_DIR/truth_dD.tum (exact truth), OUT_DIR/bag_dD (rosbag2: simulated scans
# + the source bag's IMU) and OUT_DIR/dD.npz.xz (the bag packed by compact_variant.py, azimuth stride 2).
set -euo pipefail
ply=$1; grd=$2; poses=$3; src=$4; out=$5; shift 5
offsets=("$@"); [ ${#offsets[@]} -eq 0 ] && offsets=(0 1 -1)
here=$(cd "$(dirname "$0")" && pwd)
: "${RNE_165:?set RNE_165 to RobotNativeEngine target/release/examples/165_kitti_splat_lidar}"
: "${RENDER_SERVER:?set RENDER_SERVER to visloc-rs target/release/examples/gsplat_render_server}"
mkdir -p "$out"
for d in "${offsets[@]}"; do
  tag="d$( [[ $d == -* ]] && echo "$d" || echo "+$d" )"; [ "$d" = 0 ] && tag=d0
  python3 "$here/shift_poses.py" "$poses" "$out/truth_$tag.tum" "$d"
  "$RNE_165" --render-server "$RENDER_SERVER" --ply "$ply" --poses "$out/truth_$tag.tum" --out "$out/sim_$tag" \
    --ground "$grd" --planar-depth --ground-snap 0.5 > "$out/sim_$tag.log"
  rm -rf "$out/bag_$tag"
  python3 "$here/variant_bag.py" "$src" "$out/sim_$tag" "$out/bag_$tag"
  rm -rf "$out/sim_$tag"
  python3 "$here/compact_variant.py" pack "$out/bag_$tag" "$out/$tag.npz.xz" --stride 2
done
