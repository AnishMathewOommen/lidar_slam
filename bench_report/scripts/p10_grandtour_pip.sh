#!/usr/bin/env bash
# One GrandTour mission through the pip package (no ROS): p1_grandtour_run.sh's data steps (Hugging Face zarr groups ->
# MCAP bag with p1_grandtour_to_ros2.py, which writes with rosbags when ROS 2 is absent), then `python -m lidarslam
# odometry` for each configuration in PAIRS, the trajectory moved to the prism frame and scored with p1_grandtour_ate.py.
# usage: p10_grandtour_pip.sh HF_FOLDER SHORT RIG     RIG: hs (Hesai XT-32 + STIM320) | ls (MID-360, range 0.9985 + STIM320)
# Env: PAIRS "NAME:FILE[,FILE...] ..." (files laid over G's rig keys in order), W (work dir), PY, KEEP_BAG=1.
# Appends to $W/grandtour.csv: rig,config,mission,md5,peak_rss_kb,wall_s,<ATE line>
set -uo pipefail
folder=$1; short=$2; rig=$3
R=${R:-/home/user/lidar_slam}; S=$R/bench_report/scripts
PY=${PY:-/tmp/claude-0/-home-user-lidar-slam/4b11ccc8-557f-56c0-a590-ad3546c86573/scratchpad/venv/bin/python}
W=${W:-/home/user/gt_pip}; D=$W/data/$short; mkdir -p "$D/z"
PRISM="0.3088378015503127 -0.038312997211241984 -0.2349441159711169 -0.005724388155828644 -0.0013879431347362404 -0.004742721620119043 0.9999714053840392"
U=https://huggingface.co/datasets/leggedrobotics/grand_tour_dataset/resolve/main/${folder}/data
case $rig in
  hs) LIDAR=hesai_points; LT=/hesai_points; RS=1 ;;
  ls) LIDAR=livox_points; LT=/livox/points; RS=0.9985 ;;
esac
IMU=stim320_imu; IT=/stim320_imu
fetch() {
  local f=$1 k
  [[ -f $D/z/$f/.complete ]] && return 0
  for k in 1 2 3 4 5 6; do
    rm -rf "$D/z.part" "$D/z/$f"; mkdir -p "$D/z.part"
    if curl -sS -L --fail "$U/$f.tar" | tar xf - -C "$D/z.part"; then
      mv "$D/z.part/$f" "$D/z/$f"; rm -rf "$D/z.part"; touch "$D/z/$f/.complete"; return 0
    fi
    echo "download of $f failed (attempt $k)" >&2; sleep $(( k < 5 ? 60 * 2 ** (k - 1) : 900 ))
  done
  return 1
}
BAG=$D/bag_$rig
fetch prism_position || exit 1
if [[ ! -d $BAG ]]; then
  fetch $LIDAR && fetch $IMU || exit 1
  rm -rf "$BAG.part"
  (cd /tmp && "$PY" "$S/p1_grandtour_to_ros2.py" --imu $IMU --lidar $LIDAR --range-scale $RS --consume "$D/z" "$BAG.part") \
    > "$D/convert_$rig.log" 2>&1 || { echo "convert failed $short $rig"; exit 1; }
  mv "$BAG.part" "$BAG"
fi
O=$W/runs/$short/$rig; mkdir -p "$O"
(cd /tmp && "$PY" "$S/p1_grandtour_to_ros2.py" --imu $IMU --lidar $LIDAR --extrinsics "$D/z" $PRISM) > "$O/extrinsics.txt"
for pair in $PAIRS; do
  name=${pair%%:*}; files=${pair#*:}; o=$O/$name
  if [[ ! -s $o/prism.tum ]]; then
    rm -rf "$o"; mkdir -p "$o"
    "$PY" - "$O/extrinsics.txt" "$o/params.yaml" ${files//,/ } <<'PY'
import sys, yaml
ext = {k: v for k, v in (yaml.safe_load(open(sys.argv[1])) or {}).items() if k.startswith('extrinsic_')}
m = {'base_frame': 'base_link', 'odom_frame': 'odom', 'lidar_frame': '', 'imu_frame': '', 'publish_deskewed_scan': False,
     'imu_acceleration_unit': 'auto', **ext}
for p in sys.argv[3:]:
    d = yaml.safe_load(open(p))
    if isinstance(d, dict) and len(d) == 1 and 'ros__parameters' in next(iter(d.values())):
        d = next(iter(d.values()))['ros__parameters']
    m.update(d)
if m.get('keypoint_observability_voxel_multiplier', 0) > 0:
    m['keypoint_observability_log_path'] = 'obslog.txt'
yaml.safe_dump({'/**': {'ros__parameters': m}}, open(sys.argv[2], 'w'), sort_keys=True)
PY
    start=$(date +%s.%N)
    (cd "$o" && /usr/bin/time -v -o time.txt "$PY" -m lidarslam odometry "$BAG" --params params.yaml --out front \
      --lidar-topic $LT --imu-topic $IT > stdout.log 2>&1) || echo "exit $?" >> "$o/stdout.log"
    echo "$(echo "$(date +%s.%N) - $start" | bc)" > "$o/wall.txt"
    "$PY" - "$o/front/odometry_tum.txt" "$O/extrinsics.txt" "$o/prism.tum" <<'PY'
import sys
import numpy as np
import yaml
sys.path.insert(0, '/home/user/lidar_slam/bench_report/scripts')
from p1_grandtour_to_ros2 import R_to_quat, matrix  # noqa: E402
est = np.loadtxt(sys.argv[1], ndmin=2)
q_t = yaml.safe_load(open(sys.argv[2]))['T_imu_prism_quat_xyzw_xyz']
Tip = matrix(q_t[4:], q_t[:4])
with open(sys.argv[3], 'w') as f:
    for row in est:
        T = matrix(row[1:4], row[4:8]) @ Tip
        q = R_to_quat(T[:3, :3])
        f.write(f'{row[0]:.9f} {T[0, 3]:.6f} {T[1, 3]:.6f} {T[2, 3]:.6f} {q[0]:.9f} {q[1]:.9f} {q[2]:.9f} {q[3]:.9f}\n')
PY
  fi
  ate=$("$PY" "$S/p1_grandtour_ate.py" "$o/prism.tum" "$D/z/prism_position" 2>&1 | tail -1)
  echo "$rig,$name,$short,$(md5sum < "$o/front/odometry_tum.txt" | cut -c1-8),$(grep Maximum "$o/time.txt" | awk '{print $NF}'),$(cat "$o/wall.txt"),$ate" | tee -a "$W/grandtour.csv"
done
[[ -n ${KEEP_BAG:-} ]] || rm -rf "$BAG"
