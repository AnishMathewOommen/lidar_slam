#!/usr/bin/env bash
# One Boreas sequence through G22 (+ an optional variant) by streaming (p11_boreas_stream.py; no bag), then the score
# (p11_boreas_score.py) against applanix/lidar_poses.csv, fetched only after the run (bench_report/data/boreas_2026-11-29/plan.txt).
# usage: p11_boreas_run.sh SEQUENCE [VARIANT_YAML]     e.g. boreas-2021-01-26-11-22
# Env: DROP=dark|dark_isolated (snow filter in the stream; tag suffix _drop<DROP>), IMU=dmu (Boreas-RT: DMU41, adds rig_tactical_gyro; the tag becomes G22t), W (default /home/user/boreas_work), R, PY, NO_SCORE=1 (do not fetch the reference: holdout runs before their scoring)
set -euo pipefail
SEQ=$1; VAR=${2:-}
W=${W:-/home/user/boreas_work}; R=${R:-/home/user/lidar_slam}
PY=${PY:-/tmp/claude-0/-home-user-lidar-slam/4b11ccc8-557f-56c0-a590-ad3546c86573/scratchpad/venv/bin/python}
S=$R/bench_report/scripts
IMU=${IMU:-applanix_raw}
G=G22; [ "$IMU" = dmu ] && [ -z "${NOTAC:-}" ] && G=G22t
TAG=$G${VAR:+_$(basename "${VAR%.*}")}${DROP:+_drop$DROP}${BLANK:+_blank${BLANK// /+}}
OUT=$W/runs/$SEQ/$TAG
mkdir -p "$OUT" "$W/meta"
[ -s "$W/meta/rig_$SEQ.yaml" ] || (cd /tmp && "$PY" -I "$S/p11_boreas_stream.py" "$SEQ" "$W/meta/rigprobe" --imu "$IMU" --rig-only --rig-yaml "$W/meta/rig_$SEQ.yaml")
"$PY" -I - "$R/configs/sota_v7/rko_lio_global_G22_2026-11-10.yaml" "$W/meta/rig_$SEQ.yaml" $([ "$G" = G22t ] && echo "$R/configs/sota_v7/rig_tactical_gyro_2026-11-09.yaml") ${VAR:+"$VAR"} > "$OUT/params.yaml" <<'PYEOF'
import sys, yaml
merged = {}
for p in sys.argv[1:]:
    d = yaml.safe_load(open(p))
    if isinstance(d, dict) and len(d) == 1 and 'ros__parameters' in next(iter(d.values())):
        d = next(iter(d.values()))['ros__parameters']
    merged.update(d)
if merged.get('keypoint_observability_voxel_multiplier', 0) > 0:
    merged['keypoint_observability_log_path'] = 'obslog.txt'
merged.update({'odom_frame': 'odom', 'lidar_frame': '', 'imu_frame': '', 'publish_deskewed_scan': False})
yaml.safe_dump({'/**': {'ros__parameters': merged}}, sys.stdout, sort_keys=True)
PYEOF
cd "$OUT"
/usr/bin/time -v "$PY" -I "$S/p11_boreas_stream.py" "$SEQ" front --imu "$IMU" ${DROP:+--drop $DROP} ${BLANK:+--blank $BLANK} --params params.yaml ${MAXL:+--max-lidar $MAXL} ${START:+--start $START} > stream.log 2> time_stream.txt \
  || echo "stream exit $?" >> stream.log
if [ -z "${NO_SCORE:-}" ]; then
  mkdir -p "$W/gt/$SEQ"
  [ -s "$W/gt/$SEQ/lidar_poses.csv" ] || curl -sf "https://boreas.s3.us-west-2.amazonaws.com/$SEQ/applanix/lidar_poses.csv" -o "$W/gt/$SEQ/lidar_poses.csv"
  "$PY" -I "$S/p11_boreas_score.py" front/odometry_tum.txt "$W/gt/$SEQ/lidar_poses.csv" --json score.json > /dev/null
  "$PY" -c 'import json,sys; d=json.load(open("score.json")); print(sys.argv[1], sys.argv[2], "ate %.3f kitti_t %.3f%% kitti_r %.4f deg/100m scale %.5f cov %.3f path %.0f m" % (d["ate_se3"], d["kitti_t_pct"] or float("nan"), d["kitti_r_deg_per_100m"] or float("nan"), d["sim3_scale"], d["coverage"], d["path_m"]))' "$SEQ" "$TAG"
fi
