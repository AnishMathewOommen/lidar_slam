#!/usr/bin/env bash
# One SubSurfaceGeoRobo bag through G22 + the rig (+ the tactical-gyro rig keys with TAC=1, + an optional variant yaml)
# by p13_mine_stream.py (bench_report/data/mine_2026-12-02/plan.txt). No scoring here (p13_mine_score.py).
# usage: p13_mine_run.sh BAG [VARIANT_YAML]     Env: W (default /home/user/mine_work), R, PY, TAC=1, STAMP=start
set -euo pipefail
BAG=$1; VAR=${2:-}
W=${W:-/home/user/mine_work}; R=${R:-/home/user/lidar_slam}
PY=${PY:-/tmp/claude-0/-home-user-lidar-slam/4b11ccc8-557f-56c0-a590-ad3546c86573/scratchpad/venv/bin/python}
S=$R/bench_report/scripts; D=$R/bench_report/data/mine_2026-12-02
SEQ=$(basename "$BAG" .bag)
G=G22; [ -n "${TAC:-}" ] && G=G22t
TAG=$G${VAR:+_$(basename "${VAR%.*}")}${STAMP:+_stamp$STAMP}
OUT=$W/runs/$SEQ/$TAG
mkdir -p "$OUT" "$W/meta"
[ -s "$W/meta/rig_$SEQ.yaml" ] || (cd /tmp && "$PY" -I "$S/p13_mine_stream.py" "$BAG" "$W/meta/rigprobe" --rig-only --rig-yaml "$W/meta/rig_$SEQ.yaml")
"$PY" -I - "$R/configs/sota_v7/rko_lio_global_G22_2026-11-10.yaml" "$W/meta/rig_$SEQ.yaml" "$D/variants/rig_rs16_narrow.yaml" \
  $([ "$G" = G22t ] && echo "$R/configs/sota_v7/rig_tactical_gyro_2026-11-09.yaml") ${VAR:+"$VAR"} > "$OUT/params.yaml" <<'PYEOF'
import sys, yaml
merged = {}
for p in sys.argv[1:]:
    d = yaml.safe_load(open(p))
    if isinstance(d, dict) and len(d) == 1 and 'ros__parameters' in next(iter(d.values())):
        d = next(iter(d.values()))['ros__parameters']
    merged.update(d)
merged.update({'odom_frame': 'odom', 'lidar_frame': '', 'imu_frame': '', 'publish_deskewed_scan': False})
yaml.safe_dump({'/**': {'ros__parameters': merged}}, sys.stdout, sort_keys=True)
PYEOF
cd "$OUT"
/usr/bin/time -v "$PY" -I "$S/p13_mine_stream.py" "$BAG" front --params params.yaml ${STAMP:+--stamp $STAMP} > stream.log 2> time_stream.txt || echo "stream exit $?" >> stream.log
echo "$SEQ $TAG done: $(grep -c . front/odometry_tum.txt 2>/dev/null || echo 0) poses"
