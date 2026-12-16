#!/usr/bin/env bash
# One Pohang Canal sequence through G22 (+ TAC=1 tactical-gyro rig keys, + an optional variant yaml) by streaming
# (p14_pohang_stream.py), then the RTK score (p14_pohang_score.py) (bench_report/data/pohang_2026-12-02/plan.txt).
# usage: p14_pohang_run.sh SEQ [VARIANT_YAML]     Env: W (default /home/user/pohang_work), R, PY, TAC=1, START_S, MAX_S, NO_SCORE=1, NOBOX=1 (keep the boat's own returns), IMUOFF=-0.065 (AHRS clock offset)
set -eo pipefail
SEQ=$1; VAR=${2:-}
W=${W:-/home/user/pohang_work}; R=${R:-/home/user/lidar_slam}
PY=${PY:-/tmp/claude-0/-home-user-lidar-slam/4b11ccc8-557f-56c0-a590-ad3546c86573/scratchpad/venv/bin/python}
S=$R/bench_report/scripts
G=G22; [ -n "${TAC:-}" ] && G=G22t
TAG=$G${VAR:+_$(basename "${VAR%.*}")}${NOBOX:+_nobox}${IMUOFF:+_imuoff$IMUOFF}${MAX_S:+_s${START_S:-0}+$MAX_S}
OUT=$W/runs/$SEQ/$TAG
mkdir -p "$OUT" "$W/meta"
[ -s "$W/meta/rig_$SEQ.yaml" ] || (cd /tmp && "$PY" -I "$S/p14_pohang_stream.py" "$SEQ" "$W/meta/rigprobe" --rig-only --rig-yaml "$W/meta/rig_$SEQ.yaml")
"$PY" -I - "$R/configs/sota_v7/rko_lio_global_G22_2026-11-10.yaml" "$W/meta/rig_$SEQ.yaml" "$R/bench_report/data/pohang_2026-12-02/rig_pohang_keys.yaml" \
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
/usr/bin/time -v "$PY" -I "$S/p14_pohang_stream.py" "$SEQ" front --params params.yaml ${START_S:+--start-s $START_S} ${MAX_S:+--max-s $MAX_S} ${NOBOX:+--no-self-box} ${IMUOFF:+--imu-offset-s $IMUOFF} > stream.log 2> time_stream.txt || echo "stream exit $?" >> stream.log
if [ -z "${NO_SCORE:-}" ]; then
  (cd /tmp && "$PY" -I "$S/p14_pohang_score.py" "$OUT/front/odometry_tum.txt" "$SEQ" --frames "$OUT/front/frame_stats.csv" --json "$OUT/score.json" > /dev/null)
  "$PY" -c 'import json,sys; d=json.load(open(sys.argv[1])); print(sys.argv[2], sys.argv[3], "ate2d %.2f m (max %.2f) drift2d %.3f%% (100m %.3f, 800m %s) path %.0f m cov %.3f fixes %d" % (d["ate2d_m"], d["ate2d_max_m"], d["drift2d_pct"] or float("nan"), d["drift2d_100m_pct"] or float("nan"), d["drift2d_800m_pct"], d["path_m"], d["coverage"], d["fixes_used"]))' "$OUT/score.json" "$SEQ" "$TAG"
fi
