#!/usr/bin/env bash
# Runs the G25 screen (bench_report/data/phase1_global/screen_g25/plan.txt): exp04, FoMo red x4, Odyssey x7, MapsHD x8,
# candidates G25a/b/c (tau 0.10/0.15/0.20) laid over G22. G22's and G24's scores come from screen_g24.
set -uo pipefail
R=${R:-/home/user/lidar_slam}; S=$R/bench_report/scripts; D=$R/bench_report/data/phase1_global
VENV=${VENV:-/tmp/claude-0/-home-user-lidar-slam/4b11ccc8-557f-56c0-a590-ad3546c86573/scratchpad/venv}; PY=$VENV/bin/python
G22=$R/configs/sota_v7/rko_lio_global_G22_2026-11-10.yaml
export PAIRS="G25a:$G22,$D/rko_lio_candidate_G25a_2026-11-28.yaml G25b:$G22,$D/rko_lio_candidate_G25b_2026-11-28.yaml G25c:$G22,$D/rko_lio_candidate_G25c_2026-11-28.yaml"
export CONFIGS="G25a G25b G25c"
B=/home/user/screen25; mkdir -p $B
for fam in ${@:-exp04 fomo odyssey mapshd}; do
  case $fam in
    exp04) W=$B/exp04 bash "$S/p10_screen_exp04.sh"; rm -rf $B/exp04/bag ;;
    fomo)
      FW=/home/user/fomo_work
      while read -r n d; do
        [ -d "$FW/bags/$n" ] || (cd $FW && "$PY" -I "$S/p10_fomo_stream_to_ros2.py" "$d" "bags/$n" --jobs 8 \
            --rig-yaml "$B/rig_$n.yaml" --summary "$B/bag_$n.json" > "$B/conv_$n.log" 2>&1 < /dev/null) || { echo "$n: conversion failed"; continue; }
        cmp -s "$B/rig_$n.yaml" "$FW/meta/rig_$n.yaml" || [ ! -f "$B/rig_$n.yaml" ] || echo "$n: rig differs from phase A"
        for c in a b c; do
          SKIP_BACKEND=1 bash "$S/p10_fomo_run.sh" "$n" "$d" "$D/rko_lio_candidate_G25${c}_2026-11-28.yaml" < /dev/null
          t=$FW/runs/$n/G22_rko_lio_candidate_G25${c}_2026-11-28/front/odometry_tum.txt
          a=$(python3 "$S/p10_fomo_score.py" "$t" "$FW/gt/$n/gt.txt" | python3 -c 'import json,sys; print("%.5f" % json.load(sys.stdin)["ate"])')
          echo "$n,G25$c,$a,$(md5sum < "$t" | cut -c1-8)" | tee -a $B/fomo.csv
        done
        rm -rf "$FW/bags/$n"
      done <<'LIST'
red_2025-09-24 2025-09-24/red_2025-09-24-10-45
red_2025-01-10 2025-01-10/red_2025-01-10-12-02
red_2025-03-10 2025-03-10/red_2025-03-10-16-53
red_2025-08-20 2025-08-20/red_2025-08-20-10-42
LIST
      ;;
    odyssey) W=$B/odyssey bash "$S/p10_screen_odyssey.sh" ;;
    mapshd) W=$B/mapshd bash "$S/p10_screen_mapshd.sh" ;;
  esac
done
echo "g25 screen done"
