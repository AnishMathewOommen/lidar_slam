#!/usr/bin/env bash
# The preregistered check of the long-term store on Oxford Spires (roadmap, "The long-term store at
# a second site"): for each site, the first sequence starts a store and the others are added in
# order with the live defaults and --relocalize-anywhere --detect-changes; then the store is
# scored (lifelong/consistency_score.py) and exported. Each sequence is converted without ROS 2
# (scripts/convert_oxford_spires_sequence.py, every second point), and its bag is deleted once
# the session is in. Resumable: a sequence with a line in oxford/<site>/chain.jsonl is skipped.
# Run from the bench directory (e.g. /home/user/bench/spires).
set -u
R=$(cd "$(dirname "$0")/../../../.." && pwd)
L=$R/bench_report/data/long_term_2026-11
O="--odometry-params $L/oxford/rko_lio_oxford.yaml --backend-params $R/lidarslam/param/lidarslam_mid360_rko_graph_walking.yaml"
run_site() {
  site=$1; shift
  mkdir -p "$site"
  first=1
  for seq in "$@"; do
    if [ -f "$site/chain.jsonl" ] && grep -q "\"$seq\"" "$site/chain.jsonl"; then first=0; continue; fi
    rm -rf "$site/$seq"; mkdir -p "$site/$seq"
    python3 -I "$R/scripts/convert_oxford_spires_sequence.py" "$seq" "$site/$seq/bag" --point-step 2 \
      > "$site/$seq/convert.log" 2>&1
    extra="--relocalize-anywhere --detect-changes"; [ $first = 1 ] && extra=""
    start=$(date +%s)
    python3 -I -m lidarslam live "$site/$seq/bag" $O --out "$site/$seq/run" --store "$site/store" $extra \
      > "$site/$seq/live.log" 2>&1
    code=$?
    python3 -I - "$site" "$seq" "$code" "$(( $(date +%s) - start ))" <<'PY' >> "$site/chain.jsonl"
import json, re, sys
site, seq, code, wall = sys.argv[1:]
text = open(f'{site}/{seq}/live.log').read()
start = text.rfind('\n{\n')
summary = json.loads(text[start + 1:text.index('\n}\n', start) + 2]) if start >= 0 else {}
keep = ('store_session', 'store_refused', 'store_anchor_stamp_sec', 'store_tilt_correction',
        'store_height_profile', 'store_height_check', 'store_removed_voxels', 'data_seconds',
        'process_peak_rss_mib')
print(json.dumps({'sequence': seq, 'exit': int(code), 'wall_s': int(wall),
                  **{k: summary.get(k) for k in keep}}))
PY
    rm -rf "$site/$seq/bag" "$site/$seq/run/pointcloud_map" "$site/$seq/run/map.pcd"
    first=0
  done
  python3 -I "$L/lifelong/consistency_score.py" "$site/store" --label "$site" > "$site/consistency.jsonl"
  python3 -I -m lidarslam store export "$site/store" > "$site/export.log" 2>&1
  echo "export_exit $?" >> "$site/export.log"
}
run_site bodleian 2024-03-15-bodleian-library-01 2024-05-20-bodleian-library-02
run_site christ_church 2024-03-18-christ-church-01 2024-03-18-christ-church-02 \
  2024-03-18-christ-church-03 2024-03-18-christ-church-04 2024-03-20-christ-church-05 \
  2024-03-20-christ-church-06
