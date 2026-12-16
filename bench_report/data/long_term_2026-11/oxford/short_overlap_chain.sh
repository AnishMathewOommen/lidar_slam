#!/usr/bin/env bash
# The preregistered check of a height offset for updates that overlap the store briefly (roadmap,
# "A height offset for updates that overlap the store briefly"): oxford_chain.sh on three other
# Oxford Spires sites, with the repository's modules (OVERLAY, with_module.py). Usage:
# OVERLAY=DIR short_overlap_chain.sh [keble|observatory|blenheim|all], from the bench directory.
# Each sequence is converted without ROS 2 and its bag deleted once the session is in. Resumable: a
# sequence with a line in <site>/chain.jsonl is skipped.
set -u
R=$(cd "$(dirname "$0")/../../../.." && pwd)
L=$R/bench_report/data/long_term_2026-11
OV=${OVERLAY:?set OVERLAY to the lidarslam overlay directory}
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
    python3 -I "$L/oxford/with_module.py" "$OV" live "$site/$seq/bag" $O --out "$site/$seq/run" --store "$site/store" $extra \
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
  python3 -I "$L/oxford/with_module.py" "$OV" store export "$site/store" > "$site/export.log" 2>&1
  echo "export_exit $?" >> "$site/export.log"
}

case "${1:-all}" in
  keble|all) run_site keble 2024-03-12-keble-college-02 2024-03-12-keble-college-03 \
    2024-03-12-keble-college-04 2024-03-12-keble-college-05 ;;&
  observatory|all) run_site observatory 2024-03-13-observatory-quarter-01 \
    2024-03-13-observatory-quarter-02 ;;&
  blenheim|all) run_site blenheim 2024-03-14-blenheim-palace-01 2024-03-14-blenheim-palace-02 \
    2024-03-14-blenheim-palace-05 ;;&
  # The guard check (roadmap, "Only a height offset when the overlap is short"): other orders.
  christ_church2|all2) run_site christ_church2 2024-03-18-christ-church-02 \
    2024-03-18-christ-church-03 2024-03-20-christ-church-05 ;;&
  keble2|all2) run_site keble2 2024-03-12-keble-college-03 2024-03-12-keble-college-02 \
    2024-03-12-keble-college-05 ;;&
  blenheim2|all2) run_site blenheim2 2024-03-14-blenheim-palace-05 2024-03-14-blenheim-palace-01 \
    2024-03-14-blenheim-palace-02 ;;&
  observatory2|all2) run_site observatory2 2024-03-13-observatory-quarter-02 \
    2024-03-13-observatory-quarter-01 ;;
esac
