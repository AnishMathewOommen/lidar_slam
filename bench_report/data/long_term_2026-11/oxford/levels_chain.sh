#!/usr/bin/env bash
# The preregistered check of level-aware height comparison on Oxford Spires Christ Church (roadmap,
# "Height comparison that keeps stacked levels apart"): a copy of the Christ Church store of
# oxford_chain.sh (01 and 02, hard links, without the refused 03) gets 03, 04, 05 and 06 in order
# with the live defaults and --relocalize-anywhere --detect-changes, run with the lidarslam
# package of OVERLAY (the installed one with the repository's height_check.py); then the store is
# scored and exported. Resumable through christ_church_levels/chain.jsonl.
# Run from the bench directory (e.g. /home/user/bench/spires): levels_chain.sh OVERLAY
set -u
OV=$1
R=$(cd "$(dirname "$0")/../../../.." && pwd)
L=$R/bench_report/data/long_term_2026-11
O="--odometry-params $L/oxford/rko_lio_oxford.yaml --backend-params $R/lidarslam/param/lidarslam_mid360_rko_graph_walking.yaml"
LS="python3 -I $L/oxford/with_module.py $OV"
site=christ_church_levels
if [ ! -d "$site/store" ]; then
  mkdir -p "$site"
  cp -al christ_church/store "$site/store.tmp"
  rm -rf "$site/store.tmp/sessions/0002" "$site/store.tmp/export"
  mv "$site/store.tmp" "$site/store"
fi
for seq in 2024-03-18-christ-church-03 2024-03-18-christ-church-04 2024-03-20-christ-church-05 \
    2024-03-20-christ-church-06; do
  if [ -f "$site/chain.jsonl" ] && grep -q "\"$seq\"" "$site/chain.jsonl"; then continue; fi
  rm -rf "$site/$seq"; mkdir -p "$site/$seq"
  python3 -I "$R/scripts/convert_oxford_spires_sequence.py" "$seq" "$site/$seq/bag" --point-step 2 \
    > "$site/$seq/convert.log" 2>&1
  start=$(date +%s)
  $LS live "$site/$seq/bag" $O --out "$site/$seq/run" --store "$site/store" \
    --relocalize-anywhere --detect-changes > "$site/$seq/live.log" 2>&1
  code=$?
  python3 -I - "$site" "$seq" "$code" "$(( $(date +%s) - start ))" <<'PY' >> "$site/chain.jsonl"
import json, sys
site, seq, code, wall = sys.argv[1:]
text = open(f'{site}/{seq}/live.log').read()
start = text.rfind('\n{\n')
summary = json.loads(text[start + 1:text.index('\n}\n', start) + 2]) if start >= 0 else {}
keep = ('store_session', 'store_refused', 'store_anchor_stamp_sec', 'store_start_stamp_sec',
        'store_tilt_correction', 'store_height_profile', 'store_height_check',
        'store_removed_voxels', 'data_seconds', 'process_peak_rss_mib')
print(json.dumps({'sequence': seq, 'exit': int(code), 'wall_s': int(wall),
                  **{k: summary.get(k) for k in keep}}))
PY
  rm -rf "$site/$seq/bag" "$site/$seq/run/pointcloud_map" "$site/$seq/run/map.pcd"
done
python3 -I - "$OV" "$L/lifelong/consistency_score.py" "$site/store" <<'PY' > "$site/consistency.jsonl"
import runpy, sys
sys.path.insert(0, sys.argv[1])
script, store = sys.argv[2], sys.argv[3]
sys.argv = [script, store, '--label', 'christ_church_levels']
runpy.run_path(script, run_name='__main__')
PY
$LS store export "$site/store" > "$site/export.log" 2>&1
echo "export_exit $?" >> "$site/export.log"
