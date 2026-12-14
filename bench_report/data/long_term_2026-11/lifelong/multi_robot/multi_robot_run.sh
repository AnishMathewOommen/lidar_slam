#!/usr/bin/env bash
# Robots sharing one store (preregistered, roadmap "Several robots updating one store at the same
# time"). Two hard-linked copies of stores/lifelong_trace (E) cut after its first 15 sessions
# (2012-01-15 .. 2012-10-28): into multi_robot/concurrent the three robots 2012-11-04, 2012-11-16
# and 2012-11-17 run at the same time; into multi_robot/sequential the same three run one after
# another. Same bags and options as trace_chain.sh, with the lidarslam package of OVERLAY (the
# installed one with the repository's store.py and height_check.py). Then both stores are scored
# (consistency_score.py) and exported. Run from the bench directory: multi_robot_run.sh OVERLAY
set -u
OV=$1
R=$(cd "$(dirname "$0")/../../../../.." && pwd)
L=$R/bench_report/data/long_term_2026-11
O="--odometry-params $L/rko_lio_nclt.yaml --backend-params $R/lidarslam/param/lidarslam_mid360_rko_graph_walking.yaml"
LS="python3 -I $L/oxford/with_module.py $OV"
ROBOTS="2012-11-04 2012-11-16 2012-11-17"
W=multi_robot
cut() {
  [ -f "$W/$1/store.json" ] && return
  mkdir -p "$W/$1/sessions"
  for i in $(seq 0 14); do cp -al "stores/lifelong_trace/sessions/$(printf %04d $i)" "$W/$1/sessions/"; done
  python3 -I -c "import json,sys;d=json.load(open('stores/lifelong_trace/store.json'));d['sessions']=d['sessions'][:15];json.dump(d,open(sys.argv[1],'w'),indent=2)" "$W/$1/store.json"
}
robot() {  # store day
  s=$(date +%s)
  $LS live bags/$2 $O --out "$W/run_$1_$2" --store "$W/$1" --relocalize-anywhere --detect-changes \
    > "$W/log_$1_$2.txt" 2>&1
  code=$?
  rm -rf "$W/run_$1_$2/pointcloud_map" "$W/run_$1_$2/map.pcd"
  python3 -I - "$W/log_$1_$2.txt" "$1" "$2" "$code" "$s" "$(date +%s)" <<'PY' >> "$W/robots.jsonl"
import json, sys
log, store, day, code, start, end = sys.argv[1], sys.argv[2], sys.argv[3], int(sys.argv[4]), int(sys.argv[5]), int(sys.argv[6])
text = open(log).read()
summary = json.JSONDecoder().raw_decode(text[text.rindex('\n{\n') + 1:])[0] if '\n{\n' in text else {}
keep = ('store_session', 'store_refused', 'store_start_stamp_sec', 'store_anchor_stamp_sec',
        'store_tilt_correction', 'store_height_profile', 'store_height_check',
        'store_removed_voxels', 'data_seconds', 'process_peak_rss_mib')
print(json.dumps({'store': store, 'day': day, 'exit': code, 'start': start, 'end': end,
                  **{k: summary.get(k) for k in keep}}))
PY
}
score() {
  python3 -I - "$OV" "$L/lifelong/consistency_score.py" "$W/$1" "$1" <<'PY' > "$W/consistency_$1.jsonl"
import runpy, sys
sys.path.insert(0, sys.argv[1])
script = sys.argv[2]
sys.argv = [script, sys.argv[3], '--label', sys.argv[4]]
runpy.run_path(script, run_name='__main__')
PY
  $LS store export "$W/$1" > "$W/export_$1.log" 2>&1
  echo "export_exit $?" >> "$W/export_$1.log"
}
mkdir -p $W
cut concurrent; cut sequential
if ! grep -q '"store": "concurrent"' $W/robots.jsonl 2>/dev/null; then
  for day in $ROBOTS; do robot concurrent $day & done
  wait
fi
for day in $ROBOTS; do
  grep -q "\"store\": \"sequential\", \"day\": \"$day\"" $W/robots.jsonl 2>/dev/null || robot sequential $day
done
score concurrent; score sequential
