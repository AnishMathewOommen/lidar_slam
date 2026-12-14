#!/usr/bin/env bash
# Robots sharing a store through the map server (preregistered, roadmap "A map server for several
# robots"). The server serves a hard-linked copy of stores/lifelong_trace (E) cut after its first
# 15 sessions; the robots 2012-11-04, 2012-11-16 and 2012-11-17 each keep their own mirror, start
# at the same time with `live --map-server`, and push their sessions back. Same bags and options
# as multi_robot_run.sh, with the lidarslam package of OVERLAY (the installed one with the
# repository's store.py, height_check.py, map_server.py and __main__.py). Then the served store is
# scored. Run from the bench directory: map_server_run.sh OVERLAY
set -u
OV=$1
R=$(cd "$(dirname "$0")/../../../../.." && pwd)
L=$R/bench_report/data/long_term_2026-11
O="--odometry-params $L/rko_lio_nclt.yaml --backend-params $R/lidarslam/param/lidarslam_mid360_rko_graph_walking.yaml"
LS="python3 -I $L/oxford/with_module.py $OV"
W=map_server
PORT=8771
mkdir -p $W/served/sessions
if [ ! -f $W/served/store.json ]; then
  for i in $(seq 0 14); do cp -al "stores/lifelong_trace/sessions/$(printf %04d $i)" "$W/served/sessions/"; done
  python3 -I -c "import json,sys;d=json.load(open('stores/lifelong_trace/store.json'));d['sessions']=d['sessions'][:15];json.dump(d,open(sys.argv[1],'w'),indent=2)" "$W/served/store.json"
fi
$LS serve $W/served --port $PORT > $W/server.log 2>&1 &
server=$!
for _ in $(seq 60); do grep -q serving $W/server.log && break; sleep 1; done
robots=""
for day in 2012-11-04 2012-11-16 2012-11-17; do
  (
    s=$(date +%s)
    $LS live bags/$day $O --out $W/run_$day --store $W/mirror_$day --map-server http://127.0.0.1:$PORT \
      --relocalize-anywhere --detect-changes > $W/log_$day.txt 2>&1
    code=$?
    rm -rf $W/run_$day/pointcloud_map $W/run_$day/map.pcd
    python3 -I - $W/log_$day.txt $day $code $s $(date +%s) <<'PY' >> $W/robots.jsonl
import json, sys
log, day, code, start, end = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4]), int(sys.argv[5])
text = open(log).read()
summary = json.JSONDecoder().raw_decode(text[text.rindex('\n{\n') + 1:])[0] if '\n{\n' in text else {}
keep = ('store_session', 'store_refused', 'store_start_stamp_sec', 'store_anchor_stamp_sec',
        'store_height_check', 'store_removed_voxels', 'process_peak_rss_mib', 'map_server')
print(json.dumps({'day': day, 'exit': code, 'start': start, 'end': end,
                  **{k: summary.get(k) for k in keep}}))
PY
  ) &
  robots="$robots $!"
done
wait $robots
# the server rebuilds the bundle after each push; wait for the one with all 18 sessions
for _ in $(seq 900); do grep -q "exported 18 sessions" $W/server.log && break; sleep 2; done
curl -s http://127.0.0.1:$PORT/map > $W/map.json
curl -s "http://127.0.0.1:$PORT/map/cells?x=0&y=0&r=50" > $W/cells_origin.json
kill $server
python3 -I - "$OV" "$L/lifelong/consistency_score.py" "$W/served" <<'PY' > "$W/consistency_served.jsonl"
import runpy, sys
sys.path.insert(0, sys.argv[1])
script = sys.argv[2]
sys.argv = [script, sys.argv[3], '--label', 'served']
runpy.run_path(script, run_name='__main__')
PY
