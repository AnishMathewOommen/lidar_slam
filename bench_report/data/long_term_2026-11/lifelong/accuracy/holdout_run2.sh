#!/usr/bin/env bash
# Hold-out sessions that overlap store E (roadmap, "Shrunk 3D profile on hold-out sessions,
# second run"): the stretches of fresh_windows.json the removal audit used (2012-01-08,
# 2012-02-04, 2012-02-12, 2012-02-19, 2013-04-05), converted again from NCLT's archives as in
# removal_breakdown_run.sh, each appended live with the shipped defaults and
# --relocalize-anywhere --detect-changes to its own hard-linked copy of store E, with the
# lidarslam package of OVERLAY. Resumable per day. Run from the bench directory.
set -u
OV=$1
R=$(cd "$(dirname "$0")/../../../../.." && pwd)
L=$R/bench_report/data/long_term_2026-11
B=https://s3.us-east-2.amazonaws.com/nclt.perl.engin.umich.edu
O="--odometry-params $L/rko_lio_nclt.yaml --backend-params $R/lidarslam/param/lidarslam_mid360_rko_graph_walking.yaml"
LS="python3 -I $L/oxford/with_module.py $OV"
W=accuracy/holdout2
mkdir -p $W
for d in 2012-01-08 2012-02-04 2012-02-12 2012-02-19 2013-04-05; do
  [ -f "$W/$d/done" ] && continue
  rm -rf "$W/$d"; mkdir -p "$W/$d" "sen/$d"
  [ -s "sen/$d/ms25.csv" ] || curl -s "$B/sensor_data/${d}_sen.tar.gz" | tar -xzO --wildcards "*/ms25.csv" > "sen/$d/ms25.csv"
  w=$(python3 -c "import json;w=json.load(open('fresh_windows.json'))['$d']['utime'];print(w[0],w[1])")
  set -- $w
  python3 -I "$R/scripts/convert_nclt_session.py" "$B/velodyne_data/${d}_vel.tar.gz" "sen/$d/ms25.csv" \
    "$W/$d/bag" --point-step 6 --from-utime "$1" --to-utime "$2" > "$W/$d/convert.log" 2>&1
  cp -al stores/lifelong_trace "$W/$d/E"
  $LS live "$W/$d/bag" $O --out "$W/$d/run" --store "$W/$d/E" \
    --relocalize-anywhere --detect-changes > "$W/$d/live.log" 2>&1
  echo "$? $(date +%s)" > "$W/$d/done"
  rm -rf "$W/$d/bag" "$W/$d/run/pointcloud_map" "$W/$d/run/map.pcd" "$W/$d/E/export"
done
