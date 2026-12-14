#!/usr/bin/env bash
# Hold-out sessions for the store-accuracy checks (roadmap, "Shrunk 3D profile on hold-out
# sessions"): each NCLT session outside store E's chain is appended, live with
# --relocalize-anywhere --detect-changes and the shipped defaults, to its own hard-linked copy of
# stores/lifelong_trace (E), with the lidarslam package of OVERLAY. Resumable per day.
# Run from the bench directory: holdout_run.sh OVERLAY
set -u
OV=$1
R=$(cd "$(dirname "$0")/../../../../.." && pwd)
L=$R/bench_report/data/long_term_2026-11
O="--odometry-params $L/rko_lio_nclt.yaml --backend-params $R/lidarslam/param/lidarslam_mid360_rko_graph_walking.yaml"
LS="python3 -I $L/oxford/with_module.py $OV"
W=accuracy/holdout
mkdir -p $W
for d in 2012-02-04 2012-02-12 2012-02-19 2012-04-29 2013-01-10 2013-04-05; do
  [ -f "$W/$d/done" ] && continue
  rm -rf "$W/$d"; mkdir -p "$W/$d"
  cp -al stores/lifelong_trace "$W/$d/E"
  $LS live "bags/${d}_gatein" $O --out "$W/$d/run" --store "$W/$d/E" \
    --relocalize-anywhere --detect-changes > "$W/$d/live.log" 2>&1
  echo "$? $(date +%s)" > "$W/$d/done"
  rm -rf "$W/$d/run/pointcloud_map" "$W/$d/run/map.pcd" "$W/$d/E/export"
done
