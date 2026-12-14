#!/usr/bin/env bash
# The overlap-gated tracking check (roadmap, "Store tracking with an overlap gate on new
# stretches"): the stretches of accuracy/second_passes.json (second_passes.py), converted from
# NCLT's archives as in holdout_run2.sh and kept in accuracy/second_bags, each appended live with
# --relocalize-anywhere --detect-changes plus the live options given after NAME to its own
# hard-linked copy of store E under accuracy/<NAME>. Resumable per day. Run from the bench
# directory.
#   second_run.sh OVERLAY NAME [LIVE_OPTION ...]
set -u
OV=$1; NAME=$2; shift 2
EXTRA=("$@")
R=$(cd "$(dirname "$0")/../../../../.." && pwd)
L=$R/bench_report/data/long_term_2026-11
B=https://s3.us-east-2.amazonaws.com/nclt.perl.engin.umich.edu
O="--odometry-params $L/rko_lio_nclt.yaml --backend-params $R/lidarslam/param/lidarslam_mid360_rko_graph_walking.yaml"
LS="python3 -I $L/oxford/with_module.py $OV"
W=accuracy/$NAME
G=accuracy/second_bags
mkdir -p "$W" "$G"
for d in $(python3 -c "import json;print(' '.join(k for k,v in json.load(open('accuracy/second_passes.json')).items() if v))"); do
  [ -f "$W/$d/done" ] && continue
  mkdir -p "$W/$d" "sen/$d"
  if [ ! -f "$G/$d.ok" ]; then
    [ -s "sen/$d/ms25.csv" ] || curl -s "$B/sensor_data/${d}_sen.tar.gz" | tar -xzO --wildcards "*/ms25.csv" > "sen/$d/ms25.csv"
    w=$(python3 -c "import json;w=json.load(open('accuracy/second_passes.json'))['$d']['utime'];print(w[0],w[1])")
    read -r U0 U1 <<< "$w"
    python3 -I "$R/scripts/convert_nclt_session.py" "$B/velodyne_data/${d}_vel.tar.gz" "sen/$d/ms25.csv" \
      "$G/$d" --point-step 6 --from-utime "$U0" --to-utime "$U1" > "$G/$d.convert.log" 2>&1 && touch "$G/$d.ok"
  fi
  [ -d "$W/$d/E" ] || cp -al stores/lifelong_trace "$W/$d/E"
  $LS live "$G/$d" $O --out "$W/$d/run" --store "$W/$d/E" \
    --relocalize-anywhere --detect-changes "${EXTRA[@]}" > "$W/$d/live.log" 2>&1
  echo "$? $(date +%s)" > "$W/$d/done"
  rm -rf "${W:?}/${d:?}/run/pointcloud_map" "${W:?}/${d:?}/run/map.pcd" "${W:?}/${d:?}/E/export"
done
