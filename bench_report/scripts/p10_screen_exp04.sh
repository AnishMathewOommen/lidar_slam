#!/usr/bin/env bash
# HILTI 2022 exp04 for a G screen without ROS (as screen_g24's run 1): stream the ROS 1 bag from Hugging Face into a
# ROS 2 bag (p5_ros1_stream_to_ros2.py), run the configurations (p10_screen_pair.sh, PAIRS), score with
# scripts/ape_from_tum.py --interpolate against the HILTI control points. Writes $W/exp04.csv: config,ape,md5,rss_kb,wall_s
# Env: W (default /home/user/screen/exp04), PAIRS, CONFIGS (run names scored; default "G22 G24").
set -uo pipefail
R=${R:-/home/user/lidar_slam}; S=$R/bench_report/scripts; W=${W:-/home/user/screen/exp04}
VENV=${VENV:-/tmp/claude-0/-home-user-lidar-slam/4b11ccc8-557f-56c0-a590-ad3546c86573/scratchpad/venv}; PY=$VENV/bin/python
mkdir -p "$W"; cd "$W"
[ -s gt.txt ] || curl -sf -o gt.txt "https://hilti-challenge.com/assets/2022/ground_truth/exp04_construction_upper_level.txt"
if [ ! -f bag.ok ]; then
  rm -rf bag
  curl -sSL --fail "https://huggingface.co/datasets/Hilti-Research/hilti-slam-challenge-2022/resolve/e62017f907007fdc5ab8c721842e4ae7359d7f49/rosbags/exp04_construction_upper_level.bag" \
    | (cd /tmp && "$PY" -I "$S/p5_ros1_stream_to_ros2.py" - "$W/bag" --lidar /hesai/pandar --imu /alphasense/imu \
         --time-field time --summary "$W/summary.json" > "$W/convert.log" 2>&1) && touch bag.ok || { echo "exp04: fetch failed"; exit 1; }
fi
bash "$S/p10_screen_pair.sh" "$R/bench_report/params/exp04_gyro002_jerk1000.yaml" bag pair /hesai/pandar /alphasense/imu
for c in ${CONFIGS:-G22 G24}; do
  python3 "$R/scripts/ape_from_tum.py" --ref gt.txt --est "pair/$c/front/odometry_tum.txt" --out "pair/$c/ape.txt" --interpolate >/dev/null 2>&1
  echo "$c,$(awk '/^rmse:/ {print $2}' "pair/$c/ape.txt"),$(md5sum < "pair/$c/front/odometry_tum.txt" | cut -c1-8),$(grep Maximum "pair/$c/time.txt" | awk '{print $NF}'),$(cat "pair/$c/wall.txt")" | tee -a "$W/exp04.csv"
done
echo "exp04 done"
