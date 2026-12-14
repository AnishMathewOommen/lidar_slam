#!/usr/bin/env bash
# train.sh DATASET_DIR : 7000 steps, as the earlier comparison; log + ply in the dataset dir
set -u
D=$1
B=${VISLOC_EXAMPLES:-/home/user/rsasaki0109/visloc-rs/target/release/examples}
cd "$D" || exit 1
SECONDS=0
$B/gsplat_train --data . --steps 7000 --eval-every 1000 --max-gaussians 600000 \
  --out scene.ply > train.log 2>&1
echo "EXIT $? wall ${SECONDS}s" >> train.log
