# Pose sources for 3DGS on KITTI raw 0018

These scripts train the same 3DGS on the same 199 KITTI images several
times, each time with camera poses from a different source. Each splat is
then scored twice: at its own poses and at the GPS/INS poses. The results
and what they mean are in
[docs/readme-media.md](../../../docs/readme-media.md#pose-sources-vs-gpsins-follow-up).

All paths are under `$STUDY_WORK` (default `/home/user/work`). The visloc-rs
binaries are taken from `$VISLOC_EXAMPLES`, which defaults to a visloc-rs
checkout's `target/release/examples`.

## 1. Data

```bash
cd $STUDY_WORK
V=<visloc-rs>/scripts; L=<lidar_slam>/scripts
# Grey stereo, OXTS and the colour frames 0-400 (colour_frames.txt: one number per line)
python3 $V/fetch_kitti_raw_drive.py --drive 2011_09_30_drive_0018 --out kitti_raw --skip-tracklets
python3 $V/fetch_kitti_raw_drive.py --drive 2011_09_30_drive_0018 --out kitti_raw --skip-tracklets --colour-frames colour_frames.txt
# Velodyne + IMU rosbag of the same frames
python3 $L/fetch_kitti_raw_drive.py 2011_09_30 0018 lidar_seg --first 0 --count 401 --image-step 1 --voxel 0.1
# EuRoC layout for the VI-SLAM, with the OXTS ground truth (gt_imu.tum)
python3 $V/kitti_raw_to_euroc.py --raw kitti_raw/2011_09_30 --drive 2011_09_30_drive_0018 --out euroc0018
```

## 2. Poses (written to `exp/<arm>/poses.txt`)

Run these from `$STUDY_WORK/exp`, with the scripts copied there.

```bash
python3 prep_images.py                       # 199 images at half size
python3 gt_poses.py                          # gt: OXTS GPS/INS
# lidar: LiDAR + IMU odometry (pip `lidarslam`, RKO-LIO). The rig file is
# bench_report/data/kitti/raw05_2026-10-31/rig_kitti_raw.yaml.
python -m lidarslam odometry ../lidar_seg/bag --params rig.yaml --out ../lidar_run \
  --lidar-topic /kitti/velo --imu-topic /kitti/imu
python3 tum_to_poses.py ../lidar_run/odometry_tum.txt lidar
# vislam: stereo + IMU (visloc-rs Basalt port with its online mapper)
<visloc-rs>/target/release/examples/basalt_euroc_online_slam_demo --euroc-dir ../euroc0018 \
  --calibration ../euroc0018/calibration.json --config <visloc-rs>/configs/basalt/kitti/kitti_config.json \
  --out-dir ../vio_run --max-frames 420
python3 tum_to_poses.py ../vio_run/trajectory_online.tum vislam
# sfm*: camera-only COLMAP (pycolmap 4.2.1), sequential matching with overlap N
python3 arm_sfm.py 10 sfm; python3 arm_sfm.py 20 sfm_o20
python3 eval_poses.py lidar vislam sfm sfm_o20   # Sim(3) / SE(3) ATE, scale, gravity tilt
```

## 3. Splats and scores

```bash
python extract_scans.py                      # LiDAR scans of the frames (needs `rosbags`)
python3 build_dataset.py lidar lidar         # ARM INIT: lidar | sfm | lidar_s
./train.sh ds_lidar_lidar                    # gsplat_train, 7000 steps
python3 eval_splat.py ds_lidar_lidar         # PSNR at own / true poses, depth vs LiDAR
python3 plot_trajectories.py traj.png
```

- `build_dataset.py` holds out every 8th image (25 views), as `gsplat_train`
  does. It writes `eval_gt/`, the held-out views at the GPS/INS poses mapped
  into the arm's frame by one Sim(3) fitted on the training camera centres.
- `INIT` picks the initial points:
  - `lidar`: the LiDAR scans placed with the arm's poses.
  - `sfm`: the SfM sparse points.
  - `lidar_s`: the arm's poses multiplied by the global GPS/INS scale, with
    the LiDAR scans placed on them. This is "SfM, then one IMU/GNSS scale
    afterwards".
- visloc-rs `gsplat_eval --ref-data ds_gt_lidar` gives the same
  reference-pose PSNR without these scripts (visloc-rs
  `docs/splat_reference_poses.md`).
