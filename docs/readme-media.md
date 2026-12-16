# README media

## Live map building (`ros/lidarslam/images/slam_koide_outdoor_hard_02a.gif`)

**Data:** [Hard Point Cloud Localization Dataset](https://zenodo.org/records/10122133) (Koide et al., CC BY 4.0), sequence `outdoor_hard_02a`.
- Handheld Livox MID-360, 363 s.
- About 554 m of ground-truth path in the evaluated window.

The dataset publishes IMU acceleration in g, and RKO-LIO expects m/s². The first step therefore rescales `/livox/imu` and copies `/livox/points` unchanged.

**Run:**

```bash
python3 tools/readme_media/scale_imu_bag.py <dataset>/sequences/outdoor_hard_02a outdoor_hard_02a_scaled
bash scripts/run_rko_lio_graph_benchmark.sh \
  --bag outdoor_hard_02a_scaled --lidar-topic /livox/points --imu-topic /livox/imu \
  --base-frame livox_frame \
  --rko-param ros/lidarslam/param/rko_lio_mid360_handheld_outdoor.yaml \
  --lidarslam-param ros/lidarslam/param/lidarslam.yaml \
  --reference-tum gt_02a.tum --reference-meta ref_meta.json --skip-reference-gen \
  --publish-static-tf false --quiescence-secs 60 --save-timeout-secs 420 \
  --output-dir run_02a
```

- `gt_02a.tum` is the dataset ground truth for this sequence in TUM format. `ref_meta.json` is `{}`.
- RKO-LIO uses `ros/lidarslam/param/rko_lio_mid360_handheld_outdoor.yaml`. Its two changes from the earlier outdoor settings (`voxel_size` 0.5, gravity alignment over a 40 s window) were **selected on this sequence**. They were then checked unchanged on `outdoor_hard_02b` and `01b`. Three later changes were checked on all sequences: `max_scan_delta_sec` of 3 s fixes a heading failure on `01b` and leaves this sequence unchanged, re-levelling the local map lowers vertical error on all three, and `min_icp_keypoints: 100` skips occluded scans (held-out `01a` 1.56 → 0.72 m, this sequence 0.53 → 0.55 m). See [the profile study](research/koide-handheld-outdoor-profile-2026-10.md).
- `scanmatcher` and `graph_based_slam` were built from `acffebf`. Its C++ sources, launch files and parameters are identical to `develop` at `1c1bc322`; only two Python tests differ.
- RKO-LIO was built from the pinned `e5f731f`.

**Result** (`metrics.json`, Umeyama SE(3) alignment):

| Metric | Value |
| --- | --- |
| Scans tracked | 2870 / 2880 (99.7%) |
| Raw APE RMSE / max | 0.55 m / 1.42 m (previous outdoor settings: 1.03 m / 2.08 m) |
| Corrected APE RMSE | 0.58 m |
| Loop closures | 0 |
| Real-time factor | 0.44 (shared workstation) |
| Autoware map check | 8 PASS / 0 FAIL |

**Render:**

```bash
python3 tools/readme_media/render_lidar_demo.py --mode slam --overview \
  --bag outdoor_hard_02a_scaled --estimate run_02a/traj_corrected.tum \
  --out frames/x.gif --frames 300 --zcut 4.0 --title '...' --caption '...'
ffmpeg -framerate 15 -i frames/frame_%04d.png \
  -vf "split[a][b];[a]palettegen=max_colors=128:stats_mode=diff[p];[b][p]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle" \
  slam_koide_outdoor_hard_02a.gif
```

- Each scan is placed at the corrected SLAM pose of its timestamp and added to a 0.25 m voxel map. Points are coloured by the time they were mapped, and the current scan is drawn in magenta.
- Points more than 4 m above the sensor at insertion time are hidden, so canopy does not cover the ground.
- The ground truth is used only for the metrics above. It is not drawn.

## Stairs and a metro tunnel (GEODE)

Files: `ros/lidarslam/images/slam_geode_stairs_beta.gif` and `ros/lidarslam/images/slam_geode_tunnel4_beta.gif`.

**Data:** [GEODE](https://github.com/PengYu-Team/GEODE_dataset) (Chen et al., "Heterogeneous LiDAR Dataset for Benchmarking Robust Localization in Diverse Degenerate Scenarios", IJRR 2025, [arXiv:2409.04961](https://arxiv.org/abs/2409.04961)), device β: Ouster OS1-64 and Xsens MTi-30. The dataset pages state no licence.
- `stairs_beta`: handheld, 331 s, 300 m. The walk goes down one stairwell (21 m), along the lower level and up a second stairwell.
- Metro Tunneling `tunnel4_beta`: UGV, 232 s, 208 m.

**Run:** the RKO-LIO frontend alone, as in the [GEODE note](research/geode-hard-evaluation-2026-10.md#reproduction):

```bash
python3 scripts/convert_geode_bag.py stairs_beta/stairs_beta.bag stairs_beta/ros2
python3 -c "import sys, yaml; print(yaml.safe_dump({'/**': {'ros__parameters': yaml.safe_load(open(sys.argv[1]))}}))" \
  configs/geode/rko_lio_beta_v18.yaml > beta_v18.ros.yaml
ros2 run rko_lio offline_node --ros-args --params-file beta_v18.ros.yaml \
  -p bag_path:=stairs_beta/ros2 -p imu_topic:=/imu/data -p lidar_topic:=/ouster/points \
  -p base_frame:=base_link -p dump_results:=true -p results_dir:=run_stairs -p run_name:=stairs_beta
```

- `tunnel4_beta` uses `configs/geode/rko_lio_beta_ugv_v19.yaml`. Its trajectory is the run from [the sealed half](research/geode-hard-evaluation-2026-10.md#the-sealed-half-results-2026-10-15), not a new run.
- RKO-LIO was built from the pinned `80f3c1c`.
- `offline_node` does not exit at the end of the bag. Stop it with SIGINT once its CPU time stops moving.

**Result** (`scripts/score_position_only_trajectory.py`, SE(3) alignment):

| | `stairs_beta` | `tunnel4_beta` |
| --- | ---: | ---: |
| Configuration | handheld v18 | UGV v19 |
| ATE RMSE | 0.24 m | 0.38 m |
| RTE over 10 m | 1.0 % | 2.0 % |
| Held out | no: v18 was developed on this sequence | yes |
| Rivals (ATE) | BIEVR-LIO 0.23 m, FAST-LIO2 0.35 m, Point-LIO 0.29 m | BIEVR-LIO, FAST-LIO2 and Point-LIO 0.38 m, COIN-LIO 1.62 m |

**Render:**

```bash
EXT="-0.006892256666756416 -0.002318844449334277 -0.025993963174297075 0.9996356504431766 -0.027172 -0.034873 0.062643"
python3 tools/readme_media/render_lidar_demo.py --mode slam --overview \
  --bag stairs_beta/ros2 --topic /ouster/points --estimate run_stairs/stairs_beta_0/stairs_beta_tum_0.txt \
  --lidar-to-base $EXT --scan-stride 8 --out stairs/x.gif --frames 300 --width 640 --height 360 \
  --zcut 1.0 --title '...' --caption '...'
python3 tools/readme_media/render_lidar_demo.py --mode slam \
  --bag Tunneling_tunnel4_beta/ros2 --topic /ouster/points \
  --estimate run_tunnel4/Tunneling_tunnel4_beta_0/Tunneling_tunnel4_beta_tum_0.txt \
  --lidar-to-base $EXT --scan-stride 8 --out tunnel/x.gif --frames 300 --width 640 --height 360 \
  --zcut 0.8 --chase-dist 22 --chase-height 15 --title '...' --caption '...'
ffmpeg -framerate 15 -i stairs/frame_%04d.png \
  -vf "select='not(mod(n\,2))',setpts=N/(10*TB),split[a][b];[a]palettegen=max_colors=64:stats_mode=diff[p];[b][p]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle" \
  -r 10 slam_geode_stairs_beta.gif
```

- The tunnel GIF is encoded the same way with `max_colors=128`. Every second frame is kept at 10 fps, which keeps the stairs GIF near the size of the one above.
- The poses are odometry only: no loop closure or graph optimization.
- The estimate is the pose of the base frame (the IMU), so each scan is placed through the LiDAR-to-base extrinsic of the configuration (`--lidar-to-base`, in the order of `extrinsic_lidar2base_quat_xyzw_xyz`).
- The current scan is drawn with every eighth point (`--scan-stride 8`). Drawn in full, the OS1-64's scan hides the map.
- Points more than 1.0 m (stairs) or 0.8 m (tunnel) above the sensor at insertion time are hidden, so ceilings do not cover the walk.
- The ground truth is used only for the metrics above. It is not drawn.

## Three walks joined into one map (`docs/assets/images/multisession_oxford_new_college.gif`)

**Data:** [Oxford Spires](https://huggingface.co/datasets/ori-drs/oxford_spires_dataset) (CC BY-NC-SA 4.0), sequences `2024-07-09-new-college-03`, `-04` and `-01`.
- Handheld rig: Hesai LiDAR (`/hesai/pandar`) and Alphasense IMU.
- Only the LiDAR clouds and the IMU file were fetched. No ground truth was fetched or used.
- The GIF is made from the dataset, so it carries the dataset's licence (CC BY-NC-SA 4.0), not the repository's BSD-2.

**Run:** each walk alone, then the join. These are bench scripts with the development machine's paths (`/home/user/...`):

```bash
for s in 03 04 01; do
  WORKERS=12 DROP_BAG=1 bash bench_report/scripts/p3_spires_session.sh 2024-07-09-new-college-$s nc$s
done
cd /home/user/bench/spires_ms
bash /home/user/lidar_slam_ros2/bench_report/scripts/p3_spires_join.sh join_nc03_nc04_nc01 nc03 nc04 nc01
```

- `p3_spires_session.sh` converts the sequence to a ROS 2 bag (`bench_report/scripts/oxford_to_ros2.py`). It then runs the RKO-LIO frontend with the Phase 1 configuration and records its odometry and deskewed scans (thinned to 0.1 m) as the backend input. Last, it runs `graph_slam_offline_runner` with `ros/lidarslam/param/lidarslam_mid360_rko_graph_walking.yaml`.
- `p3_spires_join.sh` runs [`graph_slam_multisession_join`](architecture/multisession-join.md) with the same parameter file. Walk 03 is the reference, and each walk joins the map built so far. The tool is given nothing about where the walks start relative to each other.

**Result** (`bench_report/data/oxford/multisession_gif_2026-10-31/new_college_join_report.yaml`):

| | 03 | 04 | 01 |
| --- | ---: | ---: | ---: |
| Length (odometry) | 799 m | 368 m | 221 m |
| Submaps | 512 | 236 | 142 |
| Joined | reference | first try, to 03 at 87 places | first try, to 03 and 04 at 123 places |
| Route within 5 m of another walk | 43 % | 82 % | 100 % |

- No set was ambiguous and no walk joined itself. Either one would have made the tool refuse the join.
- Walk 01 follows routes that 03 and 04 also walk. 04 adds about 70 m of route that the other walks do not cover.
- New College 02 was tried first. Only 22 of its 474 candidate matches with 03 and 04 were accepted, too few for a set, so it was not joined. Other sites are in report 38.10.

**Render:**

```bash
python3 bench_report/scripts/p3_multisession_glow_gif.py join_nc03_nc04_nc01/join \
  "Three separate walks through New College, Oxford" nc_glow_en3 \
  "New College 03=nc03" "New College 04=nc04" "New College 01=nc01"
```

- Points are every fifth deskewed scan of each walk's backend input, from 1.1 m below to 16 m above the sensor, thinned to 0.2 m. Each walk has its own colour.
- Each walk is first drawn in its own odometry frame, painted along its route. The walks are set apart only for display.
- The walks then move onto the map in the order the tool joined them. The lines show the matched places. At the end, the joined map is shown in 3-D.
- The GIF is 720 px, 15 fps and 128 colours (4.4 MB). The script also writes a 960×540 MP4.
- The captions are in English (`GIF_LANG=ja` gives Japanese).

## One map kept for a year (`docs/assets/images/lifelong_nclt.gif`)

**Data:** [NCLT](https://robots.engin.umich.edu/nclt/) (Michigan North Campus Long-Term dataset, ODbL 1.0). Velodyne HDL-32E and the MS25 IMU, converted window by window with `scripts/convert_nclt_session.py`.

- 19 sessions from 2012-01-15 to 2012-12-01, each the pass of one 150 m square of the campus ±10 s (the windows of the long-term NCLT checks in [the long-term plan](roadmap/long-term-mapping-2026-11.md)).
- The store starts from 2012-01-15. Every later session runs, in date order, as
  `python -m lidarslam live BAG --store STORE --relocalize-anywhere --detect-changes` (in line, not `--realtime`)
  with `rko_lio_nclt.yaml` and `lidarslam_mid360_rko_graph_walking.yaml`
  (`bench_report/data/long_term_2026-11/lifelong/lifelong_chain.sh`).
- Every session relocalized without an initial pose (`chain.jsonl`: 3.4–159.6 s of data). 2012-05-11 took 92.8 s against the first map alone and 4.5 s against the store after eight sessions.
- A twentieth session (2013-02-23) was committed, but rewriting the merged export then ran out of memory, so the GIF stops at 2012-12-01. `live` has since released the session's copy of the store before the export, and that session now commits (see the long-term plan, "Memory of a long-lived store").

**Render:** `render_lifelong_gif.py ROOT OUT.gif --wide --dpi 70 --frames-per-session 8 --fps 10`.

- Top down in the store frame. The grey map is the store's merged export after each session, as point density in 0.4 m cells from 1 m below to 6 m above the store origin.
- Each session's path is drawn in its season's colour, placed by the transform it committed. Cells it added light up in that colour; cells change detection removed light up in red.
- The bars are the seconds to relocalize, on a log scale. The GIF is 672×378, 10 fps (4.2 MB).

## Pose uncertainty while mapping (`ros/lidarslam/images/pose_uncertainty_mid360_drive.gif`)

**Data:** [Driving SLAM Test with Livox MID360](https://zenodo.org/records/14841855) (Koide, CC BY 4.0), `rosbag2_2024_04_16-14_17_01` (277 s, the Docker first-map demo bag), `/livox/lidar` and `/livox/imu`.

**Run** (the `rko_lio_graph_mid360_preset` inputs, ROS-free core engine; `uncertainty.yaml` is `ros/lidarslam/param/lidarslam_mid360_rko_graph.yaml` plus `pose_uncertainty_output: true` and `pose_uncertainty_timeline: true`):

```bash
python3 scripts/run_rko_lio_graph_core.py --bag rosbag2_2024_04_16-14_17_01 \
  --lidar-topic /livox/lidar --imu-topic /livox/imu \
  --lidarslam-param uncertainty.yaml --rko-param ros/lidarslam/param/rko_lio_mid360.yaml \
  --output-dir run --generate-lanelet2 false
```

- Built from `5e56c03` plus the renderer's PCD and frame-selection changes in the commit that adds this GIF.
- 2771 scan pairs, 637 submaps, 1076.8 m, 636 graph states in the timeline (140 s for the whole run on 4 cores).
- Two runs gave byte-identical `pose_uncertainty_timeline.csv`, `pose_uncertainty_timeline_loops.csv`, `pose_uncertainty.csv`, trajectories and `loop_edges.csv`.
- A run with the two parameters off wrote the other 379 files (map tiles, `map.pcd`, trajectories, `pose_graph.g2o`, ...) byte-identical; only `core_params.json`, which records the parameters, differs.

**Result** (sigmas in the units of the edge information weights, not metres):

| | Value |
| --- | --- |
| Newest submap σ before the first loop closure (submap 585, 224 s) | 74.2 |
| Newest submap σ after it | 1.39 |
| Largest σ of any submap, before / after the first closure | 74.4 / 59.9 |
| Largest σ after the last loop edge change (end of run) | 34.2 |

The car drives one block and returns to its start; the loop search keeps the newest edge of the
revisit (15-584, 15-589, 14-594, 10-599, 6-604), so the plot marks five new loop edges and the
final graph has one (6-604). Before the closure the newest σ dips without any loop (74 to 65 and
back) where the car turns: heading and position errors are correlated, and a turn makes them
partly cancel.

**Render:**

```bash
python3 tools/readme_media/render_pose_uncertainty.py \
  --timeline run/pose_uncertainty_timeline.csv --map run/map.pcd --map-max-points 120000 \
  --out pose_uncertainty_mid360_drive.gif \
  --title 'Pose uncertainty while mapping: Livox MID-360, 1.1 km drive' \
  --caption 'Each submap coloured by its marginal translation σ in the pose graph so far; grey: final map'
```

- 157 of the 636 states (evenly spaced, plus every loop closure and the state before it), 960×540, 1.6 MB; the same timeline gives the same GIF bytes.
- Left: the submaps of each state as estimated then, coloured by σ (one-hue scale, the same in every frame); the grey map is the final one, so it does not move with the estimate. Right: the newest submap's σ, dashed lines at new loop edges.

## KITTI street as a 3DGS driving simulator (`ros/lidarslam/images/kitti_3dgs_drive_sim.gif`)

**Data:** [KITTI raw](https://www.cvlibs.net/datasets/kitti/raw_data.php) drive `2011_09_30_drive_0018` (CC BY-NC-SA 3.0, non-commercial), Velodyne HDL-64 + OXTS IMU + left colour camera, about 2.2 km.

**How:**
- This SLAM (RKO-LIO + `graph_based_slam`) maps the drive from LiDAR and IMU only. KITTI's GPS/INS ground truth is not used anywhere in the pipeline.
- The optimized trajectory, through the KITTI camera calibration, poses the camera images (`scripts/export_kitti_colmap.py`). Seven overlapping 3D Gaussian Splatting segments are trained from them.
- [RobotNativeEngine](https://github.com/rsasaki0109/RobotNativeEngine) examples 160-162 drive a car through the splats (`tools/rne_kitti_splat_drive` here, `docs/KITTI_SPLAT_DRIVE.md` there). Cars cut from the splat and a CG ego car (CarConcept glTF sample, CC BY 4.0) are movable splat actors.
- The minimap is this SLAM's LiDAR map.

**Result:** in the closed loop the car steers on visual localization of its own rendered camera and finishes the whole drive: 580 / 633 visual fixes, position error mean 0.25 m / max 2.54 m, cross-track max 0.84 m. With wheel odometry alone the error reaches 389 m.

## 3DGS from LiDAR SLAM poses vs SfM poses (`ros/lidarslam/images/slam_vs_sfm_3dgs.gif`)

**Data:** the same KITTI 0018 drive as above.
- Segment a: 199 left colour images (frames 2-398, every 2nd, 613 x 185), about 291 m.
- Both arms use the same images and the same intrinsics.

**Arms:**
- **SLAM:** poses from this SLAM's trajectory (`scripts/export_kitti_colmap.py`). The initial points are LiDAR map points.
- **SfM:** COLMAP through pycolmap 4.2.1 on the same images. SIFT, sequential matching (overlap 10), incremental mapping, intrinsics fixed. The initial points are SfM's sparse points.
- Both arms are trained with visloc-rs `gsplat_train --steps 7000 --max-gaussians 600000`. Every 8th image is held out, 25 views in all, and each arm renders those views from its own poses.

The comparison plan and its decision rule (a held-out PSNR difference within 0.5 dB counts as the same image quality) were written before the runs. The `--max-gaussians` cap was added to both arms after the first run hit the CPU renderer's 128 MiB buffer limit, and before any final result was seen.

**Result (one segment, one run each):**

| | LiDAR SLAM poses | SfM poses |
| --- | --- | --- |
| held-out PSNR / SSIM (25 views) | 19.16 dB / 0.677 | 18.78 dB / 0.667 |
| images registered | 199 / 199 | 199 / 199 |
| scale | metres | unknown (x19.3 to metres) |
| gravity | aligned | arbitrary |
| path vs SLAM after the best Sim(3) fit | reference | 4.2 m RMSE, up to 16.9 m; rotation up to 36 deg |
| time to get poses | none extra | 55 s |

The image quality is the same by the plan's rule. The difference is the world frame: a simulator or a robot needs metres and gravity, and SfM gives neither. The follow-up below shows that this held-out PSNR cannot see pose errors at all, and that one IMU/GNSS scale afterwards does not fix SfM.

The GIF stops at frame 316, because a delivery truck's brand logo fills the later frames. The numbers above are over the whole segment.

## Pose sources vs GPS/INS (follow-up)

The comparison above measured SfM against the SLAM path and scored each splat at its own poses. This follow-up adds KITTI's OXTS GPS/INS as the reference, a visual-inertial arm, and a second score for each splat: the held-out views rendered **at the GPS/INS pose**. That is what a robot localizing in the splat, or a simulator rendering where the car really is, gets.

**Data:** the same segment a (199 images, 290 m, one 90° right turn).

**Arms** (scripts and commands: [`tools/gaussian_splatting/pose_source_study`](https://github.com/rsasaki0109/lidar_slam/tree/develop/tools/gaussian_splatting/pose_source_study)):

| Arm | Poses from | Initial points |
| --- | --- | --- |
| GPS/INS | OXTS, the reference itself | LiDAR scans placed with these poses |
| LiDAR + IMU | this SLAM's odometry only (pip `lidarslam`, RKO-LIO, no loop closure) | LiDAR scans placed with these poses |
| stereo + IMU | visloc-rs VI-SLAM (Basalt port, online mapper), grey stereo + OXTS IMU | LiDAR scans placed with these poses |
| SfM | COLMAP 4.2.1 as above, sequential overlap 10 (as above) or 20 | SfM sparse points |

- All arms are trained with visloc-rs `gsplat_train --steps 7000 --max-gaussians 600000` on the CPU (lavapipe).
- The same 25 views are held out.
- One Sim(3) is fitted on the 174 training camera centres. It maps the GPS/INS poses of the held-out views into each splat's frame.
- Depth is the rendered depth times that scale, compared with the frame's own Velodyne scan, which was not used for that view.

**Trajectories** (all 199 frames, after the best Sim(3) onto GPS/INS):

| | LiDAR + IMU | stereo + IMU | SfM overlap 20 | SfM overlap 10 |
| --- | ---: | ---: | ---: | ---: |
| scale | 0.994 | 0.990 | 19.4 | 17.8 |
| position RMSE / max | 0.23 / 0.42 m | 0.28 / 1.38 m | 1.83 / 5.75 m | 23.1 / 47.8 m |
| rotation max | 1.1° | 1.1° | 11.3° | 18.0° |
| time to get poses | 27 s | 39 s | 91 s | 117 s |

- SfM is not stable from one setting to the next. Overlaps 5, 10 and 40 all give 23-24 m RMSE, and overlap 20 gives 1.8 m. All of them register 199/199 images.
- Locally SfM is accurate: on 6-frame chunks its RMSE is 0.06-0.14 m. Its scale, however, jumps by ×1.8 at the 90° right turn, where the car slows to 3-4 m/s and the views have little parallax (figure, right). One global scale, as from an IMU or GNSS applied afterwards, cannot fix two scales.
- With the IMU inside the estimator (VI-SLAM) the camera arm is as good as LiDAR + IMU.

<p align="center"><img src="assets/images/pose_sources_trajectories_kitti0018.png" alt="Left: the trajectories of LiDAR + IMU, stereo + IMU and two camera-only SfM runs over GPS/INS after the best similarity; only the SfM run with overlap 10 bends away. Right: SfM's local scale over the distance driven, jumping at the 90-degree turn" width="98%"></p>

**Splats** (25 held-out views):

| Arm | PSNR at its own poses | PSNR at the GPS/INS poses | depth within 5% of LiDAR (own poses) |
| --- | ---: | ---: | ---: |
| GPS/INS | 18.87 dB | 18.87 dB | 43% |
| LiDAR + IMU | 19.47 dB | **15.06 dB** | 48% |
| stereo + IMU | 19.50 dB | **14.80 dB** | 49% |
| SfM overlap 20 | 19.10 dB | **11.36 dB** | 25% |
| SfM overlap 10 | 19.03 dB | **8.40 dB** | 7% |
| SfM overlap 20, GPS/INS scale afterwards, LiDAR initial points | 19.73 dB | **11.38 dB** | 42% |
| SfM overlap 10, GPS/INS scale afterwards, LiDAR initial points | 17.32 dB | **8.31 dB** | 9% |

- The last two rows scale the SfM poses by the global GPS/INS scale, as an IMU or GNSS applied after SfM would. LiDAR scans placed with those poses are the initial points. This removes the initial points as an explanation: at the GPS/INS poses the scores are the same as with SfM's own points. Where the SfM scale jumps (overlap 10), the scans do not line up, and even the usual PSNR drops to 17.3 dB.
- **The usual held-out PSNR does not measure the poses.** All arms score about 19 dB, and the reference poses score lowest. The trainer fits the scene to each arm's poses, errors and all.
- **At the GPS/INS poses every arm loses.** A 0.23 m trajectory already costs 4.4 dB. Part of each drop is the error of OXTS itself, so it is an upper bound on what the arm's own error costs.
- For a simulator or a robot, score a splat at independent reference poses. visloc-rs `gsplat_eval --ref-data` does this (visloc-rs `docs/splat_reference_poses.md`).
- Caveats:
  - This is one segment with one run per arm.
  - No arm's poses are refined during training. A trainer with pose optimization may close part of the gap.
  - The LiDAR arm is odometry without loop closure, and its gravity is 1.8° off.

<p align="center"><img src="assets/images/pose_sources_renders_kitti0018.jpg" alt="One held-out view: the photo, the GPS/INS-trained splat, and the LiDAR + IMU and SfM splats rendered at their own pose and at the GPS/INS pose; the SfM render at the GPS/INS pose is a blur" width="98%"></p>

