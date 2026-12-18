# Offline field map generation

This workflow combines calibrated LiDAR, IMU, and optional GNSS recordings before replay through the ROS-free RKO-LIO frontend and graph-based SLAM backend. Install the core using the [build instructions](../core/README.md) and the pinned submodules.

```bash
git submodule update --init --recursive
python -m pip install ./core
```

## Replay one recording session

Keep bags and site profiles under `datasets/` and generated maps under `output/`. Use one replay profile per continuous session. Paths are relative to that profile unless absolute.

```yaml
odometry_params: odometry.yaml
backend_params: graph.yaml
sources:
  - bags: [drive_01.bag, drive_02.bag]
    topics: [/lidar/points, /gnss/fix]
  - bags: [matching_imu_rosbag2]
    topics: [/imu/data]
lidar:
  stamp_reference: end
  sweep_span_seconds: [0.08, 0.12]
  min_interval_seconds: 0.07
imu:
  convention: specific_force_flu
gnss:
  min_interval_seconds: 0.16
  max_xy_variance_m2: 2.0
```

- Set the actual LiDAR and IMU topics and extrinsics in the [odometry parameters](../ros/lidarslam/param/rko_lio_mid360.yaml). Set the GNSS topic and lever arm in the [backend parameters](../ros/lidarslam/param/lidarslam_rtk_gnss.yaml).
- List adjacent splits together. If all topics share a recording, list them under the same source. Use a separate replay for each survey with a break in recording. Select each logical topic from one source.
- Supply unorganized little-endian PointCloud2 with float32 XYZ and floating-point times in seconds relative to sweep start. Set `lidar.point_time_field` for a custom field name. For sweep-end stamps, the replay subtracts the measured span. Use `nominal_sweep_seconds` to reproduce a fixed-span calibration. The example limits suit a nominal 10 Hz LiDAR and should be checked against the recording.
- Both sensors accept `clock_offset_anchors` as a list of `[epoch_seconds, additive_offset_seconds]` pairs or a JSON filename containing that list. `lidar.offset_seconds` adds a calibrated shift. An optional `lidar.exclude_box` takes lower and upper XYZ bounds in the sensor frame.
- For an IMU publishing gravity-removed body-FRD acceleration and body-FRD to world-NED orientation, use `imu.convention: linear_frd_ned` with its calibrated `imu.gravity_mps2`. Standard body-FLU specific force uses `specific_force_flu`.

Run a representative pilot, then replay the full recording in a new output directory. The result includes a PCD, Autoware tiles, trajectories, input counts, and a run summary.

```bash
python scripts/run_field_map.py datasets/field/session.yaml --out output/field_pilot --limit-seconds 110
python scripts/run_field_map.py datasets/field/session.yaml --out output/field_session
python scripts/verify_autoware_map.py output/field_session/pointcloud_map
```

Review the input counts and trajectory for coverage and jumps. Confirm GNSS yaw alignment succeeded for each session used in a site merge.

## Export measured intensity and remove isolated returns

Run the export with the same replay profile and the completed session directory.

```bash
python scripts/export_field_map.py datasets/field/session.yaml \
  --source output/field_session --out output/field_session_detail
```

The export places measured returns at the optimized submap poses and interpolates odometry to
account for motion during each sweep. It retains the intensity of the selected return in each
voxel. It skips sweeps without usable motion coverage and removes isolated points without moving
the retained geometry. The export report records usable sweep coverage, removed points, tile
counts, and intensity coverage. The pose graph and original export are separate artifacts.

## Combine surveys of the same site

Use the graph log's GNSS origin altitude for each map. The sessions must use a common vertical datum. The first supplies the output frame and has priority within overlapping voxels.

```bash
python scripts/merge_gnss_field_maps.py \
  --session output/field_visit1 121.70 \
  --session output/field_visit2 119.96 \
  --level-overlap --out output/field_merged
```

The merge converts the session clouds using the backend's local GNSS coordinate model and retains one point per voxel. It exports the combined cloud, tiles, and a receipt. For a geometry-based alignment of overlapping revisits, use the [multi-session join](../core/README.md).

With `--level-overlap`, the merge tests a vertical offset against low returns in flat overlapping
cells. It applies a correction of at most 0.5 m when held-out spatial blocks improve. Other
sessions keep their GNSS height, and the receipt records the outcome for each session.
