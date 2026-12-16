# Try It in Your Browser

The site itself, [rsasaki0109.github.io/lidar_slam](index.html), opens on this app (on
*Your rosbag2*; `?lang=ja` for Japanese, `?source=demo` for the demo recordings); the
documentation is behind **Documentation** at the app's top right, and starts at
[home.html](home.md).

The mapping pipeline behind `lidarslam-map start` runs here as WebAssembly: RKO-LIO
odometry and the `graph_based_slam` backend, which finds loop closures and
optimizes the pose graph. Pick a recording and press **Start**: the page
downloads a clip of a public Livox MID-360 drive and builds the map on your
device, in a worker thread. Nothing is uploaded.

- **60 s drive** (7.4 MB): the first minute; no place is visited twice, so the
  backend only makes submaps.
- **4 min drive with a loop** (20 MB): the whole 1.1 km recording, which comes
  back to its start. The backend closes the loop there (green marker), the pose
  graph is optimized, and the map and trajectory move to the optimized poses.

## Your own rosbag2

Under **Your rosbag2**, choose a ROS 2 bag: its `.zip`, its folder, or its
`.db3` (SQLite) or `.mcap` file. It is read in the page (a deflated zip is
unpacked into the browser's private storage first) and never uploaded.

The page reads a rosbag2 (its `.zip`, its folder, its `.db3` or `.mcap`) or a
ROS 1 `.bag` (uncompressed, LZ4 or bzip2 chunks), with no conversion. The LiDAR
can be a `sensor_msgs/msg/PointCloud2`, the Livox driver's `CustomMsg`, or raw
Velodyne packets (`velodyne_msgs/msg/VelodyneScan`: VLP-16, VLP-32C, HDL-32E or
VLS-128, told apart by the packets, decoded as `velodyne_pointcloud` does).

1. **Doctor.** As `lidarslam-map doctor <bag>` does, the page checks the bag
   before mapping and lists what passes, what needs attention and what to do:
   a `sensor_msgs/msg/PointCloud2` with float32 x/y/z and a per-point time
   field (`t`, `timestamp`, `time`, `stamps` or `offset_time`), or the Livox
   driver's own `livox_ros_driver2/msg/CustomMsg` (read as is, no conversion), a
   `sensor_msgs/msg/Imu`, scan and IMU rates, header time order, the LiDAR and
   IMU frames, and whether the IMU reports accelerations in g. A bag that fails
   a check cannot be started; choose other topics if the bag has several.
2. **SLAM.** The same odometry and backend as the demo, on the chosen topics.
   Pick the **LiDAR model** (Livox MID-360, Ouster, Velodyne, Hesai, the NTU
   VIRAL rig, or *Other*) instead of writing parameters: each preset is the
   RKO-LIO settings of a `ros/lidarslam/param/rko_lio_*.yaml` file, and the page
   preselects it from the bag's frame ids and point fields. For an Ouster bag
   recorded with ouster-ros, the sensor's own calibration (`/ouster/metadata`)
   fills in where the LiDAR and the IMU sit, so nothing needs to be typed. Use fewer points
   per scan for speed; the parameters stay editable as JSON under *Advanced*
   (set the LiDAR/IMU extrinsics there when the two frames differ). The
   odometry and the loop-closure backend run in two workers at once, and the
   bag is read in 4 MB blocks: the whole 517 MB demo recording (a 1.4 GB
   `.db3`) maps in about 70 s on a 4-core machine.
   When the run ends, **What happened while mapping** lists what may have
   gone wrong, in plain words, each marked on the map (click to fly there):
   data gaps, position jumps, stretches where the scans could not tell how far
   the sensor moved (a long corridor, tunnel or open area: the map is shortened
   there), and scans the odometry skipped. It also says how much drift the loop
   closures corrected.
3. **Save the map.** When the run ends, download the map as **PCD**, **PLY**,
   **LAS 1.2** or an **Autoware map** (optionally voxel-filtered, 0.2 m by
   default), or the trajectory as **TUM** text. The map is the points the page
   keeps, in the optimized frame: one point per 5 cm cube among the scans of
   each few seconds (repeats of the same wall from consecutive scans are
   merged; a place seen again later is kept, so loop closure can move it). A
   long recording that would pass 3 million points is thinned again with a
   larger cube, so the map still covers the whole recording; the report gives
   the point spacing used. With a GNSS topic
   (`sensor_msgs/msg/NavSatFix`) the page fits the trajectory to the fixes and
   saves every file in the east-north-up frame of the first fix. **Show on
   OpenStreetMap** then lays the map on OpenStreetMap tiles of the area in the
   3D view. This is opt-in: the tiles are the only thing the page loads from
   another site (openstreetmap.org), and the bag itself never leaves the
   device.

**Clean up the map** (above the save buttons, once the run has ended or a saved
map is open) deletes points before saving: press **Delete points in a box**,
then drag a box on the map. Every point whose place on the screen falls in the
box is deleted, however far back it lies, so orbit first to see what should go
(a parked car, people, noise above the roof) from a side where nothing else is
behind it. **Undo** (or Ctrl+Z) puts the last deletion back; Esc or the button
again goes back to orbiting. The download, the report and the quality check use
the map as edited (a quality check made before a deletion is cleared). The
logic is in `docs/demo/map_edit.js`, checked by `node web/map_edit_check.mjs`.

**Delete moving objects** appears in the same place when the run found points
that look like things that moved (people, passing cars). The page judges each
scan, as it comes, against the 10 scans before and after it: a point is
suspect where at least 3 of those scans saw through it to something farther
away. Suspect points that are close together count only as a group of 15 or
more, so stray points on the ground or at edges stay. **Show** paints them red;
look before deleting, as the check has no labelled data behind it and is tuned
to keep static parts of the map, so it finds little. Undo works the same as for
the box. It is a port of the visibility check in
[CloudAnalyzer](https://github.com/rsasaki0109/CloudAnalyzer) (`dynamic.rs`,
MIT): `docs/demo/dynamic_points.js`, checked by
`node web/dynamic_points_check.mjs`.

The **Autoware map** is a zip with the layout `graph_based_slam` writes on
`/map_save`: `pointcloud_map/` split into 20 m tiles named by their lower-left
corner (`<x>_<y>.pcd`), `pointcloud_map/pointcloud_map_metadata.yaml`,
`map_projector_info.yaml`, `map.pcd` and `lanelet2_map.osm`, a one-lane road
along the driven path (as `scripts/simple_lanelet2_generator.py`: 3.5 m wide,
10 km/h, lanelets connected through shared nodes). With GNSS,
`map_projector_info.yaml` is `LocalCartesian` about the first fix and the map is
placed as `graph_based_slam` aligns to GNSS (a planar fit of yaw and position);
without it, a `Local` projector and the lanelets' `local_x`/`local_y`. Point
Autoware's map loader at the unzipped folder. The tiling is
the C++ one (`map_saver.hpp`), checked against it in `web-demo.yml`.

## Fixing loop closures

**Loop search settings** (under the loop closure switch, before a run) change
the backend's search for the next run, starting from `backend_params.json`:
how often a submap is made, how far the trajectory must have gone before a
place counts as a revisit, the search radius, the highest registration
fitness accepted and the largest correction. A wider search finds more loops,
and more wrong ones.

When a run with loop closure ends, **Loop closures** lists the loops the
search found (the two submaps and the registration fitness). Click one to fly
the view over it. **Delete** drops a wrong loop, one that bent or doubled the
map, and optimizes the graph again; a loop the search finds later between the
same places stays out. **Add a loop** closes one the search missed: click the
trajectory where a place was first passed, then where it was passed again.
The backend registers the two places as the loop search does (NDT, each place
with its neighbouring submaps, from where the map has them now) and, if the
registration converges, adds the loop and optimizes again; the note gives the
fitness and how far apart the two places were. Delete it the same way if the
map got worse. The map, the trajectory, the report and the downloads follow
each edit; a quality check made before it is cleared.

`node web/replay_node.js ... --expect-loops 1 --loop-edits` checks this on
the loop clip when the docs site is built: deleting the clip's loop moves the
graph (5.3 m), and adding it back between the same two submaps, from where
the map has them without it, brings every submap back to within 0.5 m
(5 cm) of the graph the search made.

## A report to share

**Save a report to share (HTML)** writes one self-contained page for someone
who was not there. It opens in any browser, with no scripts and nothing to
install, and holds:
- the map from above with the path;
- the quality check (when it was run);
- what may have gone wrong while mapping, with a close-up of each place;
- the LiDAR model and the settings used;
- the GNSS origin with a link to OpenStreetMap;
- what the Autoware export holds.

To show it on a phone, use **Save the report as PDF**: the same report as an A4
PDF, which opens in any mail, chat or file app (an `.html` attachment often
does not). The pages are drawn with the device's fonts (Japanese included) and
the OpenStreetMap link can be tapped. The HTML page also fits a phone screen.

## Lanes for Autoware

When the Autoware map format is chosen, a **Lanes** panel sets the
`lanelet2_map.osm` that goes with it: lane width, speed limit, lanelet length,
and where along the driven path the lane starts and ends (for example to leave
out a parking lot). The lane is previewed on the map as it changes. An opened
map's own lanelet2 map is kept and shown instead, unless you replace it with a
lane along its trajectory.

## Opening a saved map

Drop or choose a map instead of a bag to look at it and use the steps below on
it:
- PCD (ascii, binary or binary_compressed);
- PLY (ascii or binary);
- LAS 1.0–1.4 (LAZ is not supported);
- optionally its TUM trajectory;
- an Autoware map folder or zip (its `pointcloud_map/` tiles, and its
  `map_projector_info.yaml` and `lanelet2_map.osm`).

With a `LocalCartesian` projector, the map can be shown on OpenStreetMap and
its Autoware export keeps that origin; an opened `lanelet2_map.osm` is kept in
the export.

Large maps stay smooth to move around: while the view is dragged, zoomed or
follows the sensor, it draws an even sample of the points (every few points,
as many as the device draws at about 25 frames per second or more), and all of
them again as soon as it stops (`docs/demo/lod.js`).

## Map quality

After a run, **Check map quality** runs `graph_based_slam`'s map-quality
metrics (`map_quality_report`, the code behind
`scripts/run_map_quality_check.sh`) on the map, downsampled to 0.1 m, in the
page. It reports, in plain words:

- how thick walls and floors are (the RMS thickness of the flat patches it
  finds; 8.5 cm or less counts as sharp);
- how much of the map is flat;
- the mean map entropy;

and judges them by the `indoor_construction` profile
(`configs/map_quality_profiles/`); the badge names the profile with the
verdict ("sharp · indoor_construction"), and so does the shared report, so a
verdict read later says which thresholds it passed. Maps with too few flat surfaces, such as
vegetation, are flagged as not judgeable instead. **Colour the map by
sharpness** paints each point by the thickness of its flat patch (green sharp,
red blurred, grey not flat), which shows where the map is doubled or smeared.
`map_quality_report.yaml` downloads the report. It is byte-identical to the
native build on the same points (checked in `web-demo.yml`).

## English and Japanese

The app is in English; **日本語** (top right) switches it to Japanese, and the
choice is remembered. `?lang=ja` opens it in Japanese. The doctor explains each
finding in plain words, what it means and what to do, in either language;
the technical text (topic, field and type names) is under *Technical details*.

<iframe src="demo/index.html" title="LiDAR SLAM in your browser"
        style="width: 100%; height: 70vh; border: 1px solid rgba(127,127,127,0.3); border-radius: 8px;"
        loading="lazy"></iframe>

[Open the demo on its own page](demo/index.html).

## What runs

- The odometry is `rko_lio::driver::OfflineDriver` with the RKO-LIO core, the
  same C++ the ROS 2 node and the `lidarslam` Python package run, compiled with
  Emscripten. It is single-threaded: a serial stand-in for oneTBB
  (`web/tbb_shim`) keeps oneTBB's splitting, so deterministic sums are formed in
  the same order.
- On the clip, the WebAssembly build gives the native build's trajectory: all
  599 poses agree to the 9 printed decimals (`web/replay_node.js` checks this
  against `web/demo_reference.tum`, written by the native build).
- The backend is `GraphSlamApplication` from `graph_based_slam` (the class the
  ROS 2 node and `graph_slam_offline_runner` use), with NDT loop registration,
  PCL, and g2o's pose-graph optimizer. Where the browser allows threads (the
  page is cross-origin isolated; `coi-sw.js` sees to that on the first visit,
  with one reload) NDT's per-point loop, most of the backend's time, runs on up
  to 8 threads, summed in a fixed order so the result is the same as with one;
  elsewhere it runs single-threaded (`web/omp_shim` stands in for OpenMP). The
  speed tile shows the number of backend threads. On 4 threads the loop clip
  maps in 33 s instead of 48 s. As the offline runner does, a submap is
  made every 1.5 m of travel, each new submap runs the loop search, and the
  graph is optimized when a loop edge is added. The parameters
  (`backend_params.json`) are those of the MID-360 profile
  `ros/lidarslam/param/lidarslam_mid360_rko_graph.yaml`, plus place recognition.
- Place recognition (on by default, a switch in the loop search settings):
  besides the submaps within the search radius of where the odometry puts the
  new one, ScanContext looks up every earlier submap by its descriptor and
  registers from the descriptor's heading. A drift gate (the correction may
  be at most 15% of the distance travelled between the two) keeps descriptor
  look-alikes out, and the pose graph runs to 100 iterations so a large
  correction is applied in full. On the loop clip with a heading drift added
  to the odometry (`web/replay_node.js --drift-yaw`), the distance search no
  longer closes the loop; with place recognition the trajectory error against
  the undrifted result is 1.95 m instead of 7.63 m at 1°/100 m, and 2.48 m
  instead of 16.75 m at 2°/100 m (the revisit 64 m away). Without drift the
  same loop closes as before.
- On the 60 s clip the backend's submap trajectory equals the native build's
  (`web/demo_backend_reference.tum`). On the loop clip the WebAssembly odometry
  is not bit-identical to the native one (the math libraries round differently
  after about 150 s, 0.4 m apart at the end), so the check there is that the loop
  is closed and the graph optimized.
- The map is the deskewed scans, each moved by the correction of its submap.
  The Autoware map bundle of the full pipeline is not part of this page; use
  `pip install lidarslam` or the ROS 2 packages for it.

## The clip

`docs/demo/clip_mid360_60s.lswc2.gz` holds the first 60 s of
`rosbag2_2024_04_16-14_17_01` from the public Livox MID-360 driving recording
([Zenodo 14841855](https://zenodo.org/records/14841855), CC BY 4.0): the IMU
samples as recorded, and every fourth LiDAR point with coordinates rounded to
1 cm and point times to 2 µs. `web/make_clip.py` writes it from the bag. On
this thinned clip the odometry stays within 2 m of the raw trajectory of the
product demo (`lidarslam-map demo`, all points) over the same 60 s: 0.8 m on
average over 178 m.

The loop clip is the whole recording with every eighth point, written by
`web/make_loop_clip.sh` when the docs site is built (it is not in the
repository).

Build the modules yourself with `web/build_wasm.sh` and
`web/build_wasm_backend.sh`; see `web/README.md`.
