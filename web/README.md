# Browser demo (WebAssembly)

The docs page [Try It in Your Browser](../docs/browser-demo.md) runs RKO-LIO odometry and the
graph_based_slam backend (loop closure, pose-graph optimization) in the browser. This directory
holds what it is built from:

| File | Purpose |
| --- | --- |
| `slam_web.cpp` | `rko_lio::driver::OfflineDriver` behind a small C API for the page; built natively, `main()` replays a clip and writes a TUM trajectory |
| `tbb_shim/tbb/` | stand-in for the oneTBB headers RKO-LIO uses; splitting follows oneTBB, so deterministic sums keep their order. Serial, or with `build_wasm.sh --threads` the top of each split tree runs on `threads/web_parallel.h` (`tbb_shim/tbb/threads.h`) and the pieces are combined in the same order |
| `build_wasm.sh` | builds the odometry module with Emscripten (`--target web` for the page, `--target node` for the check below) |
| `slam_backend_web.cpp` | `graphslam::GraphSlamApplication` behind a small C API: a submap every 1.5 m of odometry, loop search per submap, pose-graph optimization when a loop edge is added; the page's loop edits (reject a loop edge, register and add one between two submaps) |
| `omp_shim/omp.h` | serial stand-in for OpenMP (NDT-OMP, small_gicp) |
| `wasm_config/` | the generated `g2o/config.h` and `pcl/pcl_config.h` for the WebAssembly build (static, no OpenGL, PCL from headers with `PCL_NO_PRECOMPILE`) |
| `build_wasm_backend.sh` | builds the backend module (`slam_backend.js/.wasm`, or `slam_backend_node.js`) from the repository, g2o, PCL's headers and lz4; `--threads` builds the multi-threaded one (`slam_backend_mt.*`) |
| `threads/web_parallel.h`, `patches/ndt_omp_threads.patch` | the multi-threaded build's thread pool, and the patch (applied to a copy of NDT-OMP at build time) that runs NDT's per-point loop on it instead of OpenMP, in a fixed number of chunks summed in order |
| `slam_pipeline_main.cpp` | native replay through both modules' C APIs; writes `demo_backend_reference.tum` |
| `make_loop_clip.sh` | downloads the recording (cached) and writes the 4-minute loop clip the docs build serves |
| `rosbag2_reader_check.js` | reads a rosbag2 (`.zip`, `.db3`, `.mcap` or directory) with the page's reader and doctor in Node.js |
| `make_test_bag.py` | writes small sqlite3, MCAP, zipped and no-point-time test bags from the demo clip for that check, and (`--gnss-reference`) a bag with a synthetic NavSatFix |
| `map_export_check.mjs`, `map_export_verify.py` | write map files with the page's encoders and read them back with numpy and laspy |
| `autoware_tiles_check.cpp` | graph_based_slam's tiling (`map_saver.hpp`) of a cloud, to compare with the page's Autoware map |
| `georef_check.mjs`, `georef_verify.py` | GNSS placement of the map (`docs/demo/georef.js`) on the GNSS test bag; map_projector_info.yaml against `map_saver.hpp`, lanelet2 against `simple_lanelet2_generator.py`'s validation |
| `map_quality_web.cpp`, `map_quality_check.js` | the map-quality metrics (`map_quality_metrics.hpp`) in the backend module; the check compares its report with the native build of the same file (`-DMAP_QUALITY_WEB_MAIN`) |
| `osm_tiles_check.mjs` | the OpenStreetMap tiles under a georeferenced map (`docs/demo/osm_tiles.js`) cover it, within budget, edge to edge |
| `bag_formats_check.js` | every test bag format (MCAP, Livox CustomMsg, ROS 1 .bag with bzip2 / LZ4 chunks and with livox_ros_driver CustomMsg) decodes to the same points, times, IMU samples and headers as the SQLite one |
| `run_diagnostics_check.js` | the run report (`docs/demo/run_diagnostics.js`) on the WebAssembly odometry: the corridor and gap of `test_trouble` are found, healthy bags and the demo clip report nothing |
| `velodyne_web.cpp`, `velodyne_check.js`, `make_velodyne_calibrations.py` | Velodyne packets (VelodyneScan) decoded in the odometry module by lidarslam_core's vendored velodyne_pointcloud; the check compares the WebAssembly clouds with the native build and maps `test_velodyne` against the reference trajectory; the calibrations JSON is generated from the YAML files |
| `make_map_files.py`, `map_import_check.mjs` | saved maps the page opens (`docs/demo/map_import.js`): PCD ascii / binary / binary_compressed (LZF), PLY ascii / binary LE / BE, LAS 1.2 / 1.4, TUM, an Autoware map zip, and the page's own exports, read back exactly |
| `sim_check.js` | the interactive 2D SLAM simulator (`docs/sim/sim_core.js`) on every world, headless: SLAM error far below the odometry's, no loop edge off the ground truth, and the pose-graph optimizer on a square |
| `ouster_check.js` | an Ouster bag maps with the extrinsics read from its `/ouster/metadata` (and fails without them) |
| `guide_check.py` | every recording-guide section the app links to exists in both `docs/recording-guide*.md` |
| `voxel_thin_check.mjs` | the map's point budget (`docs/demo/voxel_thin.js`): the voxel set against a JS `Set`, one point per voxel within a block of frames and the revisit in the next block, a saved map thinned until it fits |
| `report_pdf_check.mjs` | the report as PDF (`docs/demo/report_pdf.js`): layout in both languages (word / character wrapping, no line starting with 、。）, pages numbered, inside the margins), the OpenStreetMap link annotation, a valid PDF xref |
| `report_check.mjs` | the shareable result report (`docs/demo/report.js`): all sections in both languages, bag text escaped, data-URL images only, no scripts |
| `sensor_presets_check.js` | the sensor presets equal their `ros/lidarslam/param/rko_lio_*.yaml` files; the sensor guess |
| `gcp_check.mjs` | ground control points (`docs/demo/gcp.js`): CSV reading (X north or east), the fit (a turn, a move and a height shift) of a map moved hundreds of kilometres back to the millimetre, picking noise and a wrong pick in the residuals, the residual report; PCD / PLY in 64-bit floats and LAS keeping the millimetres in large coordinates |
| `poles_check.mjs` | poles and trees (`docs/demo/poles.js`) on a made-up street: a pole, a lamp post with an arm and a tree found where they stand, as tall as they are and of the right kind; a wall, a car, a person, a hedge and a fence not; the CSV moved into the saved frame |
| `tree_structure_check.mjs` | tree and pole sizes (`docs/demo/tree_structure.js`) on made-up trees: the diameter at breast height of a leaning trunk seen from one side only, its lean and the way it leans, a tree's height and crown (width, area, volume), a pole's diameter; no diameter for a trunk seen over too little of its round; the CSV columns |
| `floors_check.mjs` | storeys (`docs/demo/floors.js`) of a made-up two-storey building beside a sloping street with a tree: two floors at their heights (not the street, the tree's shade, a table or a slab's underside); each storey's plan holds its own inner wall; all of them in one SVG, a DXF layer each and an IFC storey each; its rooms (`docs/demo/rooms.js`) parted by the inner wall through a door, at their areas, in the SVG, DXF, CSV and IFC (`IfcSpace`); its door and window (`docs/demo/openings.js`) on the plan and in the IFC (an `IfcOpeningElement` voiding the wall, an `IfcDoor` / `IfcWindow`); one storey gives no choice |
| `design_check.mjs` | a design's IFC (`docs/demo/ifc_read.js`) and the map against it (`docs/demo/design_diff.js`): STEP strings and escapes; this demo's own IFC and a hand-written one in millimetres (a mapped item, a faceted brep with a hole, a triangulated face set, a wall cut by a half space and one only within a bounded half space's bound) at their place and size; on a made-up L-shaped building, a wall 3 cm off listed first, a cupboard not part of the design, the map aligned back from 128°; the CSV and coloured PLY |
| `project_check.mjs` | the project zip (`docs/demo/project.js`): the map, a second map, the trajectory and the page's state read back exactly; other zips not taken for a project; a newer project refused |
| `i18n_check.mjs` | every label and doctor finding of the page has English and Japanese text (`docs/demo/i18n.js`) |
| `scan_merge_check.mjs` | fast LiDAR scans joined for the odometry (`docs/demo/scan_merge.js`): 50 Hz Livox clouds 5 at a time and 100 Hz 10 at a time, their points' times moved onto the first stamp in order with none lost; 10 and 20 Hz sweeps, float time fields and clouds after a gap pass as they are or end what is held |
| `segments_check.mjs` | the map's pieces and the kinds learnt from named ones (`docs/demo/segments.js`, `docs/demo/boosting.js`) on a made-up street of 144 things of six kinds (cars, trees, poles, people, bushes, signs) of many sizes, turned every way, some seen from one side only: each thing one piece, two trees with touching crowns split by the trees found, a model learnt from half of them names the rest at least 90 % right, the same model every time and read back from JSON |
| `studio_e2e.mjs` | the page end to end in Chromium (Playwright): the demo clip mapped by the multi-threaded WebAssembly build, then each tab of step 3 used (save PCD / LAS / TUM / Autoware / report; stray points found, deleted and undone; an area measured and its volume; the quality check; wall plan SVG / DXF / IFC, a slice, terrain and contours; the map compared with a turned, moved copy with a part cut away, and merged) and every file read back; no page or console error, every label in English. `node web/studio_e2e.mjs SITE_DIR [--out DIR]`, SITE_DIR holding `docs/demo` and the `--target web` modules |

The page's own scripts under `docs/demo/`: `slam_worker.js` (the odometry module, feeding the
backend), `backend_worker.js` (the backend module, in parallel), `rosbag2_reader.js`
(zip, SQLite and MCAP readers and the CDR decoding of Imu and PointCloud2, no library; zstd MCAP
chunks load [fzstd](https://github.com/101arrowz/fzstd) from jsDelivr), `bag_doctor.js` (the checks
of `lidarslam-map doctor`), `map_export.js` (PCD, PLY, LAS 1.2 and TUM writers, the Autoware map),
`georef.js` (GNSS placement, map_projector_info.yaml, lanelet2), `sensor_presets.js` and
`ros1_bag.js` (ROS 1 .bag: index, chunks, LZ4 frame and bzip2 decoding, no library).

## Rosbag2 input, doctor and map files

```bash
pip install numpy rosbags laspy scipy lz4
python3 web/make_test_bag.py docs/demo/clip_mid360_60s.lswc2.gz /tmp/bags --gnss-reference web/demo_reference.tum
node web/rosbag2_reader_check.js /tmp/bags/test_sqlite3.zip --iterate --expect-status ready
node web/rosbag2_reader_check.js /tmp/bags/test_no_point_time --expect-status action_required
node web/map_export_check.mjs /tmp/export
g++ -std=c++17 -Iros/graph_based_slam/include web/autoware_tiles_check.cpp -o /tmp/tiles
python3 web/map_export_verify.py /tmp/export --tiles /tmp/tiles
node web/georef_check.mjs /tmp/bags/test_gnss web/demo_reference.tum /tmp/georef
python3 web/georef_verify.py /tmp/georef --tiles /tmp/tiles
node web/sensor_presets_check.js
node web/i18n_check.mjs
```

On the whole demo recording (its 517 MB zip) the reader gives the counts of its `metadata.yaml`
(2772 clouds, 55435 IMU samples) and the same decoded values as `rosbags`; converted to MCAP, the
same. The page needs `slam_add_cloud` (`slam_web.cpp`) for recorded clouds: it hands the
PointCloud2's bytes and fields to RKO-LIO's driver, which finds the per-point time field as the
ROS 2 node does. Both modules are built with `-fexceptions` so a bad parameter or cloud is reported
to the page instead of aborting it.
| `make_clip.py` | writes the page's compact LSWC2 clip from a rosbag2 |
| `replay_node.js` | replays a clip through the module in Node.js, optionally against a reference trajectory |
| `demo_reference.tum` | the native build's trajectory on `docs/demo/clip_mid360_60s.lswc2.gz` |
| `demo_backend_reference.tum` | the native build's optimized submap trajectory on the same clip |

The page itself (`docs/demo/index.html`, `slam_worker.js`, `params.json`, `backend_params.json`,
the 60 s clip) lives under `docs/demo/`. The docs workflow builds `slam_web.*`, `slam_backend.*`
and the loop clip there before MkDocs runs; they are not committed.

## Build

Emscripten (Ubuntu 24.04: `apt install emscripten`, 3.1.6) and the dependencies, gathered in one
directory by `install_wasm_toolchain.sh` (Ubuntu packages for the header-only libraries; Sophus,
g2o 20230806, lz4 1.9.4 and a sparse checkout of PCL 1.14.0 cloned at fixed tags):

```bash
web/install_wasm_toolchain.sh /tmp/wasm-include
web/build_wasm.sh --include-dir /tmp/wasm-include --out-dir docs/demo
web/build_wasm.sh --include-dir /tmp/wasm-include --out-dir docs/demo --threads  # optional
web/build_wasm_backend.sh --include-dir /tmp/wasm-include --out-dir docs/demo
web/build_wasm_backend.sh --include-dir /tmp/wasm-include --out-dir docs/demo --threads  # optional
web/make_loop_clip.sh /tmp/demo-bag   # optional: the 4-minute loop clip (517 MB download)
python3 -m http.server -d docs/demo 8000   # then open http://localhost:8000
```

## Check against the native build

```bash
web/build_wasm.sh --include-dir /tmp/wasm-include --out-dir /tmp/wasm-node --target node
node web/replay_node.js /tmp/wasm-node/slam_web_node.js docs/demo/clip_mid360_60s.lswc2.gz \
  docs/demo/params.json /tmp/wasm.tum --reference web/demo_reference.tum
```

All 599 poses match the native trajectory to the 9 printed decimals. With the backend:

```bash
web/build_wasm_backend.sh --include-dir /tmp/wasm-include --out-dir /tmp/wasm-node --target node
node web/replay_node.js /tmp/wasm-node/slam_web_node.js docs/demo/clip_mid360_60s.lswc2.gz \
  docs/demo/params.json /tmp/wasm.tum --reference web/demo_reference.tum \
  --backend /tmp/wasm-node/slam_backend_node.js --backend-params docs/demo/backend_params.json \
  --backend-out /tmp/wasm_submaps.tum --backend-reference web/demo_backend_reference.tum
```

The 106 submap poses equal the native build's. On the loop clip, `--expect-loops 1` checks that
the loop back to the start is closed (submap 7 -> 599 in the WebAssembly build) and the graph
optimized; the odometry there is not bit-identical to the native build's (glibc and Emscripten's
libm round differently; the trajectories part after about 150 s), so poses are not compared.

The multi-threaded backend (`--threads`, Emscripten pthreads) is checked the same way: built with
`--target node --threads` it writes `slam_backend_mt_node.js`, whose submaps equal the native
reference on the 60 s clip and the single-threaded module's on the loop clip. NDT's per-point loop,
most of the backend's time, runs on `threads/web_parallel.h`: 32 fixed chunks, each summed on one
thread and the chunks added in order, so the result does not depend on the number of threads. The
demo's `backend_params.json` lets loop NDT step up to 1 m per iteration (`ndt_step_size`; the
native default, 0.1 m, left 24 of the loop clip's 41 loop registrations at the 100-iteration cap):
the same loop edge and submaps (within 1 mm), and odometry plus backend on 4 threads take 18–23 s
instead of 31 s (26 s on one thread). The page loads it when it is cross-origin isolated: `docs/demo/coi-sw.js`, a service worker, adds the
COOP/COEP headers a static host cannot send (one reload on the first visit).

The odometry has a multi-threaded build too (`build_wasm.sh --threads`, `slam_web_mt.*`, or
`slam_web_mt_node.js` with `--target node`), loaded under the same condition. `tbb_shim` cuts the
top of each loop's and deterministic reduction's split tree (the one the serial shim walks) into up
to 64 pieces that run on the same pool, runs each piece as the serial shim would and combines them
in the tree's order, so its poses and points are byte for byte the single-threaded module's (the
web-demo workflow compares the two on the 60 s clip). The pool's threads spin for 100 µs before
they sleep: RKO-LIO starts a loop per ICP iteration, a fraction of a millisecond apart. On the loop
clip in Node.js with 4 threads the odometry alone takes 6.3 s instead of 10.9 s, and odometry and
backend together 26 s instead of 49 s. In headless Chromium the odometry's own time drops from
10.6 s to 8.0 s; the page's whole run hardly changes on the MID-360 clips, where reading the clip,
drawing and (with loop closure) the backend take longer than the odometry, so the gain is for
denser scans.

`--drift-yaw D` adds a heading drift of D degrees per 100 m to the odometry the backend gets. On the
loop clip at 2 the revisit is 64 m from where the drifted odometry puts it, out of the distance
search's reach; the page's place recognition (ScanContext, `use_scan_context` in
`backend_params.json`) must still close the loop (`--expect-loops 1`, checked in `docs-site.yml`).

`demo_backend_reference.tum` comes from the native build of both modules and
`slam_pipeline_main.cpp`, with the backend compiled against Ubuntu's PCL and g2o and the same
`omp_shim`:

```bash
G=ros/graph_based_slam; B="-std=c++17 -O2 -DNDEBUG -include web/omp_shim/omp.h -Iweb/omp_shim \
  -DG2O_USE_VENDORED_CERES -I$G/include -I$G/third_party/small_gicp/include \
  -Iros/lidarslam_plugin_interfaces/include -IThirdparty/ndt_omp_ros2/include \
  -I/usr/include/pcl-1.14 -I/usr/include/eigen3 -I/tmp/wasm-include"
for f in $G/src/graph_slam_application.cpp $G/src/three_d_bbs_loop_verifier.cpp \
    $G/third_party/small_gicp/src/small_gicp/registration/registration.cpp \
    Thirdparty/ndt_omp_ros2/src/pclomp/{ndt_omp,gicp_omp,voxel_grid_covariance_omp}.cpp \
    web/slam_backend_web.cpp; do g++ $B -c $f -o /tmp/b_$(basename ${f%.cpp}).o; done
# ... the odometry objects as above, with -DSLAM_WEB_NO_MAIN for slam_web.cpp, then:
g++ /tmp/*.o web/slam_pipeline_main.cpp -I/tmp/wasm-include -o /tmp/slam_pipeline -lpcl_filters \
  -lpcl_kdtree -lpcl_search -lpcl_registration -lpcl_common -lg2o_core -lg2o_types_slam3d \
  -lg2o_solver_eigen -lg2o_stuff -ltbb
/tmp/slam_pipeline /tmp/clip.lswc2 docs/demo/params.json docs/demo/backend_params.json \
  /tmp/odometry.tum web/demo_backend_reference.tum
``` `demo_reference.tum`
comes from the native build of `slam_web.cpp` (g++ with oneTBB, same Eigen and Sophus):

```bash
R=Thirdparty/rko_lio
g++ -std=c++20 -O3 -DNDEBUG -DSOPHUS_USE_BASIC_LOGGING -I$R -I/tmp/wasm-include \
  $R/rko_lio/core/{lio,bump_image_map,direct_visual_odometry,photometric_features,photometric_image,voxel_hash_map,voxel_down_sample,process_timestamps,preprocess_scan}.cpp \
  $R/rko_lio/driver/{driver_config,offline_driver,point_cloud}.cpp web/slam_web.cpp -ltbb -o /tmp/slam_web
gunzip -c docs/demo/clip_mid360_60s.lswc2.gz > /tmp/clip.lswc2
/tmp/slam_web /tmp/clip.lswc2 docs/demo/params.json web/demo_reference.tum
```

The native build with the serial `tbb_shim` instead of oneTBB writes the same file byte for byte.

## The clip

```bash
python3 web/make_clip.py <rosbag2_2024_04_16-14_17_01> docs/demo/clip_mid360_60s.lswc2.gz \
  --duration 60 --keep-every 4 \
  --meta '{"dataset": "Livox MID-360 public driving SLAM recording rosbag2_2024_04_16-14_17_01", "source": "https://zenodo.org/records/14841855", "license": "CC BY 4.0"}'
```

The bag is the public MID-360 recording `lidarslam-map demo` downloads
([Zenodo 14841855](https://zenodo.org/records/14841855), CC BY 4.0).
