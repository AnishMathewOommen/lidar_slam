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

To see how scan matching, drift, loop closure and pose-graph optimization interact,
without a recording, try the [interactive 2D SLAM simulator](slam-simulator.md).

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
   A LiDAR set to scan faster than 30 times a second (a MID-360 at 50 or
   100 Hz publishes a few thousand points a scan) is joined into 0.1 s scans
   before the odometry, which is tuned for 10 Hz sweeps and drifts on short
   ones, when its points count time from their scan's stamp (`offset_time`,
   the Livox driver's, or `t`, Ouster's): the points' times are moved onto the
   first scan's stamp (`docs/demo/scan_merge.js`, checked by
   `node web/scan_merge_check.mjs`). The doctor says so. On `Office1` of the
   [Elevator-LIO dataset](https://huggingface.co/datasets/xiaofan0100/Elevator-LIO-Dataset)
   (CC BY 4.0; a MID-360 at 50 Hz, a 94 s walk through an office building's
   lift lobby), the walk came out 448 m long and the map a smear before;
   joined, 65 m and the building's walls.
   When the run ends, **What happened while mapping** lists what may have
   gone wrong, in plain words, each marked on the map (click to fly there):
   data gaps, position jumps, stretches where the scans could not tell how far
   the sensor moved (a long corridor, tunnel or open area: the map is shortened
   there), and scans the odometry skipped. It also says how much drift the loop
   closures corrected.
3. **Finish the map.** When the run ends (or a saved map is opened), this step
   has four tabs, one for each kind of work after mapping: **Clean up**
   (deleting points), **Measure** (distances, areas, volumes and the map
   quality check), **Drawings** (the wall plan, sections, ground and contours), **Compare**
   (another map of the same place) and **Save** (the files and the
   report), open first. In **Save**, download the map as **PCD**, **PLY**,
   **LAS 1.2** or an **Autoware map** (optionally voxel-filtered, 0.2 m by
   default), or the trajectory as **TUM** text. A LAS map carries each point's
   ASPRS class unless **Class the points** is off: ground (2), building (6),
   high vegetation (5), low noise (7) and unclassified (1) for the rest
   (`docs/demo/classify.js`, checked by `node web/classify_check.mjs`). Ground is within 0.2 m of a
   terrain model (0.5 m squares) made from the points above each 2 m column's
   floor, so a few reflections under the ground do not pull it down; points
   more than 0.5 m under it are noise; building points lie within 0.3 m of a
   wall of the site plan, up to its height (the lowest few decimetres of a
   wall go with the ground). High vegetation is the trees found as in **Poles
   and trees** (`classTrees` in `docs/demo/poles.js`, checked by
   `node web/poles_check.mjs`): each tree's stem and column, grown through the
   unclassified points touching them above 40 % of its height and out to half
   its height from the stem, so a wide crown is taken whole but not a fence or a
   low roof beside the trunk. Poles stay unclassified (LAS 1.2 has no class for
   them), and a hedge or a bush not found as a tree stays unclassified too. The
   classes are found in the map's own frame, so
   they are the same whatever frame the file is saved in (GNSS or ground
   control points). The map is the points the page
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

**Ground control points (GCP)**, in **Save**, place the map in a survey's
coordinates (a national grid such as the Japanese plane rectangular system or
UTM, or a site grid). **Open the points (CSV)** reads one mark per line, `name,
X, Y, Z` (or `X, Y, Z`; commas, semicolons, tabs or spaces; a header line is
skipped). **X is north, Y is east** reads X as the northing, as in the Japanese
plane rectangular system; it is on by default in Japanese. Pick each mark on the
map in turn (the next unpicked one follows; **Pick again** corrects one). With
two or more control points the map is fitted to them by least squares: a turn
about the vertical, a move and a height shift (the map is level, from the IMU,
so it is not tilted and not scaled). The note gives the RMSE across and in
height, the turn and how much the surveyed distances differ from the map's (in
ppm, not applied). Each point shows its residual, and one well off the others
stands out. **Make check** leaves a point out of the fit: its error is an
independent measure of the accuracy. If X and Y the other way round fit far
better, the note says so. **Residuals (CSV)** saves the table: surveyed and
fitted coordinates, the differences, the RMSE, the transform. The report (HTML
and PDF) gets a **Ground control points** section with the same: the fit, the
check points' RMSE, each point's ΔX/ΔY/ΔZ (X and Y as the points were given),
the points not picked, and whether the files were saved in the points'
coordinates.

While **Save in the points' coordinates** is on, every file is saved in that
frame instead of GNSS's: the map, the trajectory, the drawings, volumes and
comparisons. Large coordinates keep their millimetres: PCD and PLY switch to
64-bit floats from 10 km on, and LAS stores them exactly with its offsets. The
Autoware map stays in 32-bit floats as Autoware reads it, and a map opened in
the page is held in 32-bit floats, so open a map saved in large coordinates for
viewing, not for further measuring. The logic is in `docs/demo/gcp.js`,
checked by `node web/gcp_check.mjs` (a map turned and moved hundreds of
kilometres, brought back from five marks to the millimetre; picking noise; a
wrong pick; the files' precision).

The **Clean up** tab deletes points before saving: press **Delete points in a box**,
then drag a box on the map. Every point whose place on the screen falls in the
box is deleted, however far back it lies, so orbit first to see what should go
(a parked car, people, noise above the roof) from a side where nothing else is
behind it. **Undo** (or Ctrl+Z) puts the last deletion back; Esc or the button
again goes back to orbiting. The download, the report and the quality check use
the map as edited (a quality check made before a deletion is cleared). The
logic is in `docs/demo/map_edit.js`, checked by `node web/map_edit_check.mjs`.

**Keep only a box** does the opposite once: drag a box and every point
outside it is deleted, to save just one building or yard. **Lowest/Highest
height** start at the map's lowest and highest point; **Show only this range**
hides what lies above and below (the ceiling of a building, to see the rooms
from above, or the ground), and **Delete above and below** deletes those
points from the map. Undo puts back each of these deletions too.

**Measure** picks the point under each click (the nearest to the camera,
within 8 px; a drag still turns the view, and while the height preview is on
only the shown points count) and gives the length of the path through the
picked points, the last segment, the height from the first point to the last
and, from three points on, the area they enclose seen from above. **Remove the
last point** and **Clear** edit the path. The logic (`complementIndices`,
`selectOutsideHeight`, `pickPoint`, `measure` in `docs/demo/map_edit.js`) is
checked by `node web/map_edit_check.mjs`.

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

**Find stray points** (same tab, with a strength: light, normal or strong)
paints orange (and draws on top, larger) the points that are not part of anything: lone returns in the
air, reflections, a smear of rain or dust. Points closer than a link (1 m, or
0.7 m at strong; 2% of the distance from the driven path where that is more,
as what was far from the sensor is sparser) are joined, and a group of fewer
than 5, 10 or 20 points is stray. Sparse points far from the path, such as a
distant facade seen in a few scan lines, can count too, so look before
**Delete them**, which deletes them like a box (undo puts them back). On an
opened map shown thinned, each deleted point takes its voxel of the file with
it when the map is saved. The logic is in `docs/demo/noise_filter.js` (in a
worker), checked by `node web/noise_filter_check.mjs`.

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
search found: the two submaps, how the search found them (nearby, or by place
recognition), the registration fitness and how far the loop moves the two
submaps from where the odometry had them (in amber above 10 m: the odometry
had drifted, or the loop is wrong). Click one to fly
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
- the wall plan (rooms numbered with their areas, doors and windows), the
  rooms with their areas (each storey's total, then each room as numbered
  on the plan, at most 60), and how many doors and windows, once a wall plan
  of the map as it is was made in **Drawings** (of the storey chosen there);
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

## A plan of the walls

**Drawings** saves a 2-D plan of the map's walls: building facades
outdoors, room walls indoors. **Save as SVG** gives a drawing to look at or print: the
walls in black over the map seen from above, the driven path, the length of
each wall of 8 m or more and a scale bar. **Save as DXF** holds the same walls
as lines (layer `WALLS`, metres, each with the wall's height as its
thickness, so CAD shows the walls standing) to trace over in a CAD program.
The walls also rise on the map as see-through white panels, each as high as
the points along it go (the 98th percentile of their height above the
ground), until the map is edited (**Show the walls on the map**).

It is a sketch, not a survey. A wall is whatever stands from 1.5 m to 3.5 m
above the local ground and lines up over at least 4 m, so parked cars and
hedges (too low), tree crowns (not a line) and poles (too short) mostly drop
out, while a row of trees or a long fence can still come out as a wall. Walls
close to the plan's main direction, or square to it, are turned onto it, and
wall ends near a corner meet there. Edits, the georeferencing and the moving
objects deleted are taken into account. The logic is in
`docs/demo/site_plan.js` (it runs in a worker), checked by
`node web/site_plan_check.mjs` on a synthetic building with a tree, a car and
a pole beside it.

**IFC (BIM)** saves the same walls as an IFC4 model for BIM tools (Revit,
ArchiCAD, BlenderBIM, IFC viewers): a project in metres with a site, a
building and one storey holding an `IfcWall` per wall. Each wall is a
rectangle of its length and the **wall thickness** (0.2 m by default: a scan
sees a wall's faces, not its core) along its line, extruded up its measured
height from the ground at its foot, with its axis line. The walls are in the
saved frame; with a GNSS origin the site carries its latitude, longitude and
height. Ids come from the walls, so the same plan gives the same file. The
logic is in `docs/demo/ifc.js`, checked by `node web/ifc_check.mjs` (and
checked once with IfcOpenShell 0.9: no schema or rule issues, the geometry
where it should be).

**Storeys.** In a building of several storeys the plan of the whole would
mix the walls of every floor, so the floors are found first: level surfaces
facing up, with nothing above them for half a metre, under a level ceiling 2
to 6 m higher, over at least 25 m² (a table top is too small, a slab's
underside has the floor above it too close, the street and the ground under
a tree have no level ceiling), at least 2.2 m apart; they are looked for when
the Drawings tab opens (again after an edit). With two floors or more,
**Storey** lets you choose all the storeys or one. One storey is shown alone
on the map while the tab is open (from just under its floor to just under
its ceiling, so you can look in; the Clean up tab's height range is set aside
meanwhile),
and its plan is made from its points (from just under its floor to just under
the next), its walls looked for from 1.2 m above the floor to 0.3 m under its
ceiling in a storey lower than 3.8 m (a basement 2.2 m high has no wall 2.5 m
up); its SVG / DXF are saved as `…_storey2.svg` and so on; all of them gives the
storeys' plans side by side in one SVG, a DXF with a layer per storey
(`WALLS_1`, `WALLS_2`, …) at its floor's height, and an IFC with an
`IfcBuildingStorey` per floor (at its height) holding its own walls. A street
or one storey shows no choice. The logic is in `docs/demo/floors.js`, checked
by `node web/floors_check.mjs` on a made-up two-storey building (a different
inner wall on each floor, a table) beside a sloping street with a tree, and a
low ground floor. On the ISPRS indoor modelling benchmark's TUB2 (Zeb-Revo,
two floors joined by a staircase, 4.3 million points) it finds the floors
2.5 m apart and about 200 m of walls on each, in 2.5 s.

**Inside a building.** When the map is a building, the walls are looked for
as inside one: with two storeys or more, or one floor under a level ceiling
over at least a tenth of the map (one storey inside; a street has none), a
wall stands from 1.2 m above the floor to just under the ceiling, over at
least 2 m, and only on the floor (within 1 m of it, so a wall seen through a
window from outside drops out); a slanted wall (more than 8° off the plan's
main direction or square to it) has to run at least 4 m, as furniture and
clutter seldom do. Each floor's height is the median of the points within
a few centimetres of the level surface found. The note under the plan says
which rule was used.

Checked against the reference building models (IFC) of the ISPRS benchmark
on indoor modelling, measuring how far our walls lie from the reference
walls' bodies (sampled every 10 cm along ours) and how much of the reference
walls' axes ours cover (within half the wall's thickness plus 20 cm). The
benchmark data are for research only and are not part of this repository;
these numbers can be checked by downloading them.

| Data set | Storey | Walls | Median | Within 10 cm | Within 20 cm | Covered | Floor (ours / IFC) |
|---|---|---|---|---|---|---|---|
| TUB1 (one storey) | 1 | 21 | 0.0 cm | 86 % | 93 % | 65 % | −1.247 / −1.254 m |
| TUB2 | basement | 28 | 1.7 cm | 82 % | 95 % | 80 % | −0.830 / −0.865 m |
| TUB2 | ground | 34 | 1.7 cm | 84 % | 91 % | 90 % | 1.647 / 1.610 m |
| UoM (one storey) | 1 | 22 | 10.3 cm | 49 % | 70 % | 55 % | −0.626 / −0.618 m |

Before these rules TUB1 gave no wall at all (as a street, its walls were
under 1.5 m from the ground model), the TUB2 basement was 72 % covered with
88 % of ours within 20 cm, and UoM 40 % covered with half of ours within
20 cm. Most of UoM's misses are walls found 0.2–0.5 m beside the reference
one, parallel to it: the faces the scanner saw are not where the model
puts the wall.

**Rooms.** Inside a building the plan is also split into rooms, numbered
from the largest, each drawn in a pale colour with its number and floor
area, as a closed outline in the DXF (layer `ROOMS`, names on
`ROOMS_NAMES`; `ROOMS_1`, `ROOMS_2`, … for all the storeys), as an
`IfcSpace` in the IFC (its outline extruded from the floor to its ceiling,
with its `NetFloorArea`), and listed by **Rooms and areas (CSV)** (storey,
room, area, height, floor height, a point inside it). A room's height is
floor to ceiling over it: the median, over its 10 cm squares, of the
highest point more than 1.9 m above the floor (the storey's ceiling height
when under 30 % of its squares saw one); it is under the area on the plan.
Against the ceilings of the ISPRS reference models (their undersides over
each room) the heights of 49 rooms are 3.3 cm off at the median, 7 cm at
the 90th percentile, a lowered ceiling and the full height beside it told
apart (TUB2's ground floor: 3.05 m and 3.54 m).

**Dimensions.** Inside a building every wall from 1 m long has a dimension
line on the plan: parallel to it, 0.5 m off on the side away from the
middle of the plan (outside, for the walls round the building), with a
tick at each end and its length to the centimetre; in the DXF a line, the
ticks and the length as text on layer `DIMENSIONS` (`DIMENSIONS_1`, … per
storey). A street's plan keeps the length labels of its longer walls. The floor is where the
storey's points lie at its floor's height (on 10 cm squares, gaps under
20 cm closed, holes under furniture up to 4 m² filled, within 1 m of the
floor found); the walls cut it, and so does whatever stands between 1.0 m
and 1.9 m above the floor (a wall not found as a line, a cupboard; under a
door's head, so doorways stay open). A gap narrower than 0.9 m is taken for
a door: the floor farther than 0.45 m from any wall or edge makes the
rooms' cores, apart at doors, and each core grows back over the floor
round it, under the furniture and up to the walls' lines. A room is at
least 1.5 m². The logic is in `docs/demo/rooms.js`; `node
web/floors_check.mjs` checks that a made-up building's inner wall, with a
door in it, parts each storey into its two rooms at their areas.

**Editing the walls.** A wall the plan missed (a closed door looks like
wall, so two rooms can come out as one; a thin partition) or one it took
wrongly (a cupboard's side) can be put right by hand: in **Drawings**, with
a storey chosen (or in a building of one storey), **Add a wall** and a
click at each end on the map draws one (the clicks land on that storey's
floor; the first end is marked, a line follows the pointer with its length,
and an end snaps onto a wall's end within 0.4 m, or else the wall is turned
square to the plan's walls when within 7°); **Remove a wall** and a click on one
(within 0.7 m) takes it away, and what stood there no longer parts rooms; **Name a room** and a click in
one asks for its name (empty gives back its number), which the SVG, DXF, IFC (as the space's
name), rooms CSV and report then use: the name stays with the place clicked, so it follows the
room when walls are edited later; **Add a door** or **Add a window** and a click on a wall
(within 0.7 m) puts one in it, centred on the click (a door 0.9 m wide and 2.0 m high on the
floor, a window 1.2 m by 1.2 m on a 0.9 m sill, inside the wall's ends and under the ceiling, in
place of one already there); **Remove a door or window** and a click by one takes it away. The
doors (orange) and windows (sky blue) found and put in show on the map as outlines in their walls,
and the SVG, DXF, IFC (each an IfcOpeningElement in its wall, filled by an IfcDoor or IfcWindow)
and report follow; **Undo** takes back the last edit. After each
edit the storey's rooms, doors and windows are found again in the walls as
edited (the floors and points found before are reused, so it takes about a
second), and the SVG, DXF, IFC, rooms CSV and report follow; a click on the
map in that second is not taken (it would be judged on the plan before the
edit: a quick second click on a door removed it again, taking the next one
along). The edits last
until the map changes (a new plan is made then); a project (and the work kept
in the browser) keeps them, in the map's frame, and the plan made after
opening it has them again. `node web/floors_check.mjs`
checks that removing the made-up building's inner wall makes its ground
floor one room, its door gone, that a wall drawn elsewhere parts it
again at the right areas, that doors and windows put in by hand sit where they were clicked, at their size, in the
drawings and in the IFC, and that a room's name (Japanese and `&`, `<` in it) is written
escaped in the SVG, as `\U+` in the DXF, as `\X2\` in the IFC and quoted in the CSV.

Checked against the rooms the reference walls of the ISPRS benchmark close
in (their footprints' holes; doors close them, as the walls run over
them), counting a reference room found when one of ours overlaps it with
an intersection over union of 0.7 or more:

| Data set | Storey | Reference rooms | Ours | Found | Area error (median, found ones) |
|---|---|---|---|---|---|
| TUB1 | 1 | 9 | 10 | 5 | 9.5 % |
| TUB2 | basement | 13 | 20 | 8 | 2.9 % |
| TUB2 | ground | 9 | 12 | 7 | 5.3 % |
| UoM | 1 | 7 | 14 | 3 | 4.5 % |

The rooms missed are mostly ones whose walls were not found (two rooms
taken as one) or small rooms behind a narrow gap; ours include corridors
and open areas, which the reference walls do not close in.

**Doors and windows.** Each wall is also looked at face on: the storey's
points within 20 cm of it, on 10 cm squares along it and up from its floor
to its ceiling. A hole there, nearly rectangular, inside the wall, is an
opening: standing on the floor, 0.6–2.5 m wide and at least 1.8 m high, a
door; with a sill at least 0.3 m up and at least 0.6 m by 0.6 m, a window.
A gap of 0.4–4 m between two walls in line (a window or door taller than
the height the walls are found at parts the wall's line) is looked at the
same way. Something in front of the wall (a cupboard) fills the hole, so it
is not taken for one; a closed door looks like wall and is missed. A
window whose glass the scanner saw shows no hole either, but in an outer
wall (the storey's floor on one side of it only) what was seen through it
lies just outside: a part of the wall over a sill with points 0.3–1 m
beyond it (a light well, the sill outside, the ground) is a window too, as
large as what was seen through it (each point grown by 20 cm; against the
reference, as wide as the window within 0.2 m). On the plan a door is a gap with its
leaf and swing, a window a gap with two thin lines; the DXF has a line
across each on `DOORS` / `WINDOWS` (`DOORS_1`, … per storey) at its sill,
as high as it is; the IFC has an `IfcOpeningElement` voiding the wall,
filled by an `IfcDoor` or `IfcWindow` of its measured size (checked with
IfcOpenShell: every wall voided by its openings). The logic is in
`docs/demo/openings.js`; `node web/floors_check.mjs` finds the made-up
building's door and its two windows, one of them glazed with a light well
behind.

Against the doors and windows of the ISPRS reference models (one of ours
found when its centre is within 0.6 m of one of theirs):

| Data set | Storey | Doors: reference / ours / found | Windows: reference / ours / found |
|---|---|---|---|
| TUB1 | 1 | 24 / 12 / 9 | 7 / 5 / 5 |
| TUB2 | basement | 23 / 18 / 14 | 9 / 6 / 6 |
| TUB2 | ground | 30 / 20 / 18 | 14 / 9 / 5 |
| UoM | 1 | 14 / 3 / 2 | 0 / 0 / 0 |

Four doors in five of ours are real, and about half the doors are found.
Of the windows 16 of 30 are found, and 16 of the 20 ours are real; the
others are a piece of a real window seen obliquely, a metre off it, and
holes in an inner wall. A hole smaller than 0.6 m either way is not taken
for a window (most such were gaps between things, not windows), and an
opening seen in both faces of a thick wall (two walls under 0.6 m apart)
counts once. Windows in inner walls, and behind blinds, are
missed. A door found is 0.2 m narrower than the reference's (which
counts the frame) and its centre within 0.2 m.

## Sections

**Sections** (in **Drawings**) cut the map and save the cut as SVG or DXF:
- **Cut across** keeps the points at a height above the local ground (1.2 m
  and 0.1 m thick by default; the same ground model as the wall plan, so
  the cut follows a slope). Indoors this is the classic floor plan at
  window height; outdoors, the outline of what stands there. Changing the
  height or the thickness redraws it.
- **Draw a line**, then click two or more points on the map: the points
  within the width (0.3 m) of the vertical planes through the line are the
  section, unfolded along the line (distance along it, height), with dashed
  marks at its bends.

The cut shows on the map in cyan; **Show only the section** hides the rest
of the map. The drawings keep one point per 5 cm square: the SVG draws them
(with a scale bar, and height lines for an upright section), the DXF has a
`POINT` each on layer `SECTION` (a horizontal cut at its height, in the saved
frame when the map is georeferenced; an upright one standing in the x-z
plane). The logic is in `docs/demo/sections.js` (in the worker, which keeps
a copy of the map so a new height redraws quickly), checked by
`node web/sections_check.mjs` on a synthetic room with a table.

## Volume

**Volume** (in **Measure**) gives the volume inside the area measured around a
pile or a pit (three points or more, seen from above). The top surface is a
grid of 0.25 m squares inside the area: each takes the mean height of its
points within 0.2 m of its highest one, and squares without points are filled
from their neighbours. The base is one of:
- **The ground along the line** (default): a plane fitted to the surface along
  the area's edge, so a pile on a slope is measured on its slope;
- **Level at its lowest point**: level at the edge's lowest height;
- **Level at a height**: level at a height you give (in the map's frame; it
  starts at the last base's height).

The volume above the base is fill, below it cut, and their difference the
net. The squares show on the map, rising from the base, red above it and blue
below. Moving the measured points or changing the base measures again. **CSV**
saves the totals, the base plane and the area's corners; **SVG** the
thickness map with its legend. Both are in the saved frame when the map is
georeferenced (heights are not moved), and the CSV says which. The logic is in `docs/demo/volume.js`, checked
by `node web/volume_check.mjs` on a cone-shaped pile (78.54 m³) and pit on a
slope.

## Projects

**Save the project (.zip)** (in **Save**) keeps the work to carry on later or
hand over: one zip with the map as edited (`map.pcd`, in the map's own frame;
all the points of an opened map that was thinned to fit), the trajectory with
its orientations (`trajectory.tum`), the map opened to compare
(`compare.pcd`) and `lidarslam_project.json`. The JSON holds:
- where the map is on the globe (the GNSS fit, or an opened map's origin);
- the ground control points with their picks, check points and switches;
- the measured points and the section line;
- the tools' settings (format, voxel, LAS classes, lanes, sections, contours,
  volume base, comparison).

Open the zip like a map (**Choose file…** or drop it) and the page is as it
was: the files save in the same frame, byte for byte. The edits are saved done,
so undo starts afresh. Loops cannot be edited after reopening, as with any
opened map. The logic is in `docs/demo/project.js`, checked by
`node web/project_check.mjs`; `web/studio_e2e.mjs` saves a project with a
measured area and a comparison, opens it in a fresh page and finds both back.

**Keep the work in this browser too** (on by default) also keeps the project in
the browser's own storage (IndexedDB): once the map is done, and again once the
work has stood still for 4 seconds after a change (an edit, a measured point, a
control point, a setting). The next time the page opens, **Carry on** (on the
first screen and in step 1) opens it as the project file would; **Forget it**
deletes it. Only the last work is kept, it never leaves the device, and turning
the switch off deletes it (the choice is remembered). Browsers that keep
nothing (some private modes) say so under the switch. The logic is in
`docs/demo/autosave.js`; `web/studio_e2e.mjs` checks the last work is offered
in a fresh page.

## Poles and trees

**Poles and trees** (in **Measure**) lists the lamp and utility poles, sign
posts and trees standing in the map, tallest first, each with where it stands
(the ground at its foot), how tall it is and how thick its stem (to 0.1 m),
and its sizes (below).
Stems are found in the band 0.5–2 m above the ground (walls of the site plan
left out): a patch of points at most 0.7 m across, seen through most of the
band, with almost nothing else around it. The height follows the points up
from the stem (widening above 2 m, for a crown) until a 1 m gap; 2.5 m or
taller counts. A crown spreading every way makes a tree; a lamp's arm or a sign,
reaching out one way, leaves a pole. Each shows on the map as a line from the
ground to its top (blue poles, green trees); clicking one in the list flies the
view to it. **CSV** saves the list, in the saved frame when the map is
georeferenced. Limits: a pole in a hedge or among parked cars, or a trunk in
low branches, can be missed; posts closer than 1 m count as one; the kind is a
guess from the shape. The logic is in `docs/demo/poles.js`, checked by
`node web/poles_check.mjs` on a made-up street (a pole, a lamp post with an
arm, a tree; a wall, a car, a person, a hedge and a fence that are not).

Each one also gets its sizes, as a forester would take them (in the list and
the CSV):

- **Diameter at breast height (DBH).** A circle is fitted to the stem's points
  0.2 m thick at 1.3 m above the ground: first the circle through three points
  that most points lie near (so a twig or a sign beside the stem does not pull
  it), then a least-squares fit to those points with the stragglers left out.
  A map from a road holds only the near side of most trunks, so the diameter
  is given wherever the points reach at least a quarter of the way round, and
  the CSV says how far round they reached (`dbh_arc_deg`).
- **Lean.** The same circle every 0.25 m from 0.5 m to 2.5 m, each looked for
  close to the one below and about as thick; a line through their centres
  gives the lean and the way it leans (`lean_toward_deg`, from east or +x
  towards north). It is left out when there are fewer than four circles or
  they do not lie on a line (a trunk and a post beside it).
- **Height**: the highest of its points above the ground at its foot.
- **Crown** (trees): the tree's points (grown about the stem as for the LAS
  classes) from the lowest 0.5 m layer above 1 m that reaches 1 m beyond the
  stem (`crown_base`); seen from above, the outline's area and its width (the
  mean of its widths along its two main axes, shown in the list), and the
  volume from adding each layer's outline.

On made-up trees (`node web/tree_structure_check.mjs`) a trunk 36 cm across
leaning 4°, seen from one side only, measures 36.0 cm and 4.0° the right way; a
50 cm trunk under an egg-shaped crown 6 m wide and 94 m³ measures 50.0 cm, a
crown 6.0 m wide and 98.5 m³; a 20 cm pole 20.0 cm; a trunk seen over 60° gets
no diameter. On the demo map (the MID-360 clip from a car), 13 of the 114 found
get a diameter, 5 a lean (1.8–3.2°) and 72 a crown: the sensor seldom sees a
trunk a quarter of the way round from the road. There is no tape-measured
truth for these trees, so these numbers are not checked against one. Trees
whose crowns touch share them (all the crowns grow at once, so a shared crown
is split about halfway between the stems), and a crown seen from one side is
cut short there. The logic is in
`docs/demo/tree_structure.js`; it takes about a second for 1.5 million points.

## Objects by kind

**Objects by kind** (in **Measure**) tells the map's objects apart: cars,
trees, poles, people, bushes, signs, fences, parts of buildings, or anything
else. Nothing is built in: you name a few of each kind and the page learns
from them.

1. **Find objects** cuts the map into pieces. Ground, walls and noise (as for
   the LAS classes) are left out. The trees and poles found as in **Poles and
   trees** each become one piece, so trees whose crowns touch, or a tree over
   a parked car, are not one piece. The other points are joined into pieces
   by touching 0.3 m cubes. The map shows each piece in grey.
2. Pick a kind, press **Name by clicking**, and click objects of that kind on
   the map. Clicking one again takes its name off. Name at least two kinds,
   a few of each.
3. **Learn and name the rest** trains a model on the named pieces and lets it
   name the rest. The model is gradient-boosted decision trees: each round
   adds, for each kind, a shallow tree fitted to how far the current guesses
   are from the names, as XGBoost and LightGBM do. It reads 20 numbers about
   each piece: its height above the ground, its length and width along its
   own axis, whether its points lie along a line, on a plane or all round,
   whether that line stands up, how its points are spread up its height, and
   how full its box is.

Named pieces show in their kind's colour. Guessed ones are fainter, the more
so the less sure the model is. A wrong one can be named by hand and the model
learnt again. **CSV** saves every piece: where it stands (in the saved frame
when the map is georeferenced), its top, its points, its kind, whether that was
named by hand, and the model's chance. **Save model** saves the model as JSON;
**Open model** uses a saved model on another map, without naming anything
there.

On a made-up street (`node web/segments_check.mjs`) of 144 things of six kinds,
of many sizes, turned every way, some seen from one side only, each thing is
one piece. A model learnt from half of them names 70 of the other 71 right;
one pole is taken for a sign. On a real map, how well it does depends on how
many objects are named and how alike the kinds are. Objects that touch
something not found as a tree or pole (a car under a hedge, people in a
crowd) come out as one piece, and so do large stretches of vegetation. There
is no labelled real map here to measure this against. The logic is in
`docs/demo/segments.js` and `docs/demo/boosting.js`, both pure JavaScript and
BSD-2-Clause.

A project file (and the work kept in the browser) holds the names, each by
where its object stands, and a model opened. When the project is opened again,
the objects are found again, each name goes back on the object standing within
0.5 m of where it was, and the rest are named again by the model learnt from
them. If the map was edited, an object may have been cut differently, so a few
names may not come back; the note says how many did.

## Ground and contours

**Ground and contours** (in **Drawings**) models the bare ground and draws its
contour lines. The ground points are those within 0.3 m of the local ground
(the wall plan's ground model, so roofs and tree crowns are left out); each
0.5 m square takes their mean height, squares without any (under a building,
a parked car) are filled from their neighbours up to 5 m away, and the grid is
smoothed once. Contours come from marching squares, joined into lines; every
5th is an index contour. The interval is automatic (about 30 lines over the
relief between the 1st and 99th percentile of the ground's heights) or 0.25,
0.5, 1 or 2 m.

The contours show on the map at their height, rising from the lowest one.
**SVG** draws them over a hillshade with the index heights and a scale bar;
**DXF** has a 3-D polyline each (layers `CONTOUR` and `CONTOUR_INDEX`);
**DTM (.asc)** saves the ground grid as an ESRI ASCII grid (for QGIS and other
GIS, `-9999` where unknown). All three are in the saved frame when the map is
georeferenced. The logic is in `docs/demo/terrain.js`, checked by
`node web/terrain_check.mjs` on a synthetic slope with a hill, a building and a
tree.

## Comparing two maps

**Compare** opens another map of the same place (PCD, PLY, LAS or an Autoware
zip: an earlier survey, the site before the works) and compares it with the
map shown:
1. **Alignment**: the other map is moved onto this one, unless **Already in
   the same frame** is on. What stands at least 0.5 m above the ground (walls,
   poles, cars), seen from above on 2 m squares, is matched over 36 headings
   and every offset; the best few matches are refined by ICP on those points,
   the best of them by ICP on all the points (0.3 m voxels).
2. **Changes**: a point of this map with no point of the other within the
   threshold (0.2 m) is **removed** (red); a point of the other map with none
   of this one is **added** (green). Only where both maps saw the place: a
   point counts when the other map has points in its 1 m column and the four
   next to it, so a street driven only once is "not seen", not removed.

The note gives the counts, the share of this map the other did not see, the
alignment (turn and move) and the RMS distance of the unchanged points.
**Show only the changes** hides the rest of the map; a new threshold compares
again with the same alignment. **Coloured PLY** saves this map (grey, darker
where not seen, red removed) with the added points (green), for CloudCompare
and other viewers; **CSV** the counts and the transform that takes the other
map into this one. Both are in the saved frame when the map is georeferenced,
like the other drawings, and the CSV says which.

**Changed objects**: the changed points are gathered into objects (0.25 m
cubes, joined when they touch; fewer than 20 points or under 0.3 m across is
left out as scattered points), each boxed on the map (red removed, green
added) and listed largest first with its size, the area it covers seen from
above and its points; a click flies the view to it. **Objects CSV** saves the
list (change, centre, size, area, points), in the saved frame when the map is
georeferenced.
The logic is in `docs/demo/map_diff.js`, checked by
`node web/map_diff_check.mjs` on a synthetic site whose second visit was mapped
in its own frame, covers part of it, has a car gone and a container added
(each found as one object of its size).

**Save the merged map** (under **Merge**, once the maps are compared) saves the
two as one map, in PCD, PLY or LAS: all of this map (every point of an opened
file, with its edits) and, moved by the alignment found, the other map's points
with none of this map within the threshold: the places only the other saw and
what was added there, so the overlap is not doubled. It is in the saved frame
when the map is georeferenced, thinned by the Save tab's voxel filter; open the
file to go on working on the merged map. Checked in
`node web/map_diff_check.mjs` (the container comes in, a map merged with itself
adds nothing).

## Against the design

**Compare**, under **Against the design (IFC)**, opens the building's design as
IFC (IFC2X3 or IFC4, as most BIM tools write it) and measures the map against it:

1. **Reading the design** (`docs/demo/ifc_read.js`, in the studio worker): each
   building element's body (walls, slabs, columns, doors, windows, coverings,
   stairs, railings, ...: anything with a body but openings, spaces and the
   site, building and storeys) as triangles in metres, its placements followed
   down from the site. It reads extruded profiles (rectangles, circles,
   polylines and composite curves of line segments, with voids), faceted breps
   (faces with holes), triangulated and polygonal face sets, face-based surface
   models and mapped items. A difference with a half space (a wall cut under a
   roof) cuts the element by its plane, only within the bound of a bounded one;
   any other boolean is drawn as its first operand. Geometry it does not read is
   counted by type and left out.
2. **Alignment**, unless **Already in the design's frame** is on (the map in its
   saved frame taken as the design's). Inside a building the squares occupied
   seen from above are its whole footprint, at any heading, so the map-to-map
   search above does not hold there; the walls do. In each cloud (the map, and
   points every 0.1 m over the design's surfaces) the 0.1 m columns spanning at
   least 0.8 m of height are its walls; their main direction (the turn, within
   90°, at which their projections on two square axes are sharpest) leaves four
   headings; for each, the walls' projections on the design's axes, and the
   heights of all the points, give the offsets; the candidates whose walls
   overlap the design's best are refined by ICP, and the one most points agree
   with is refined on the full map.
3. **Distances**: each point's distance to the nearest surface of the design
   (unsigned), through a 0.5 m grid of the triangles. A point farther than
   0.5 m from every surface is not part of the design (furniture, people,
   what stands outside) and grey; the rest is green within the tolerance
   (5 cm), yellow to red up to three times it.

The note gives the share of the map near the design, the share of that within
the tolerance, the median and 90th percentile distance, and the alignment. The
elements farthest from the design (the median distance of the points nearest
each) are listed; a click flies the view to one. **Show the design** draws it
faintly over the map. A new tolerance recolours and recounts without measuring
again. **CSV** saves the totals and a row per element (GUID, type, name,
storey, points, median and 90th percentile in cm, share within the tolerance),
the farthest first; **Coloured PLY** the map in its saved frame with the
colours and each point's distance. The report gets a section with the totals
and the ten farthest elements.

Checked against the ISPRS benchmark's buildings (the data is not in the
repository: research use only): the reader's elements match ifcopenshell's
(every element of TUB1, TUB2, UVigo and UoM, 69 to 202 of them; bounding boxes
to the millimetre, surface areas to 1 % but for a cut wall's open cut). Each
benchmark point cloud thinned to about a million points, turned by 0°, 93°,
200° and 315° and moved by 13 m, was aligned back to within 0.05° and 3 cm
every time (TUB1, TUB2 and UoM; about 5 to 8 s in Node). Aligned so, 82 %
(TUB1), 69 % (TUB2) and 75 % (UoM) of the points near the design are within
5 cm of it, medians 2.2, 3.4 and 2.3 cm (78 %, 68 % and 73 % in the clouds'
own frames, which the designs share). The page does TUB2's
1.1 million points in 11 s. `node web/design_check.mjs` checks the STEP reading,
this demo's own IFC and a hand-written one in millimetres (a mapped item, a
brep with a hole, a face set, both kinds of cut) at their place and size, and,
on a made-up L-shaped building with a wall 3 cm off and a cupboard, the
distances, the off wall first and the alignment back from 128°.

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

A map of more than 3 million points is shown and edited thinned (one point per
small cube), but the page keeps all of its points: the box deletions, kept
boxes and height cuts are applied to every point of the file when it is saved,
so the saved map keeps the file's resolution (choose the voxel filter "None").
Deleting moving objects and editing loops need a run, not a saved map.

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
  Emscripten. A stand-in for oneTBB (`web/tbb_shim`) keeps oneTBB's splitting,
  so deterministic sums are formed in the same order. Where the browser allows
  threads (see the backend below) its loops and sums run on up to 8 threads,
  split and combined so the poses and points are byte for byte those of one
  thread; on 4 threads the loop clip's odometry takes 6.3 s instead of 10.9 s
  in Node.js.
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
  speed tile shows the number of threads. On 4 threads the page maps the
  loop clip, loop closure included, in about 23 s (Node.js: odometry and
  backend 18 s instead of 26 s on one thread). Loop NDT steps up to 1 m per
  iteration (`ndt_step_size`), not 0.1 m, which halves the backend's time
  there. As the offline runner does, a submap is
  made every 1.5 m of travel, each new submap runs the loop search, and the
  graph is optimized when a loop edge is added. The parameters
  (`backend_params.json`) are those of the MID-360 profile
  `ros/lidarslam/param/lidarslam_mid360_rko_graph.yaml`, plus place recognition.
- Place recognition (on by default, a switch in the loop search settings):
  besides the submaps within the search radius of where the odometry puts the
  new one, ScanContext looks up every earlier submap by its descriptor and
  registers from the descriptor's heading. A drift gate (the correction may
  be at most 25% of the distance travelled between the two, and at most
  300 m) keeps descriptor look-alikes out, and the pose graph runs to 100 iterations so a large
  correction is applied in full. On the loop clip with a heading drift added
  to the odometry (`web/replay_node.js --drift-yaw`), the distance search no
  longer closes the loop; with place recognition the trajectory error against
  the undrifted result is 0.65 m instead of 7.63 m at 1°/100 m, 2.68 m
  instead of 16.75 m at 2°/100 m (the revisit 64 m away), 3.18 m at
  4°/100 m and 5.75 m instead of 53.96 m at 6°/100 m (a 214 m correction,
  21% of the 1029 m travelled; at 8°/100 m it would be 28%, and the loop
  stays open). The look-alikes this clip offers (submaps 139 -> 199 and
  149 -> 209, fitness within the threshold at 8°/100 m) would need
  corrections of over 400% of their travel. Without drift the
  same loop closes as before. The submaps found by distance also register
  from their ScanContext heading in the submaps' own frames rather than from
  the drifted poses (`scan_context_yaw_for_distance_candidates`), which takes
  the 1°/100 m case from 1.95 m to 0.72 m (0.65 m with the larger NDT
  step). The descriptor's heading is the
  new submap's relative to the earlier one, + the column shift that matches
  their descriptors (until December 2026 the loop search took it with the
  opposite sign: near a 180° revisit that is off by only twice the distance
  from 180°, so loops still closed, but the 2°/100 m loop's registration
  turned 38.9° where the drift is 20.6°; it now turns 17.7°).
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
