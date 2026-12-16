# Interactive 2D SLAM Simulator

[Open the simulator](sim/index.html) ([日本語](sim/index.html?lang=ja)) — it runs entirely in
the page; nothing is downloaded but the page itself.

A robot drives through a floor plan with a simulated 2D LiDAR and noisy wheel odometry. The
page runs a small 2D version of the pipeline `lidar_slam` runs in 3D, so each part can be
switched off and its effect seen at once:

| Stage | In the simulator | In lidar_slam |
| --- | --- | --- |
| Frontend | point-to-line ICP of each scan against the last 12 keyframes, predicted by odometry | RKO-LIO (LiDAR-inertial odometry) |
| Keyframes | every 1 m or 20° | submaps every 1.5 m (`graph_based_slam`) |
| Loop search | old keyframes within a radius of the estimate, coarse-to-fine ICP over a range of headings, rejected when the scan is degenerate or the correction implausible | distance search + ScanContext, registration, verification |
| Back end | 2D pose graph, Gauss-Newton with preconditioned conjugate gradient | g2o pose graph |

What to try:

- **Turn scan matching off** to see raw odometry, then watch loop closure alone pull the
  trajectory back when the robot returns to a place it has seen.
- **Long corridor**: in the middle of a featureless corridor the scan only sees two parallel
  walls, so it cannot fix the position along them (the yellow arrow, and the *Scan geometry*
  bar). The estimate leans on odometry there, and loop candidates are rejected. This is the
  degeneracy described in the [degeneracy guide](degeneracy-guide.md).
- **Heading bias** and **Wheel slip** show how yaw error bends the whole map; *Map points
  from: Odometry poses* draws the map you would get without SLAM.
- **Draw walls** while the robot drives, or **add waypoints** to plan a route of your own.
  Arrow keys / WASD drive by hand.

The page takes `?world=office|eight|corridor|pillars`, `?seed=<n>` and `?lang=ja`.

The simulator's code is `docs/sim/sim_core.js` (no dependencies; it also runs in Node.js).
`node web/sim_check.js` drives every world headless and checks that scan matching with loop
closure keeps the error far below the odometry's, and that every loop edge it accepts agrees
with the ground truth.
