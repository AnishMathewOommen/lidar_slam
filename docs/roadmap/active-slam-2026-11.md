# Active SLAM: choose where to go next from the SLAM's own uncertainty (2026-11)

Purpose (maintainer, 2026-11-26): explore an unknown place autonomously and build an accurate
map of it. Success is, for the same distance (or time) budget, more of the place covered and an
accurate map (ATE, map quality) at once, against exploring by the nearest frontier alone.

Goal: a robot that maps a place decides where to drive next from what the SLAM knows about
itself: where the map is still unobserved, where the trajectory is weakly constrained, and where a
revisit would close a loop. The SLAM proposes goals and scores them; driving there is left to an
existing navigation stack (Nav2). This repository gains no motion planner or controller.

Status (2026-11-28): P1 done except the live topic; P2/P3 done (`active_exploration.hpp`); P5's
closed-loop evaluation runs in the prototype harness `tools/rne_active_slam_env` (simulated
Mid-360, RKO-LIO + graph_based_slam in process), not yet over ROS 2; P4 (the node) not started.
P4 (`lidarslam_active`, frontier exploration only) implemented 2026-11-28 and run in a
closed loop over ROS 2 in simulation (one world, to `exploration_done`). Four holdouts have
been run; none passed. A translation-only frontend fix (RKO-LIO fork)
is adopted in the harness; with it, `active` no longer beats `frontier_info` even on the
development worlds, and on real data (HILTI exp07) the fix with its simulated settings made
the odometry worse. The work is paused here (maintainer, 2026-11-28); see the summary below.

## Summary (2026-11-28)

Question: for the same budget, does choosing goals from the SLAM's own uncertainty (`active`:
frontiers plus revisits that close loops) give a more accurate map than exploring by frontier
information alone (`frontier_info`), without losing coverage? Judged by a rule written before
any holdout (median ATE reduction >= 15 %, lower in >= 7 of 10 seeds, coverage >= -5 points,
no more failures), each holdout run once at a frozen configuration from a clean tree.

| holdout | worlds | `active` / `frontier_info` median ATE [m] | verdict | what it says |
| --- | --- | --- | --- | --- |
| 1st | `branches`, `big_loop` | 0.026 / 0.026, 0.149 / 0.149 | fail | nothing: worlds mostly unreachable |
| 2nd | `branches2`, `long_loop2` | 0.095 / 0.099, 0.132 / 0.176 | fail | nothing: the simulated sensor lay on its side |
| 3rd | `dogleg_loop`, `mine_branches` (0.7 m/s) | 0.193 / 0.169, 0.050 / 0.051 | fail | revisits close more loops, the map is no better |
| 4th | `ladder_tunnels` only (1.0 m/s) | 0.188 / 0.264 | fail (10.5 %, 6 / 10) | right direction, too small and not consistent |

What was learned:

1. The method works where its assumption holds. With drift that loops can see (development
   tunnels at 1.0 m/s) `active`'s graph halves the map error (0.085 -> 0.045 m) while
   `frontier_info`'s stays at 0.090 m; `tunnel_loop` passes the rule, `long_tunnels` does not.
2. In the degenerate simulated worlds the error that dominates is not drift. It is the frontend
   under- or over-registering along corridors (scale 0.97-1.05, 54-99 % of the error along the
   heading), place-dependent, invisible to loop closure (loops see ~0.05 m of drift, their own
   error ~0.01 m) and to the graph's covariance (rank correlation with the error ~0). Revisiting
   cannot remove it, so the holdout outcome depends on which corridors a run happens to stretch.
3. Levers tried on it, each under its own rule: the policy's revisit gain, trigger and a map
   objective (not adopted); slower driving (worse); frontend voxel / correspondence /
   localizability settings (none enough); 1.0 m/s (shrink nearly gone on fixed routes, still
   present in exploration); `degeneracy_aware_solve` with the IMU prior (better on routes,
   diverges in low-speed turns during exploration).
4. Infrastructure that holds: the evaluation harness with seeds, preregistered rules,
   reachability and route checks, difficulty calibration on fixed routes, the loop degeneracy
   gate (no false loop edge in the last ~1,200), and `diagnose_map_error.py`.

5. A translation-only IMU-prior blend along the weakest translation direction (Schur complement
   of the Hessian; RKO-LIO fork option `degeneracy_translation_only`) passes its own rule and is
   the harness frontend: `frontier_info` on `ladder_tunnels` 0.264 -> 0.107 m, on `tunnels`
   0.090 -> 0.060 m, easy routes unharmed. Re-measured with it, `active` vs `frontier_info` is
   0.051 / 0.051 and 0.064 / 0.061 on `tunnels`, 0.311 / 0.107 on `ladder_tunnels`: the frontend
   fix took the error revisits used to remove, and longer revisit paths meet more frontend events.

What would be needed to claim the method: a world class where, with the fixed frontend, error
is drift that loops observe and `frontier_info` leaves uncorrected (none of the development
worlds is such a place now), shown in development first, then a fresh holdout of several
worlds. The translation-only blend, checked on real data (HILTI exp07, long corridor) with its
simulated settings, made the raw odometry worse (0.254 -> 0.289 m): it does not transfer as is;
it stays off by default in the fork and absent from the product presets. Tuned on exp07 and
exp04 under its own rule, its best grid point reached -10 % on exp07 (rule: -15 %), so no
holdout was run. No closed-loop result is claimed, in simulation or on real
data; the speed effect in particular is untested on real scans.

Decisions (maintainer, 2026-11-26):

- The uncertainty and candidate logic, its messages, and the goal-selection node live in this
  repository. The goal-selection node is an opt-in package, not part of the default launch path.
- Closed-loop evaluation runs in Robot Native Engine (RNE, `rsasaki0109/RobotNativeEngine`), not
  Gazebo. RNE depends on this repository (as an external process over ROS 2); this repository
  never depends on RNE.
- The project still has no robot of its own: open-loop parts are checked on public bags,
  closed-loop parts only in simulation.

## Where the project is today

| Need | What exists |
| --- | --- |
| Weakly constrained directions | `localizability_analysis.hpp`, `persistent_weak_direction.hpp`, `odometry_covariance_localizability.hpp`, `degeneracy_aware_solve.hpp` |
| Revisit and loop candidates | `trajectory_revisit_segmentation.hpp`, `loop_search_schedule.hpp`, `scan_context.hpp` |
| Observed / unobserved space | `probabilistic_surfel_map.hpp`, `map_change_evidence.hpp` |
| Map quality | `map_quality_metrics.hpp`, `scripts/run_map_quality_check.sh` |
| ROS-free engine boundary | `GraphSlamApplication` (`docs/roadmap/ros-free-core-2026-11.md`) |

Missing: (1) a pose-graph uncertainty measure exposed outside the backend, (2) goal candidates,
(3) a utility that compares them, (4) a closed-loop evaluation.

## Where the code goes

| Part | Location |
| --- | --- |
| Uncertainty, coverage, candidate generation, utility (P1-P3) | `graph_based_slam/include/graph_based_slam/` as ROS-free headers (same shape as `localizability_analysis.hpp`), movable to `lidarslam_core` later |
| Messages | `lidarslam_msgs`: `SlamUncertainty`, `ActiveGoalCandidates` |
| Goal selection and Nav2 client (P4) | new package `lidarslam_active/` (C++), opt-in, excluded from the default launch files |
| Worlds, scenarios, closed-loop runner, metrics (P5) | RNE: an example/scenario using `adapters/ros2/rne_ros2_bridge`, not an RNE engine crate |

```
RNE scenario  --ROS 2-->  rko_lio + graph_based_slam (+ lidarslam_active)  --NavigateToPose-->  Nav2  --cmd_vel-->  RNE robot
```

`graph_based_slam` only publishes the two messages, off by default; it does not know whether
anything consumes them. RNE's own `rne_slam` is not used to drive the robot in these runs; it may
appear as a comparison only.

## Phases

### P0. Preregistration

This file is completed with the evaluation thresholds (below) before any closed-loop run.

### P1. Uncertainty output (open loop, no robot motion)

- Per keyframe: a pose uncertainty measure. Candidates: marginal covariance from the pose graph,
  or the D-optimality of the graph (log-determinant of the reduced weighted Laplacian). Pick one
  by cost on the largest existing bags.
- Per submap: localizability category and weak directions (existing analysis, exposed).
- Coverage: observed / free / unknown voxels and frontier clusters from the surfel evidence.
- Outputs: `SlamUncertainty` topic and CSV from the offline runner.
- Gates: byte-identical N-run outputs on the existing MID360 and HILTI bags (as
  `run_offline_determinism_check.sh`); existing outputs unchanged with the feature off.

This phase is useful on its own: it shows where a finished map is weak.

Done (2026-11-26): `pose_graph_uncertainty_report` (`pose_graph_uncertainty.hpp`). It reads the
map bundle's `pose_graph.g2o`, linearizes each `EDGE_SE3:QUAT` at the optimized poses as g2o's
`EdgeSE3` does, and writes per-vertex marginal covariance summaries (CSV) and the graph's log
det / D-optimality (YAML). Choice of measure: full 6-DoF marginals, not a translation-only
Laplacian, because heading error is what makes the far end of a corridor uncertain sideways
(test `HeadingErrorMakesTheWeakDirectionLateral`). Checked against g2o `computeMarginals` on a
40-vertex graph with rotations and three loops: 6x6 blocks within 3e-5 relative. Limits: the
sigmas are in the units of the configured edge information weights, not calibrated metres;
robust kernels are not in the g2o text; the backend's gravity-prior and plane-revisit edges are
not registered with g2o, so g2o does not write them and the report cannot see or count them. With
the default parameters (both off) the saved graph is complete; with either on (e.g. the RTK-GNSS
profile's `gravity_prior_info: 1000`), the report overstates the uncertainty they remove. On a
60-vertex graph from `optimizePoseGraph` with 12 gravity priors, the file held only the 286
SE3 edges and every vertex's weakest direction came out vertical. The in-backend computation
(next step) sees every edge and removes this limit. Cost: one sparse Cholesky plus 6 solves per vertex.

Done (2026-11-26): the backend computes the uncertainty itself.
`pose_graph::optimizePoseGraph(..., compute_marginals)` re-linearizes the graph at the optimized
poses and returns each submap's marginal covariance from g2o's `computeMarginals`, so every edge
the optimization used counts (GNSS anchors, gravity priors, plane revisit, robust-kernel
weights), which removes the limit of the file report. Off by default; with it on the poses and
the saved `pose_graph.g2o` are byte-identical (test `OffByDefaultAndPosesUnchanged`). On an
SE3-only graph its marginals match the file report within 1e-3 relative; with gravity priors
the far end's vertical variance drops by more than half. The offline pipeline
(`graph_slam_offline_runner`, `lidarslam` core) gains three report-only parameters:

- `pose_uncertainty_output`: `pose_uncertainty.csv` / `pose_uncertainty_summary.yaml` of the
  final graph.
- `pose_uncertainty_timeline` (+ `pose_uncertainty_timeline_every_n_submaps`, default 1):
  `pose_uncertainty_timeline.csv`, the uncertainty of the graph as it stood during the pass
  (the submaps so far and the loop edges found so far, optimized after each new submap and each
  change of the loop edges), and `pose_uncertainty_timeline_loops.csv`, the loop edges of each
  of those states. In-line loop search only, so deterministic. The timeline graph has the
  odometry, loop and gravity-prior edges, not GNSS anchors or plane revisit (only the final
  graph has those).

On the synthetic two-lap room (`lidarslam_core/test/test_python_backend.py`) every other output
is byte-identical with the parameters on and off, two runs give the same bytes, and when the
second lap first closes a loop (to the fixed start) the newest submap's sigma drops from 0.23 to
0.003. Later loop edges there are to submaps several metres away, so the newest submap keeps
that submap's heading uncertainty times the distance (0.17 at 4 m): the 6-DoF marginals show the
lever arm. The loop edges also change during the pass (the dedup window keeps the newest edge
of a revisit: 0-13, 1-14, 3-16, 5-20, then 12-25), which the final `loop_edges.csv` cannot show;
hence the per-state loop file.

`tools/readme_media/render_pose_uncertainty.py` renders a timeline as the interim GIF (Demo GIF
below).

Done (2026-11-26): the interim GIF, `lidarslam/images/pose_uncertainty_mid360_drive.gif`, on
the public MID-360 drive of the Docker first-map demo (1.1 km, one block and back to the start;
`docs/readme-media.md` has the commands and numbers). The newest submap's sigma climbs to 74
and drops to 1.4 when the loop closes. Two full runs (RKO-LIO and backend) gave byte-identical
timelines and the same GIF bytes; with the parameters off, the run's other 379 files (map
tiles, trajectories, `pose_graph.g2o`) were byte-identical. Data tried and not used: the README's `outdoor_hard_02a` and
the other Koide outdoor sequences close no loop; the Koide indoor sequences are an Azure Kinect
depth camera, not a LiDAR; NTU VIRAL (9 loop edges on `tnp_01`) was down for maintenance;
the HILTI 2022 bucket refused the download here.

Next in P1: the same timeline in the live node with the `SlamUncertainty` message; then
coverage/frontiers from the surfel evidence.

### P2. Goal candidates

- Explore: frontier clusters, reachable side by the 2D projection used for navigation.
- Revisit: for a trajectory segment whose uncertainty grew, poses near earlier keyframes where a
  loop is likely (revisit segmentation + Scan Context distance).
- De-degenerate: poses from which structure constraining the current weak direction is visible
  (e.g. the end wall of a long corridor).

### P3. Utility and mode switching

- `utility = expected map entropy reduction + expected D-opt gain of the predicted loop edge
  - lambda * path cost` (path cost from the Nav2 planner).
- Mode switch explore -> relocalize when the uncertainty exceeds a threshold, back with
  hysteresis.
- Pure functions, unit-tested with synthetic graphs (`synthetic_degeneracy_fixtures.hpp`).

Done (2026-11-26), first version of P2 and P3: `active_exploration.hpp` (ROS-free, Eigen only).

- Coverage grid: each submap scan's points cast as rays from the sensor onto the ground plane
  (ground points free the whole ray; points in an obstacle height band mark a hit; higher
  points are ignored), hit / pass counts per cell, growing as scans arrive.
- Path lengths: Dijkstra on free cells, obstacles inflated (not around the robot itself).
- Frontiers: free cells next to unknown ones, 8-connected clusters; goal = the reachable
  frontier cell nearest the centroid; gain = unknown area within `gain_radius`.
- Revisit targets (in revisit mode only): submaps at least `min_index_gap` older than the newest,
  with sigma at most `anchor_sigma_ratio` x the newest's, at least `min_revisit_distance` away
  and reachable; gain = newest sigma minus theirs.
- Selection: `info_weight * unknown area + uncertainty_weight * sigma drop - distance_weight *
  path length`; revisit mode from `revisit_trigger_sigma`, back below `revisit_release_sigma`.
- Tests (`test_active_exploration.cpp`, synthetic 2D LiDAR rooms): walls / free / unknown, a
  closed room is explored, a doorway is the frontier, paths go around walls, the closer of two
  equal frontiers wins, revisit with hysteresis, the grid grows without losing cells,
  deterministic decisions.
- Replay on recorded runs: `active_exploration_timeline` (with `pose_uncertainty_timeline`)
  writes `active_exploration_timeline.csv`, the goal it would choose at every graph state
  (`exploration_*` parameters). On the 1.1 km MID-360 drive (trigger 30, release 10, the other
  settings default): it explores by frontiers about 20 m away while sigma < 30 (274 states),
  then asks to revisit (362 states); 40 m before the recorded car reaches its start it asks to
  go back to submaps 12-13 at the start, and when the recorded loop closes (sigma 74 -> 1.4) it
  returns to exploring. Two replays give the same bytes, and with the parameter off the
run's other outputs are byte-identical. (These are the first version's decisions. With the second round below,
revisits compete by utility and, at the default revisit weight 1, the same replay chooses a
frontier in all 636 states, 362 of them in revisit mode with 87-334 revisit candidates; it takes
501 s instead of 126 s, as each state now computes the cross covariances with the newest, O(N^2)
over a run.) The recorded car did not follow the
  goals, so the revisit paths grow to 500 m: the replay checks the decisions on real scans, it
  does not evaluate exploration (P5 does).

Known limits of this version, next in P3:

- The revisit gain is the sigma difference to the target, a stand-in. It prefers recent targets
  with half the newest sigma over the well-known start far away. Replace it by the plan's
  measure: add the predicted loop edge to the graph and compute the newest sigma (or log det)
  it would give.
- The sigma thresholds are in the units of the edge information weights, so they are set per
  parameter set (30 / 10 on the MID-360 preset; 0.15 / 0.05 on the synthetic room).
- The grid uses each submap's odometry pose as created; after a loop closure it is not moved
  to the optimized poses.

### P4. `lidarslam_active` node

Specification (2026-11-28). What the evaluation supports is autonomous frontier exploration with
an accurate map, not a map-accuracy gain from revisits; the node ships that and keeps `active`
as a later option.

- Package `lidarslam_active/` (C++17, ament_cmake), opt-in: its own launch file only, not in any
  default launch file. No Nav2 dependency: goals go out as `geometry_msgs/PoseStamped` on
  `goal_pose`, the topic Nav2's `bt_navigator` already listens to (any navigator that takes a
  goal pose works).
- Inputs: a point cloud topic (`cloud`, e.g. RKO-LIO's deskewed scan) and TF
  (`global_frame` <- cloud frame at the cloud stamp, `global_frame` <- `robot_frame` now). The
  live graph publishes its submaps only when it accepts a loop (`modified_map_array`), so the
  node keeps its own coverage grid: a keyframe every `keyframe_distance` [m] or
  `keyframe_angle` [rad] goes into `active_exploration::CoverageGrid`, as the offline pipeline
  adds each submap's scan.
- Decision, every `decision_period` [s]: frontiers and paths from `active_exploration.hpp`
  (`findFrontiers`, `PathField`, `selectGoal`), with the same fallback through unknown cells as
  `OfflinePipeline::decideExploration`. A new goal is chosen when there is none, when the robot is
  within `goal_tolerance` of it, when it is no longer a reachable frontier goal, after
  `goal_timeout` [s], or when the robot moved less than `stall_distance` in `stall_timeout` [s]
  (the last three mark the goal rejected, as `rejectExplorationGoal`).
- Policy: `frontier_info` (frontier information per path length, the harness policy of the same
  name). `active` is refused at start-up until the graph's uncertainty is published live.
- Outputs: `goal_pose`, `exploration_grid` (`nav_msgs/OccupancyGrid`), `exploration_path`
  (`nav_msgs/Path`, the planned path), `exploration_status` (`std_msgs/String`: `exploring`,
  `exploration_done`, `no_reachable_goal`, `waiting_for_data`).
- Stop: on `exploration_done` the node publishes no further goal; it does not save the map
  (`/map_save` stays the user's call).
- Tests: the decision logic is a ROS-free class (`ExplorationPlanner`) with gtests on synthetic
  scans (goal choice, reached / timeout / stall rejection, done). The node is built and linted in
  the Humble and Jazzy CI. Driving it with Nav2 on a robot or in RNE is not part of this step.

### P5. Closed-loop evaluation in RNE

- Robot and sensor: Go2 with RNE's Livox Mid-360 model (fitted to real Go2 recordings,
  `docs/LIVOX_MID360.md` in RNE). Matches the sensor this project is tuned on and
  `docs/research/go2-rko-integration-2026-09.md`.
- First task: **lockstep determinism over ROS 2.** RNE publishes `/clock` and advances only when
  the SLAM has consumed the frame; two runs with the same seed must give the same trajectory
  bytes. If this cannot be reached, the evaluation falls back to N seeds and reports spread, and
  this file says so.
- Worlds: an office with rooms, a long featureless corridor (degenerate), a warehouse with loops.
- Baselines: nearest frontier, random frontier, the proposed utility.

Done (2026-11-26), first closed loop: `tools/rne_active_slam_env` (prototype kept in this
repository while it settles; RNE write access was not available to this work).

- Changes from the plan above: a kinematic differential-drive robot instead of the Go2 (no
  locomotion error mixed into the SLAM), and no ROS 2 / Nav2: the env is a Rust program
  (RNE's `sample_livox_mid360` against an analytic box world, an IMU with noise and bias) driven
  over stdin / stdout in lockstep, and the loop is one Python process with
  `lidarslam.live.Session` (new: `decide_exploration`, `exploration_grid`) and a pure-pursuit
  controller on the SLAM's own odometry pose. Determinism: two runs of each policy gave
  byte-identical `frames.csv` and decisions.
- Checks of the simulated data: points moved to the world with the true pose at each point's
  own time all land on the world's surfaces (80-88 % with one pose per frame while turning at
  0.8 rad/s). The messages follow `livox_ros_driver2` (the header carries the first point's time:
  RKO-LIO's timestamp check rejects a header 2 ms earlier).
- What the simulation showed before any comparison:
  - RKO-LIO presets: in place turns at the stop of a corridor drive slide the car preset 2.7 m
    and the handheld-outdoor preset 1.0 m along the corridor; the indoor (walking) preset holds
    (0.24 m at most, 0.03 m after). The walking preset is the default, with
    `imu_acceleration_unit: auto` (the env sends g like the real driver; the handheld preset read
    1 g as 1 m/s^2 and estimated an 8.8 m/s^2 bias).
  - Flat walls alone leave a corridor's axis unobservable; the `ring` world has pilasters every
    3 m and crates.
  - Explorer fixes found in the loop: the floor under a LiDAR is never seen, so the cells around
    the sensor are marked free (`clear_radius`) and frontiers closer than `min_goal_distance` are
    not goals; a frontier's gain counts only unknown cells in line of sight (the unknown behind a
    wall made a shadow behind a crate the best goal); a frontier still there when the robot has
    come within `visited_radius` is marked visited.
- First comparison (`ring`: a 5 m corridor around a 30 x 14 m block, ~100 m loop; one seed;
  400 s budget; neither policy finished):

  | | nearest frontier | active (trigger 1.5, release 0.5) |
  | --- | --- | --- |
  | floor coverage | 72.7 % | 76.5 % |
  | distance | 144 m | 216 m |
  | live position error RMSE / max | 0.52 / 0.63 m | 0.16 / 0.54 m |
  | loop edges | 0 | 2 (back at the start) |
  | frames in collision | 138 | 0 |

  One world and one seed: an observation, not the preregistered evaluation (below).
- Seen in the active run: about 130 s in revisit mode chasing revisit targets 3-4 m away where
  no loop edge was accepted; sigma stayed between release and trigger, so the mode did not end.
  This is the stand-in revisit gain (P3 limits): it rates a close target with half the sigma above
  the well-known start. Next: the predicted-loop-edge gain, revisit targets the robot reached
  without a loop marked visited (as frontiers), then the preregistered evaluation (several worlds
  and seeds).

Done (2026-11-26), second round: the predicted revisit gain, and what the loop showed next.

- Predicted gain: `optimizePoseGraph` also returns Cov(x_i, x_newest) for every submap; from the
  joint covariance of k and the newest, `pose_graph_uncertainty::predictedCovarianceAfterLoop`
  gives the newest submap's covariance after a loop edge k -> newest (one Gaussian update,
  Woodbury). Test: equal to re-solving the graph with that edge within 2e-3 relative. A revisit's
  gain is now the predicted fraction of the newest sigma removed (unitless; the weight carries
  over between parameter sets), with `exploration_min_predicted_drop` (0.2) and
  `exploration_predicted_loop_fitness` (0.2, the information of the predicted edge).
- Revisit targets the robot reached in revisit mode without a loop edge are tried and dropped
  until the mode ends (`exploration_revisit_reached_radius` 2 m, `_tried_radius` 3 m).
- Revisit targets must be farther back in travel than the loop search's `distance_loop_closure`
  (set from it): the car preset searches loops 100 m of travel apart, the walking preset 60 m;
  a revisit 30 m back cannot close a loop, and the first runs chased exactly those.
- In revisit mode frontiers and revisits compete by utility (before, any revisit won).
- The simulation now uses the indoor graph preset too (`lidarslam_mid360_rko_graph_walking`),
  with `exploration_inflation_radius` 0.8 m (0.6 m let the SLAM's 0.5 m side error put the robot
  into a block corner, repeatedly) and a goal rejection after 3 collisions on one goal
  (`Session.reject_exploration_goal`, as a navigation stack aborts a goal). Sigma on this preset
  is ~25 times smaller than on the car preset (0.09 after 80 m vs 2.3): the triggers are 0.05 /
  0.02 here.
- Runs (one seed each, 400 s; `grid`: 3 m corridors around a 3 x 2 grid of blocks, 57 x 35 m):

  | world | policy | coverage | distance | live error RMSE / max | loop edges |
  | --- | --- | --- | --- | --- | --- |
  | ring | active | 99.3 % | 175 m | 0.16 / 0.34 m | 2 |
  | ring | nearest frontier | 99.95 % (done at 377 s) | 201 m | 0.25 / 0.44 m | 2 |
  | grid | active | 84.7 % | 246 m | 0.22 / 0.54 m | 1 |
  | grid | nearest frontier | 74.3 % | 225 m | 0.12 / 0.33 m | 1 |

  **The active runs never chose a revisit** (0 frames in revisit goals): at these weights a
  frontier ahead always had the higher utility. The differences above come from the frontier
  choice alone (the active policy counts the unknown area, the baseline only the distance), not
  from uncertainty-driven revisits, and one seed per cell does not separate them from chance.
- Next: (1) preregister the evaluation (P0): worlds, seeds (start pose and noise), budget,
  metrics and the success rule, fixed before the runs; (2) an ablation that isolates the
  revisits (frontier utility with and without revisits), and worlds where exploring forward does
  not close loops by itself (long out-and-back branches, a large loop with drift); (3) calibrate
  the revisit weight against the frontier utility on development seeds only.

## Demo GIF (the deliverable that shows the result)

Recorded once P5 has a result, from the same runs the evaluation counts (not a separate
hand-picked run), and documented in `docs/readme-media.md` like the other README media (data,
commands, commit, metrics, render command).

- **Final GIF (closed loop, RNE):** one RNE world, the same seed, side by side: nearest-frontier
  baseline vs the proposed method, Go2 with the Mid-360 model. Each panel shows the map as it
  is built, the trajectory coloured by the per-vertex uncertainty (relative scale, labelled as
  such), the goal candidates by kind (explore / revisit / de-degenerate) with the chosen one
  highlighted, and the moment a revisit closes a loop and the colour drops. Underneath: ATE and
  coverage against distance driven for both. Rendered by RNE's wgpu renderer with its metadata
  JSON, and labelled "simulation".
- **Interim GIF (open loop, after P1 is in the backend):** a public bag (e.g. the Koide
  MID-360 sequence already used for the README) replayed, trajectory coloured by uncertainty
  after each optimization: it grows along the path and drops at loop closures. Needs the
  per-optimization uncertainty output (P1 next step); the current report reads only the final
  graph, so it cannot animate.

## Evaluation (P0, approved by the maintainer 2026-11-26)

Fixed before any holdout run; changed only by a dated note in this file, before those runs.

### Question

Does choosing revisits from the SLAM's own uncertainty make the map more accurate than
exploring alone, without costing coverage? The revisits are isolated by an ablation: the
`active` policy is the `frontier_info` policy plus revisits, everything else equal.

### Policies

| Policy | Frontier utility | Revisits |
| --- | --- | --- |
| `nearest_frontier` (baseline) | `- 1.0 x path length` | no |
| `frontier_info` (ablation) | `1.0 x visible unknown area - 0.5 x path length` | no |
| `active` (proposed) | as `frontier_info` | yes: `w_u x predicted sigma fraction removed - 0.5 x path length`, in revisit mode only |

### Worlds

- Development (already run, may be looked at and tuned on): `ring` (100 m loop around a block),
  `grid` (3 m corridors around a 3 x 2 grid of blocks).
- Holdout (defined here, never run before the freeze):
  - `branches`: a 60 m main corridor with six 15-25 m dead-end side corridors, some ending in a
    room: exploring means going out and back; the only loop is the main corridor's end joined
    back to its start through one long return corridor.
  - `big_loop`: a 3 m corridor around a 70 m x 40 m block (~220 m loop) with sparse features
    (pilasters every 6 m), so drift grows before the loop closes by itself.
- All worlds: wall height 2.5 m, floor box, crates and pilasters as in the development worlds;
  the robot, sensor, IMU noise model and controller as in `tools/rne_active_slam_env`.

### Seeds

A seed sets the start pose (one of 10 fixed free-space poses per world, with heading) and the
noise seeds of the LiDAR model and the IMU. Development: seeds 1-3. Holdout: seeds 101-110. A
run is deterministic given (world, seed, policy, commit).

### Budget and stop

600 s of simulated time, or earlier when the explorer reports `exploration_done` three times in a
row. A run also stops as failed when the live position error exceeds 2 m (SLAM diverged).

### Metrics (per run)

- Primary accuracy: **final-map ATE**: RMSE of the optimized submap positions
  (`trajectory_optimized.tum`) against the true positions at the same stamps, after an SE(2)
  alignment (the odometry frame starts at the start pose; the alignment only removes the start
  error).
- Primary coverage: **floor coverage at the stop** (cells with a floor return / free floor cells,
  0.5 m cells, from the true poses).
- Secondary (reported, not judged): live position error RMSE and max; time and distance to 90 %
  coverage; distance driven; loop edges; revisit decisions taken; collision frames, rejected
  goals; map MME and plane thickness of `map.pcd` (`run_map_quality_check.sh`).
- Failure: diverged (above), or coverage below 50 % at 600 s.

### Success rule (holdout only, `active` vs `frontier_info`, paired by seed)

Per holdout world, all of:

1. final-map ATE: median paired reduction of at least 15 %, and `active` lower in at least 7 of
   the 10 seeds;
2. coverage at the stop: median paired difference no worse than -5 percentage points;
3. failures: no more failed runs than `frontier_info`.

The method passes if both holdout worlds pass. `active` vs `nearest_frontier` is reported with
the same statistics but does not decide. Results are reported whatever they are, failures
included.

### What may be tuned, and where

On development seeds and worlds only: the revisit weight `w_u`, the revisit trigger and release
(per parameter preset, as sigma's scale depends on it), `min_predicted_drop`, the inflation
radius. Frozen in `tools/rne_active_slam_env/eval_config.yaml` and its commit recorded here
before the first holdout run; the holdout worlds are run once at that commit.

### Development and freeze (2026-11-26)

Development set (ring, grid; seeds 1-3), `active` vs `frontier_info`, by revisit weight
`w_u` (trigger 0.05, release 0.02, `min_predicted_drop` 0.2, inflation 0.8 m):

| `w_u` | ring: median ATE reduction, wins | grid: median ATE reduction, wins, coverage |
| --- | --- | --- |
| 20 | -2 %, 0/3 (revisits chosen in 2 runs; one run diverged, below) | 0 %, 0/3 (no revisit chosen) |
| 40 | -2 %, 0/3 | 0 %, 0/3 |
| 80 | +1.4 %, 2/3 | +16 %, 2/3, -1.3 points |

Development findings and changes before the freeze: (1) a revisit's utility at weight 20 never
beat a frontier's (unknown area ~20-25 m^2); (2) in revisit mode with no reachable target the
robot stood still until the budget ran out, and on ring seed 3 its odometry drifted 2.2 m while
standing: `no_reachable_goal` now ends the mission like `exploration_done`; (3) the
development maps are already accurate (final-map ATE 2-8 cm on ring), so they say little about
the revisits' benefit.

**Frozen:** `w_u` = 80, the rest as above; `eval_config.yaml` at commit `1127155`
(SHA-256 prefix `8c1ee164b521f6c8`). The holdout set is run once at that configuration.

### Holdout result (2026-11-27): fail, and the holdout was invalid

Run once at commit `aa85121` (configuration as frozen, SHA-256 `8c1ee164...`), 2 worlds x 10
seeds x 3 policies:

| world | policy | failed | median final-map ATE | median coverage |
| --- | --- | --- | --- | --- |
| branches | active | 9/10 | 0.026 m | 16.8 % |
| branches | frontier_info | 9/10 | 0.026 m | 16.8 % |
| branches | nearest_frontier | 9/10 | 0.023 m | 18.5 % |
| big_loop | active | 10/10 | 0.149 m | 17.7 % |
| big_loop | frontier_info | 10/10 | 0.149 m | 17.7 % |
| big_loop | nearest_frontier | 10/10 | 0.141 m | 23.3 % |

By the rule: **fail** in both worlds (`active` lower in 0/9 and 1/10 seeds; 9 vs 9 and 10 vs 10
failures).

Why, found after the run: 57 of the 60 runs ended with `exploration_done` after 5-120 s (3
diverged in big_loop). The holdout worlds put crates (and 0.2 m pilasters) inside 3 m
corridors; with the planner's 0.8 m inflation they cut the worlds into pieces: from the ten
starts only 8-34 % (branches) and 19-42 % (big_loop) of the floor the robot can stand on is
reachable (`worlds.reachable_fractions`; the development worlds give 100 % from every start). The
explorer correctly reported nothing reachable left. The checks before the run looked only at the
start poses' clearance. So this holdout says nothing about the method: all three policies
explored the same small piece, and `active` chose a revisit in 3 of 20 runs.

Kept as the record of this holdout; it is not re-run, and these two worlds are now seen.
`reachable_fractions` must give 1.0 from every start for a world to be used
(`test_active_slam_eval.py` checks the development worlds).

Amendment (approved by the maintainer 2026-11-27): two new holdout worlds of the same two
kinds, built and checked with `reachable_fractions` and the start clearance only (no policy was
run on them), then run once at the frozen configuration (`w_u` 80; the stop rule and everything
else unchanged):

- `branches2`: 4 m corridors (70 x 50 m): a main corridor with four dead ends up (two into
  rooms) and two down, and one loop through a return corridor; crates in the rooms only.
- `long_loop2`: a 4 m corridor around a 66 x 36 m block (~220 m loop), pilasters every 6 m, no
  crates.
- Checks: every start reaches 100 % of the floor the robot can stand on under the 0.8 m
  inflation; the start clearance is 1.8 m or more.
- `eval_config.yaml` changes only its holdout world list (SHA-256 prefix `2b471555c417f025`); the first
  holdout worlds are kept as `RETIRED` in `worlds.py`.

### Second holdout result (2026-11-27): fail

Run once at commit `c6a50ee`, config SHA-256 prefix `2b471555c417f025`, clean tree; 60 runs,
nothing rerun or excluded. Judged by the success rule above:

| world | median paired ATE reduction | active lower | median coverage diff | failed (active / frontier_info) | rule |
| --- | --- | --- | --- | --- | --- |
| `branches2` | 7.9 % (need >= 15 %) | 6 / 10 (need 7) | -2.8 points | 2 / 2 | fail |
| `long_loop2` | 3.7 % (need >= 15 %) | 5 / 10 (need 7) | -0.7 points | 2 / 3 | fail |

Median final-map ATE (active / frontier_info / nearest_frontier): `branches2` 0.095 / 0.099 /
0.036 m, `long_loop2` 0.132 / 0.176 / 0.148 m. The pass/fail verdict above is the result; what
follows is post-hoc reading, not a claim:

- The direction is right but the size is not: in the seeds where `active` revisited and neither
  run failed, it lowered the ATE in 6 of 8 (`branches2`, median 11 %) and 4 of 7 (`long_loop2`,
  median 7 %), at a cost of 2-4 coverage points.
- `nearest_frontier`, which ignores uncertainty, had by far the lowest median ATE in
  `branches2`. The baseline the rule compares against (`frontier_info`) drives long information-
  rich legs; `active`'s revisits recover part of what that choice costs, not more.
- Failures not caused by the policy: seed 104 in `branches2` ended after 15 s for all three
  policies with `exploration_done` while one frontier was left but unreachable on the coverage
  grid (the stop rule treats "no reachable frontier" as done); seed 101 in `branches2` ended
  with 30+ collisions at about 190 s for all three. 6 of the 7 `long_loop2` failures are the
  odometry passing the 2 m divergence limit in the ~220 m loop before a loop closed, and in
  seeds 101 and 109 `active` never revisited, so it ran identically to `frontier_info`.
- The static checks (reachability, start clearance) did not catch the two `branches2` start
  failures; a short dry run of each start would have.

This closes the holdout for this configuration. Any change (stop rule, planner, a revisit
trigger tied to the travel distance rather than sigma alone) needs new development work and a
new, untouched holdout before a claim is made.

### Sensor bug found after the second holdout (2026-11-27)

Looking into the 15-second `branches2` seed 104 runs showed that the simulated Mid-360 saw only
the robot's left: RNE's sensor frame is +X forward, +Y Livox up, +Z right, and the env rotated
it as if it were z-up, so the sensor lay on its side. Every closed-loop number above (the
development tuning, the `w_u` freeze and both holdouts) was measured with it; they are kept as
the record but say nothing about the method with a working sensor. Fixed in the env (yaw about
+Y, points converted to the Livox frame) with cargo tests that both corridor walls and the end
wall appear where they should.

What follows from it:

- `branches2` and `long_loop2` have been run, so they join the development set (`ring`, `grid`,
  `branches2`, `long_loop2`); the next holdout must be new worlds, built, checked statically and
  with a short dry run from every start, and approved before it is run once.
- Development restarts from the frozen configuration with the fixed sensor, then the two
  changes the second holdout pointed at: the stop rule (frontiers that exist but are unreachable
  are not "done") and a revisit trigger tied to the travel since the last loop.

### Development baseline with the fixed sensor (2026-11-27)

The frozen configuration on the four development worlds, seeds 1-3, 36 runs: no run failed or
diverged, and every policy's median final-map ATE is 0.022-0.044 m (`ring` 0.023 / 0.022 /
0.024 m for active / frontier_info / nearest_frontier, `grid` 0.027 / 0.025 / 0.025, `branches2`
0.041 / 0.044 / 0.037, `long_loop2` 0.031 / 0.037 / 0.032). `active` revisits, closes more loops
(e.g. `grid` seed 2: 10 against 2) and covers as much or more, but the ATE barely moves: the
largest live error of any run is 0.39 m over 100-360 m of travel, so there is little drift for a
revisit to remove.

So the simulation, with a working sensor, is easier than the real thing: perfect boxes with
pilasters every few metres give RKO-LIO constraints in every direction, and drift is about
0.01 % of the distance. A test of active SLAM needs odometry that drifts like a real one. The
next step sets the env's difficulty without looking at any exploration policy: a fixed scripted
route per world, odometry alone, and sensor/IMU noise and scene features chosen so the drift
matches a stated target from real Mid-360 data; only then are the policies run again.

### Difficulty calibration: target and rule (written before the sweep's results)

Measured on fixed routes per development world (`worlds.ROUTES`, driven on the true pose; no
exploration policy runs), by `calibrate_difficulty.py`: RKO-LIO's mean translational drift over
50 m of travel (`odometry_drift_50m_pct`, odometry only, no loop closure).

- Target: median over the four development worlds of 0.3-1.0 % of the distance. Reference
  points: KITTI-class LiDAR odometry is about 1 % (the repo's KITTI 00 graph run: 1.02 %), and
  the real Mid-360 drive in this repo gives 0.19 % translational RPE with the graph backend
  (docs/research/phase7-plane-revisit-regression-2026-07.md), so odometry alone drifts more.
- Knobs: pilaster spacing (0 as built, 12, 24 m, none) x IMU noise scale (1, 5). The as-built
  ring already gives 0.18 % (two laps, one check run).
- Rule: the setting closest to as built (fewest pilasters removed first, then the lower IMU
  noise) whose median is in the band and with no world above 2 %. If none is, report that and
  do not run policies on a setting outside the band.
- The setting chosen applies to every world, development and holdout alike, and is frozen
  before any policy is run on it.

### Difficulty calibration: result (2026-11-27): no setting is in the band

`calibrate_difficulty.py`, seed 1, 32 routes of 210-256 m, no collision. Odometry drift over
50 m [%]:

| pilaster spacing [m] | IMU noise | ring | grid | branches2 | long_loop2 | median |
| --- | --- | --- | --- | --- | --- | --- |
| as built | 1 | 0.178 | 0.187 | 0.211 | 0.130 | 0.183 |
| as built | 5 | 0.178 | 0.209 | 0.206 | 0.145 | 0.192 |
| 12 | 1 | 0.181 | 0.207 | 0.179 | 0.134 | 0.180 |
| 12 | 5 | 0.178 | 0.220 | 0.188 | 0.143 | 0.183 |
| 24 | 1 | 0.176 | 0.207 | 0.204 | 0.130 | 0.190 |
| 24 | 5 | 0.181 | 0.227 | 0.192 | 0.142 | 0.187 |
| none | 1 | 0.173 | 0.248 | 0.191 | 0.145 | 0.182 |
| none | 5 | 0.180 | 0.279 | 0.180 | 0.160 | 0.180 |

By the rule, no setting reaches 0.3 %, so no policy is run on any of them. The drift barely
depends on either knob: without pilasters the corners, end walls and crates still constrain
RKO-LIO, and IMU noise five times larger hardly matters to a LiDAR-dominated estimate. Shifting
the truth by one frame either way raises the drift (ring: 0.44 / 0.19 / 0.64 % at -1 / 0 / +1),
so it is not a timing artifact of the metric. The simulated odometry drifts about as much as
the repo's real Mid-360 drive with its graph backend (0.19 %).

### Degenerate worlds: calibration rule (written before their results)

Real LIO drifts where the scene does not constrain it, so two development worlds at the scale
where that happens with a Mid-360 (70 m range): `tunnel_loop` (4 m tunnel, 164 m long sides,
~400 m loop) and `long_tunnels` (two 200 m tunnels joined at both ends and in the middle). In
the middle of a long side both end walls are out of range; only pilasters (built every 6 m)
fix the position along the tunnel.

- Measured as before: fixed routes (~400 m), odometry drift over 50 m, no policy.
- Knob: pilaster spacing 6 (as built), 12, 24, 48 m, none; IMU noise scale 1 (it did not
  matter).
- Rule: per tunnel world, the setting closest to as built whose drift is 0.3-1.0 % and whose
  route does not lose the odometry (live error under 5 m). If both worlds land in the band at
  one common spacing, that spacing applies to both; otherwise the per-world settings are
  recorded and used. The four earlier worlds keep their as-built scene (reported as the easy
  set).
- Frozen before any policy runs on the tunnels.

### Degenerate worlds: calibration result (2026-11-27)

Seed 1, routes of ~400 m, no collision. Drift over 50 m [%] (largest live error [m]):

| pilaster spacing [m] | tunnel_loop | long_tunnels |
| --- | --- | --- |
| 6 (as built) | 0.12 (0.37) | 0.13 (0.36) |
| 12 | 0.12 (0.73) | 0.13 (0.33) |
| 24 | 0.13 (0.55) | 0.14 (0.39) |
| 48 | 4.37 (6.04) | 0.53 (1.32) |
| none | 32.3 (58.6) | 8.02 (14.3) |

By the rule: `long_tunnels` at 48 m (0.53 %, in the band); `tunnel_loop` has no setting in the
band (24 m is below, 48 m above both limits). The drift jumps between 24 and 48 m.

Amendment, made after seeing this table and before any policy run on the tunnels: a finer
sweep of `tunnel_loop` at 30, 36 and 42 m under the same rule, and seeds 2 and 3 of
`long_tunnels` at 48 m to see whether one seed's 0.53 % holds. No policy result is involved.

### Degenerate worlds: frozen difficulty (2026-11-27)

Finer sweep: `tunnel_loop` 30 m 0.81 % (live error up to 1.45 m), 36 m 2.26 % (4.75 m), 42 m
4.95 % (10.8 m); `long_tunnels` at 48 m, seeds 2 and 3: 0.78 % and 0.49 % (seed 1: 0.53 %).
By the rule: `tunnel_loop` pilasters every 30 m, `long_tunnels` every 48 m (no common spacing
is in the band for both). Frozen in `eval_config.yaml` (`world_overrides`) before any policy
runs on the tunnels, with a 1500 s budget (a ~400 m tour takes ~580 s) and a 10 m divergence
limit (2 m is below what the odometry reaches on the routes). The tunnels are run as the set
`tunnels` (development, seeds 1-3); the policy configuration is still the earlier frozen one
(`w_u` 80, trigger 0.05), tuned with the buggy sensor, so this run is a baseline, not a test.

### Tunnels baseline (2026-11-27, development, not a test)

18 runs (2 worlds x seeds 1-3 x 3 policies), no failure. Final-map ATE [m] per seed:

| world / seed | active | frontier_info | nearest_frontier |
| --- | --- | --- | --- |
| tunnel_loop 1 | 0.297 | 0.297 | 0.355 |
| tunnel_loop 2 | 0.789 | 0.801 | 0.588 |
| tunnel_loop 3 | 0.070 | 0.585 | 0.179 |
| long_tunnels 1 | 0.496 | 0.589 | 0.615 |
| long_tunnels 2 | 0.419 | 0.901 | 1.471 |
| long_tunnels 3 | 0.724 | 0.724 | 0.953 |

Medians: `tunnel_loop` 0.297 / 0.585 / 0.355, `long_tunnels` 0.496 / 0.724 / 0.953; coverage
0.99 for all but `nearest_frontier` on `long_tunnels` (0.93). Where drift is real, `active` is
never worse than `frontier_info` and is better in 3 of 6 seeds, but two pairs are identical
(`tunnel_loop` 1, `long_tunnels` 3) although revisit mode was on: the decision logs show why.

- Revisit mode starts within the first ~60 m (sigma 0.05) and stays on, but a revisit is
  rarely chosen: its utility is `w_u x gain - 0.5 x path`, with `gain` a fraction (<= 1), so
  at most 80 against a path of 100-200 m back along a dead-end tunnel (-50 to -100), while a
  frontier scores ~+30 (unknown area) minus its path. On `long_tunnels` 3 the newest sigma
  reached 1.07 m with 75 candidates and no revisit was chosen until the last frontier was gone.
- On `tunnel_loop` 1 the first revisit (frame 4750) pointed along the same corridor as the
  only remaining frontier; the loop closed before the paths diverged, so the run is identical.

Reading: the revisit's value does not grow with the error it removes, so in large worlds the
travel cost always wins. Next development change: score a revisit by the absolute sigma it is
predicted to remove (metres, `newest_sigma - after`), so that its value grows with the drift,
and retune `w_u` on these two worlds only (the holdout stays untouched).

### Absolute revisit gain: tuning rule (written before its runs)

`exploration_revisit_absolute_gain` (`SelectionConfig::absolute_gain`) scores a revisit by
`w_u x (newest sigma - predicted sigma)` [m]; `min_predicted_drop` stays a fraction (0.2). With
the distance weight 0.5 per m, `w_u` is twice the path [m] one metre of sigma removed is worth.
Sweep on the tunnels set (seeds 1-3, `active` only; `frontier_info` and `nearest_frontier` are
the baseline's runs, which the change does not touch), `w_u` in {50, 150, 400}, trigger and
release unchanged. Choice: the lowest median final-map ATE over the 6 runs among the settings
whose median coverage is within 5 points of `frontier_info`'s and with no failed run; ties
(within 0.02 m) go to the smaller `w_u`. If no setting beats the fraction gain's median
(0.30 m `tunnel_loop`, 0.50 m `long_tunnels`, pooled 0.46 m), the change is not adopted.

### Absolute revisit gain: result (2026-11-27): not adopted

`active` over the 6 tunnel runs (final-map ATE median, coverage median, failed):

| gain | `w_u` | ATE [m] | coverage | failed |
| --- | --- | --- | --- | --- |
| fraction (baseline) | 80 | 0.458 | 0.993 | 0 |
| absolute | 50 | 0.654 | 0.993 | 0 |
| absolute | 150 | 0.565 | 0.992 | 0 |
| absolute | 400 | 0.309 | 0.333 | 5 |

By the rule the change is not adopted (50 and 150 are worse than the baseline; 400 fails the
coverage and failure conditions); the default stays the fraction gain. What the runs show:

- 50 and 150 mostly reproduce `frontier_info` (`tunnel_loop` 1 and 2, `long_tunnels` 3 are
  identical to it): with sigma 0.3-1 m the absolute gain is smaller than the fraction, so
  revisits are chosen even less.
- 400 does go back, and the parts it maps are accurate (ATE 0.03-0.37 m where it did not
  diverge, 35-91 loop edges), but revisit mode never ends (trigger 0.05 m is passed again within
  tens of metres), so it shuttles back and forth and runs out of the 1500 s budget at 23-57 %
  coverage. On `tunnel_loop` 1 and 2 the live error passed 10 m (divergence): with pilasters
  every 30 m the corridor repeats, and many revisit loop searches add the chance of a false loop.

Reading: the missing piece is not the revisit's value but when revisit mode is on. The trigger
(0.05 m) and release (0.02 m) were set with the half-blind sensor; at the tunnels' drift they
keep revisit mode on all the time.

### Revisit trigger: tuning rule (written before its runs)

Absolute gain with `w_u` 400 (the only setting that does go back), revisit mode on above a
trigger in {0.3, 0.5, 0.8} m and off below 0.4 x the trigger (0.12, 0.2, 0.32 m). Tunnels set,
seeds 1-3, `active` only (the other policies' runs are the baseline's). Choice and adoption: the
same rule as for the absolute gain (no failed run, median coverage within 5 points of
`frontier_info`, lowest median final-map ATE, ties within 0.02 m to the higher trigger, and
adopted only if below the fraction gain's 0.46 m). In parallel, the two diverged `w_u` 400 runs
are checked for false loop edges against the truth.

### Revisit trigger: result (2026-11-27): not adopted

`active`, absolute gain, `w_u` 400, over the 6 tunnel runs (before the degeneracy gate):

| trigger / release [m] | ATE median [m] | coverage median | failed (diverged) | false loops > 2 m |
| --- | --- | --- | --- | --- |
| 0.05 / 0.02 | 0.309 | 0.33 | 5 (2) | 15 |
| 0.3 / 0.12 | 0.392 | 0.57 | 4 (2) | 4 |
| 0.5 / 0.2 | 0.486 | 0.88 | 1 (0) | 5 |
| 0.8 / 0.32 | 0.623 | 0.99 | 1 (1) | 0 |

No setting meets the rule (every one has a failed run). 0.8 is not reached on 4 of 6 runs and
then equals `frontier_info`. The decision log of `tunnel_loop` 2 at 0.5 shows the failure mode
of the lower triggers: at the far end of the first tunnel (sigma 0.5) the robot drives 164 m back
to the start, the loop closes (sigma 0.2), it drives back to the frontier, and by then the
newest sigma is 0.5 again, so it turns back again: six round trips until the budget ends.

Reading: the newest submap's sigma is the wrong objective for a revisit. It measures the robot's
current pose, which every metre of travel down an unconstrained tunnel degrades again, while what
a revisit buys and keeps is the correction of the map already built. The next design step is to
trigger and score revisits on the map's uncertainty (e.g. the largest or summed submap sigma
over the graph, and the predicted reduction of it), so that a loop that has corrected a part of
the map is not paid for again.

### Map objective: tuning rule (written before its runs)

`exploration_revisit_map_objective` (`SelectionConfig::map_objective`): revisit mode follows the
map's mean sigma (each submap's sigma weighted by the coverage area it first observed;
`mapSigma`), and a revisit's gain is the predicted drop of that mean [m] (`predictedMapSigmaDrop`:
the trajectory from the target on is taken as a chain, scaled to the predicted newest drop).
A smoke run (`tunnel_loop` 2, trigger 0.3, `w_u` 1600) never entered revisit mode: the map's
mean sigma stayed within 0.07-0.26 m, and the run equals `frontier_info`. The grid is set from
that range: trigger in {0.1, 0.2} m (release half of it) x `w_u` in {400, 1600}, with the loop
degeneracy gate at 0.002. Tunnels set, seeds 1-3, `active` only; the comparison is with the
re-run baseline with the same gate (all three policies). Choice and adoption: as before (no
failed run, median coverage within 5 points of `frontier_info`'s, lowest median final-map ATE,
ties within 0.02 m to the smaller `w_u`, then the higher trigger), adopted only if its median ATE
is below that of the gated baseline's `active` (fraction gain). Whatever the outcome, this is
the last tuning round on these six runs: the next step freezes a configuration and builds new
holdout worlds.

### False loop edges in the tunnels (2026-11-27)

Every loop edge of the tunnel runs was checked against the truth (relative truth pose of the two
submaps vs the edge's measurement). The baseline's 18 runs have none off by more than 2 m. The
`w_u` 400 runs have 15 (10 of the 11 edges on `tunnel_loop` 2, 4 of 30 on `tunnel_loop` 1, 1 on
`long_tunnels` 1): all slide along the corridor (measured along-axis offset ~0, truth 2-8 m),
some with a good fitness (0.05). Revisiting more means more loop searches in a corridor that
repeats every 30 m, and the two diverged runs are these.

The registration's information separates them: the ratio of the smallest to the largest
eigenvalue of its translation block is <= 0.0016 for all 15, and of the 540 edges of the
baseline and sweep runs, the 450 with ratio >= 0.002 are all within 0.52 m of the truth (90
rejected). New gate `loop_min_translation_information_ratio`
(`GateConfig::min_translation_information_ratio`, default 0: off, so the release gate's runs do
not change): a loop registration whose ratio is below it is rejected. 0.002 is chosen from these
development runs; it changes the backend for every policy, so the tunnels are run again for all
three policies with it before any policy setting is compared.

### Tunnels baseline with the loop gate (2026-11-27, development)

`eval_config.yaml` plus the gate at 0.002, 18 runs (commit 5f77f54, clean tree). No loop edge
of any run is off by more than 2 m. Final-map ATE [m], median of the six runs:

| policy | median | runs |
| --- | --- | --- |
| `active` (fraction gain) | 0.427 | 0.07, 0.295, 0.414, 0.44, 0.724, 0.768 |
| `nearest_frontier` | 0.595 | 0.179, 0.355, 0.588, 0.603, 0.952, 1.464 |
| `frontier_info` | 0.658 | 0.295, 0.52, 0.593, 0.724, 0.801, 0.901 |

Per world: `active` vs `frontier_info` passes on `long_tunnels` (median reduction 30 %, 2 of 3
seeds lower) and fails on `tunnel_loop` (4 %), with 3 seeds per world.

### Map objective: result (2026-11-27): not adopted

`active` only, the other two policies are the gated baseline's runs. `frontier_info`'s median
coverage is 0.9917, so the floor is 0.9417.

| trigger / `w_u` | median ATE [m] | median coverage | failed | eligible |
| --- | --- | --- | --- | --- |
| 0.1 / 400 | 0.804 | 0.9984 | 0 | yes |
| 0.2 / 400 | 0.804 | 0.9984 | 0 | yes |
| 0.1 / 1600 | 0.433 | 0.7123 | 1 | no |
| 0.2 / 1600 | 0.550 | 0.9303 | 0 | no (coverage) |

The rule picks 0.2 / 400 (tie with 0.1 / 400: same runs, frame for frame); its 0.804 m is above
the gated baseline's 0.427 m, so it is not adopted. On `tunnel_loop` 1 and 2 the `w_u` 400 runs
equal the baseline frame for frame: their revisit goals differ, but both lie back down the same
corridor and the mode ends before either is reached. On `long_tunnels` they are worse (0.84-0.98
vs 0.41-0.72 m). `w_u` 1600 pulls back so often that coverage falls short. One loop edge of the
24 runs is off by more than 2 m (`0.1 / 1600`, `long_tunnels` 3).

### Frozen configuration (2026-11-27)

Tuning on the tunnels ends here. `eval_config.yaml` is frozen as the gated baseline: `active` with
the fraction gain (trigger 0.05, release 0.02, `w_u` 80, minimum predicted drop 0.2) and the loop
gate at 0.002 for every policy. The map objective and the absolute gain stay in the code, off by
default. Next: new holdout worlds, built and checked (static checks and a short dry run from
every start, no policy comparison) before the user approves them, then one run of the holdout
set with `--frozen` from a clean tree.

### Third holdout: worlds and calibration rule (written before any run on them)

Built after the configuration was frozen (approved by the maintainer 2026-11-27); no policy has
run on them. Both are 4 m tunnels with pilasters every 6 m as built, of the degenerate kind,
not copies of the development tunnels:

- `dogleg_loop` (150 x 70 m): a ~440 m loop with a dogleg (straights of 150, 40, 76, 30, 70 and
  66 m) and a 20 m dead-end spur.
- `mine_branches` (190 x 60 m): a 190 m main tunnel, a ~230 m loop above it through a top
  gallery, and three dead ends (28, 24, 20 m).

Static checks: `reachable_fractions` gives 1.0 from all ten starts (also with pilasters every
24, 36, 48 m); start clearance and the fixed routes are covered by `test_active_slam_eval.py`.

Difficulty, measured as for the tunnels: fixed routes (`worlds.ROUTES`, ~430 m and ~410 m,
on the true pose, no policy), odometry drift over 50 m, IMU noise scale 1.

- Sweep: pilaster spacing 6 (as built), 12, 24, 30, 36, 42, 48 m; seeds 1, 2, 3.
- Rule: per world, the setting closest to as built whose median drift over the three seeds is
  in 0.3-1.0 % and none of whose routes has a live error of 5 m or more. If a world has none,
  report that, and that world is not run.
- Budget 1500 s and divergence limit 10 m, as for the tunnels (both worlds are of their size).
- Then one 60 s check run from each of the ten starts with `nearest_frontier` only (no
  collision, no divergence, the robot moves); its ATE is not looked at.
- The maintainer approves the worlds and settings; then the set `holdout` (these two worlds,
  seeds 101-110, the three policies) is run once with `--frozen` from a clean tree and reported
  as it comes out, under the preregistered pass rule.

### Third holdout: calibration result (2026-11-27)

42 routes (~419 m and ~412 m), no collision. Median drift over 50 m [%] over seeds 1-3 (largest
live error over the three [m]):

| pilaster spacing [m] | dogleg_loop | mine_branches |
| --- | --- | --- |
| 6 (as built) | 0.144 (0.39) | 0.133 (0.16) |
| 12 | 0.143 (0.48) | 0.138 (0.27) |
| 24 | 0.148 (0.63) | 0.178 (0.38) |
| 30 | 0.153 (0.65) | 0.211 (0.93) |
| 36 | 0.326 (1.43) | 0.205 (0.29) |
| 42 | 0.159 (1.03) | 0.185 (0.66) |
| 48 | 0.173 (0.85) | 0.309 (2.08) |

By the rule: `dogleg_loop` every 36 m, `mine_branches` every 48 m; both just inside the band,
and no route reaches 5 m. The drift is not monotonic in the spacing (`dogleg_loop` 42 m is below
36 m): which pilasters remain near the long straights' middles matters more than how many.
Frozen in `eval_config.yaml` (`world_overrides`, set `holdout`) before any policy runs on them.

### Third holdout: check runs (2026-11-27)

`nearest_frontier`, 60 s, seeds 101-110 (all ten starts) per world, frozen difficulty and loop
gate. All 20 move 31-40 m and reach 10-15 % coverage, with no collision, no divergence and no
rejected goal; the largest live error is 0.52 m (`mine_branches` 101), the others are under
0.19 m. (`failed` is set in all of them only because coverage is below 50 % after 60 s.) ATE was
not looked at. Approved by the maintainer (2026-11-27); the holdout set is run once next.

### Third holdout: result (2026-11-27): fail

`run_eval.py --set holdout --frozen`, commit 736f1dd, clean tree, 60 runs, none failed; no loop
edge of the 499 is off by more than 2 m.

| world | `active` | `frontier_info` | `nearest_frontier` | reduction vs `frontier_info` | `active` lower | verdict |
| --- | --- | --- | --- | --- | --- | --- |
| `dogleg_loop` | 0.193 | 0.169 | 0.106 | 0.2 % | 5 / 10 | fail |
| `mine_branches` | 0.050 | 0.051 | 0.095 | -4.7 % | 5 / 10 | fail |

(median final-map ATE [m]; median coverage 0.99-1.00 for every policy and world.)

`active` revisits in every run (720-6984 revisit goal frames) and closes more loops than
`frontier_info` (e.g. 28 vs 11 on `mine_branches` 107), and it travels further (median 612 vs
504 m, 691 vs 619 m) and hits the 1500 s budget in 4 of 20 runs; but its final map is no more
accurate. In 7 of the 20 seed pairs the two ATEs are within 0.002 m of each other although
`active` closed different loops: the error that remains is not one a revisit's loop removes.
`nearest_frontier`, which never revisits, has the lowest median on `dogleg_loop`. The spread
between seeds (0.03-0.9 m) is far larger than any difference between the policies.

This holdout is now seen. By the preregistered rule the method has not shown that it makes the
map more accurate on unseen worlds.

### Why revisiting does not help: diagnosis (2026-11-27, development runs only)

`diagnose_map_error.py` on the gated tunnels baseline (18 runs) and the easy development set
(`eval_dev_fixed`, 36 runs); no holdout run is used. Medians (range):

| | easy worlds | tunnels |
| --- | --- | --- |
| ATE, odometry only (`trajectory_raw`) [m] | 0.028 | 0.607 (0.08-1.48) |
| ATE, after the pose graph [m] | 0.027 | 0.590 (0.07-1.46) |
| ATE after a similarity (scale) alignment [m] | 0.025 | 0.374 (0.05-0.77) |
| scale that best fits the map to the truth | 1.000 | 1.006 (1.001-1.018) |
| share of the squared error along the heading | 0.18 | 0.74 |
| drift a loop edge can see (truth vs odometry, between its two submaps) [m] | 0.036 | 0.057 |
| loop edge measurement error vs truth [m] | 0.010 | 0.009 |
| rank correlation of a submap's sigma with its error | -0.05 | 0.07 (-0.75..0.77) |

1. The loop edges are accurate (about 1 cm), but there is almost nothing for them to correct:
   between the two submaps of a loop the odometry has drifted only 4-6 cm, while the tunnel
   maps are 0.6 m off. The pose graph changes the map by less than 5 % in 43 of the 54 runs.
2. The tunnel error is mostly along the direction of travel, and a single scale factor removes
   a third to a half of it: the odometry under-measures the distance travelled through the
   feature-poor stretches (the maps are 0.1-1.8 % short). An error that depends on the place
   rather than on the time (the same stretch comes out short on every pass, in either direction)
   keeps every loop closed, so no loop and no revisit can see or remove it.
3. The graph's sigma does not say where the map is wrong (rank correlation about 0, either
   sign); it models time-accumulated drift, which is not where the error is.

So in these simulated worlds the error that the method targets (drift that a revisit's loop
removes) is small, and the error that dominates (place-dependent under-registration in
degenerate stretches) is invisible to loops and to the covariance. That explains the holdout
better than the policy's tuning does: `active` and `frontier_info` end within 2 mm of each other
in 7 of 20 holdout pairs despite closing different loops.

Correction: `check_loops.py` (scratch script used for "False loop edges in the tunnels") read
the truth 0.1 s early (`frames.csv`'s `t` is the frame's start; the truth is the pose at its
end), which adds up to ~0.14 m to each edge's error. The 2 m threshold for a false loop and the
15 false loops found are unaffected; the "within 0.52 m" figure is an upper bound. The harness's
own metrics (`final_map_ate`, `odometry_drift`) use the frame end and are correct.

### Does the way of driving change the error? Rule (written before its runs)

If the place-dependent under-registration depends on how a stretch is driven, the active part
of active SLAM is how to drive there, not where to go back to. First lever: speed (more scans
per metre). Harness: `--speed` (path follower, default 0.7 m/s as before).

- Fixed routes on the true pose (no policy) on `tunnel_loop` (pilasters 30 m) and
  `long_tunnels` (48 m), seeds 1-3, at 0.35, 0.7 and 1.0 m/s; budget long enough to finish.
- Measured on the odometry only (`trajectory_raw`, no loops on a route that does not repeat
  itself much): `|scale - 1|` of the similarity fit, the SE(2) ATE, and the drift over 50 m.
- Speed is worth building a policy on if, at 0.35 m/s, the median `|scale - 1|` over the six
  runs is at least 30 % lower than at 0.7 m/s and the ATE is lower in at least 5 of 6.
  Otherwise speed is recorded as not a lever here, and the next lever (keeping pilasters in
  view) is tried under its own rule.

### Speed: result (2026-11-27): slowing down is not a lever; the error depends on speed

18 routes (~400 m each, odometry only, no collision). Medians over the six runs per speed:

| speed [m/s] | `\|scale - 1\|` | SE(2) ATE [m] | drift over 50 m [%] | largest live error [m] |
| --- | --- | --- | --- | --- |
| 0.35 | 0.0136 | 0.940 | 1.24 | 1.95-2.65 |
| 0.7 | 0.0070 | 0.621 | 0.80 | 1.01-2.11 |
| 1.0 | 0.0005 | 0.167 | 0.20 | 0.49-0.76 |

By the rule speed is not a lever in the direction tested: at 0.35 m/s the scale error doubles
and the ATE is lower in 1 of 6 runs. The opposite holds strongly: at 1.0 m/s the shrink all but
disappears (ATE lower in 6 of 6). The distance lost per scan is about the same at 0.35 and 0.7
m/s (so the fraction doubles when the per-scan motion halves) and collapses at 0.1 m per scan:
it looks like a property of the frontend's registration in a degenerate corridor at small
per-scan motion against its 0.25 m voxel map (`voxel_size`, `max_correspondence_distance`), not
of the corridor's geometry alone. Two consequences:

- The tunnels' difficulty (calibrated at 0.7 m/s) is speed-dependent: a policy that drives
  faster changes the difficulty it is measured at. Every policy drives at 0.7 m/s.
- "Drive faster through degenerate stretches" would be adopted only under its own rule and only
  after the frontend's part is understood; it may be a parameter artifact rather than physics.

### Frontend's part in the shrink: rule (written before its runs)

Diagnostic only (the frozen evaluation keeps its frontend). The same routes as the speed test,
at 0.7 m/s, seeds 1-3, `tunnel_loop` (30 m) and `long_tunnels` (48 m), odometry only, one
RKO-LIO parameter group changed at a time from `rko_lio_mid360_walking.yaml`:

- `vox125`: `voxel_size` and `max_correspondence_distance` 0.125 m (from 0.25 m)
- `corr50`: `max_correspondence_distance` 0.5 m (the upstream default)
- `noloc`: `localizability_weighting` off

Reference: the speed test's 0.7 m/s runs (median `|scale - 1|` 0.0070, ATE 0.621 m). A variant
explains the shrink if its median `|scale - 1|` is at most half the reference's and its ATE is
lower in at least 5 of 6 runs. If one does, the shrink is a frontend setting, fixed (and
checked against the release gate) outside the active SLAM work, and the tunnels are
re-measured before revisiting is evaluated again. If none does, driving (speed, keeping
pilasters in view) is the lever, and a policy for it is built under its own rule.

### Frontend's part in the shrink: result (2026-11-27): no single setting explains it

Medians over six routes at 0.7 m/s (reference: `|scale - 1|` 0.0070, ATE 0.621 m):

| variant | `\|scale - 1\|` | ATE [m] | ATE lower than reference | note |
| --- | --- | --- | --- | --- |
| `vox125` | 0.0056 | 0.470 | 4 / 6 | `tunnel_loop` 0.24-0.68 m (better); `long_tunnels` 2 lost (30 m), 1 worse (3.5 m) |
| `corr50` | 0.0217 | 1.675 | 0 / 6 | shrink three times larger |
| `noloc` | 0.0222 | 1.530 | 0 / 6 | shrink three times larger |

None meets the rule. The current settings (one-voxel correspondence distance, localizability
weighting) already cut the shrink to a third of the upstream defaults'; a finer map helps on one
tunnel and loses the odometry on the other. The shrink is the frontend's under-registration
along a degenerate corridor, reduced but not removed by its settings. By the rule, how the robot
drives through degenerate stretches is the lever left; a policy for it is built only under its
own rule, and a sim-only gain from driving faster would need checking on real data before it
is claimed.

### Driving policy, step 0: is speed a global setting or a decision? Rule (before its runs)

Approved direction (maintainer, 2026-11-27): a policy that changes how the robot drives through
degenerate stretches. Before building one, check whether a constant higher speed already does
it everywhere; if so, speed is a setting, not an active decision, and an adaptive policy is only
worth building where a constant speed has a cost.

- Routes on the true pose, odometry only, seeds 1-3: the four easy development worlds (as built)
  at 0.7 and 1.0 m/s, and the two tunnels at 1.4 m/s (0.35-1.0 are done).
- Speed is a global setting if at 1.0 m/s the easy worlds' median SE(2) ATE is at most 10 %
  above 0.7 m/s's, with no collision and no route lost (largest live error under 1 m). Then
  every policy is compared at the faster speed, and an adaptive policy is built only for a
  measured cost of speed (collisions, coverage time, turns).
- If the tunnels at 1.4 m/s are better again than at 1.0, the gain is treated as a likely
  simulator artifact (a real scan smears more at speed; this simulator's deskew is exact) and
  speed is not claimed as a lever without real data.

### Driving policy, step 0: result (2026-11-27): speed is a global setting

Routes, odometry only, seeds 1-3, no collision anywhere. Median SE(2) ATE [m]:

| | 0.7 m/s | 1.0 m/s | 1.4 m/s |
| --- | --- | --- | --- |
| easy worlds (12 routes) | 0.0291 | 0.0301 (+3 %) | - |
| tunnels (6 routes) | 0.621 | 0.167 | 0.171 |

By the rule speed is a global setting: the easy worlds are unchanged at 1.0 m/s (largest live
error 0.27 m), and on the tunnels 1.4 m/s is no better than 1.0 m/s (the gain saturates, it does
not keep growing with speed). So there is no adaptive speed policy to build unless driving at
1.0 m/s has a cost during exploration.

### Tunnels at 1.0 m/s: rule (written before its runs)

`eval_config.yaml` plus `speed: 1.0` (`run_eval.py` now passes `speed`, default 0.7), the
tunnels set, all three policies (development, not a test). It answers two questions:

- Cost of speed in exploration: failures, collisions, coverage vs the gated 0.7 m/s baseline.
  If none is worse (no more failed runs, median coverage within 2 points), 1.0 m/s becomes the
  setting for every policy; otherwise an adaptive speed policy is built for that cost.
- With the shrink mostly gone, is there drift left that revisiting removes? Reported per policy
  (median ATE, `diagnose_map_error.py`'s loop drift); no policy setting is tuned on this run.

### Tunnels at 1.0 m/s: result (2026-11-28, development, not a test)

18 runs, none failed, no collision, every coverage >= 0.99; no loop edge of 180 off by more
than 2 m. Speed has no cost in exploration, so by the rule 1.0 m/s is the setting for every
policy (`eval_config.yaml`, `speed: 1.0`). Final-map ATE [m], per run:

| world, seed | `active` | `frontier_info` | `nearest_frontier` |
| --- | --- | --- | --- |
| `tunnel_loop` 1 | 0.034 | 0.043 | 0.045 |
| `tunnel_loop` 2 | 0.041 | 0.128 | 0.096 |
| `tunnel_loop` 3 | 0.036 | 0.043 | 0.048 |
| `long_tunnels` 1 | 0.323 | 0.323 | 0.092 |
| `long_tunnels` 2 | 0.049 | 0.059 | 0.064 |
| `long_tunnels` 3 | 0.116 | 0.121 | 0.084 |
| median | 0.045 | 0.090 | 0.080 |

(0.7 m/s gated baseline medians: 0.427 / 0.658 / 0.595.) With the shrink gone, the pose graph
now matters for `active`: its median ATE goes from 0.085 m (odometry only) to 0.045 m after the
graph, while `frontier_info`'s stays at 0.088 / 0.090 m; on `tunnel_loop` 2 its revisit loops
take the map from 0.136 to 0.041 m. Per world, by the preregistered comparison: `tunnel_loop`
pass (20 %, 3 of 3), `long_tunnels` fail (4 %, 2 of 3; seed 1 is the same map for both, 0.323 m,
the shrink left in one stretch). No policy setting was tuned on this run.

Next: the configuration is frozen as it is (the gated baseline's policy settings, 1.0 m/s). The
third holdout is seen, so a fourth is built the same way, calibrated at 1.0 m/s under the same
rule (fixed routes, drift 0.3-1.0 %, closest to as built), checked, approved, and run once.

### Fourth holdout: worlds and calibration rule (written before any run on them)

Built 2026-11-28 after the 1.0 m/s configuration was frozen; no policy has run on them. 4 m
tunnels, pilasters every 6 m as built, a layout unlike any earlier world:

- `ladder_tunnels` (200 x 52 m): two parallel 200 m tunnels 44 m apart joined by three rungs
  (x = 40, 110, 170); three loops (~216-356 m) and four dead-end stubs.
- `serpentine` (130 x 70 m): three ~120 m legs in a serpentine, the top one a dead end, and a
  70 m return tunnel to the start (one ~390 m loop).

Static checks: `reachable_fractions` gives 1.0 from all ten starts (also with pilasters every
48, 96 m and none); start clearance and routes in `test_active_slam_eval.py`.

Difficulty, as for the third holdout but at the frozen speed (1.0 m/s; `calibrate_difficulty.py`
now passes the config's `speed`): fixed routes (~480 m and ~380 m, on the true pose, no policy),
odometry drift over 50 m, seeds 1-3, pilaster spacing 6 (as built), 24, 36, 48, 60, 72, 96 m
and none. Rule: per world, the setting closest to as built whose median drift over the three
seeds is in 0.3-1.0 % and none of whose routes has a live error of 5 m or more; a world with
none is reported and not run. Budget 1500 s, divergence limit 10 m. Then a 60 s
`nearest_frontier` check run from each start (ATE not looked at), the maintainer's approval,
and one run of the set `holdout` with `--frozen` from a clean tree.

### Fourth holdout: calibration result (2026-11-28)

48 routes at 1.0 m/s, no collision. Median drift over 50 m [%] over seeds 1-3 (largest live
error [m]):

| pilaster spacing [m] | ladder_tunnels | serpentine |
| --- | --- | --- |
| 6 (as built) | 0.180 (0.30) | 0.172 (0.36) |
| 24 | 0.195 (0.55) | 0.181 (0.52) |
| 36 | 0.303 (9.91) | 0.180 (0.61) |
| 48 | 0.285 (0.79) | 0.185 (0.65) |
| 60 | 0.304 (0.78) | 0.181 (0.57) |
| 72 | 1.821 (4.11) | 0.184 (0.52) |
| 96 | 3.387 (56.9) | 0.186 (0.64) |
| none | 7.718 (15.9) | 0.188 (0.61) |

By the rule: `ladder_tunnels` at 60 m (36 m is in the band but one route reaches 9.9 m).
`serpentine` has no setting in the band: even without pilasters its legs (~120 m) keep an end
wall or a corner within the Mid-360's range, and the drift stays at 0.17-0.19 %. It is reported
and not run. The holdout set is `ladder_tunnels` alone (10 seeds x 3 policies), frozen in
`eval_config.yaml` before any policy runs on it.

### Fourth holdout: check runs (2026-11-28)

`ladder_tunnels`, `nearest_frontier`, 60 s at 1.0 m/s, seeds 101-110 (all ten starts): all move
42-56 m and see 6-14 % of the floor, with no collision, no divergence and no rejected goal;
largest live error 0.62 m. ATE not looked at. Approved by the maintainer (2026-11-28) with one
world; the holdout set is run once next, and its result is read as one world's.

### Fourth holdout: result (2026-11-28)

`run_eval.py --set holdout --frozen` from commit 3cbeec7 (clean tree): `ladder_tunnels` x seeds
101-110 x three policies, 30 runs. One world only, so this is one world's result, not a general one.

| policy | failed | median final-map ATE [m] | median coverage | median distance [m] |
| --- | --- | --- | --- | --- |
| active | 1 | 0.188 | 0.999 | 1063 |
| frontier_info | 1 | 0.264 | 0.998 | 913 |
| nearest_frontier | 1 | 0.309 | 0.966 | 880 |

Active vs frontier_info: median ATE reduction 10.5 % (rule: >= 15 %), active lower in 6 of 10
seeds (rule: >= 7), coverage difference +0.12 points, failures 1 vs 1. **Fail.**

- Seed 101 diverged (live error 10 m) under both active and frontier_info; seed 104 under
  nearest_frontier.
- Three seeds (106, 109, 110) end with ATE above 1.5 m under at least two policies; the calibration routes stayed under 0.78 m live error, so closed-loop runs here are harder than
  the routes suggested.
- Loops are not the cause: 484 loop edges, none off by more than 2 m, median measurement error
  about 0.01 m, and the drift they see is about 0.05 m. As in the tunnels diagnosis, the large
  errors are along the heading (54-99 %) with scale 0.97-1.05, i.e. corridor under- or
  over-registration that loop closure does not see.
- Active wins big where frontier_info has a corridor shrink (seed 106: 0.07 vs 2.21 m) and loses
  where it adds one of its own (seed 101: 0.74 vs 0.39 m); the median gain is real but the
  per-seed outcome depends on which corridors a run happens to stretch.

### Frontend degeneracy compensation: rule (written before its runs)

Approved direction (maintainer, 2026-11-28): after two holdout failures whose error is the
frontend's corridor under- or over-registration, compensate it in the frontend instead of
tuning the policy. The maintained RKO-LIO fork already has the mechanism, set by parameters
only: `degeneracy_aware_solve` replaces the ICP solve's component along each eigen direction
of the Hessian whose share of the trace is below `degeneracy_well_conditioned_ratio` with a
blend of the ICP and the motion prior (the IMU-propagated initial guess), weighted by
`degeneracy_prior_weight`. A 120 s smoke route on `ladder_tunnels` (seed 101, 1.0 m/s) before
this rule: ratio 1e-5 with weight 1.0 is close to the baseline (raw ATE 0.097 vs 0.102 m);
ratio 1e-3 with weight 1.0 diverges (10 m live error after 58 m), since a pure prior along the
corridor leaves the velocity unobserved. So weight 1.0 is not tried.

`ladder_tunnels` is spent as a holdout (its result is above); it becomes a diagnostic world,
and any later claim needs a fresh holdout. All runs at the frozen settings (1.0 m/s, pilasters
60 m), with the RKO-LIO walking preset plus the variant's three parameters, in the harness
only; the product presets are not changed by this work.

- Variants: ratio in {1e-5, 1e-4, 1e-3} x weight in {0.25, 0.5} (six).
- Stage A (safety screen): `ladder_tunnels` fixed route, seeds 1-3, odometry only. A variant is
  dropped if any route's live error reaches 5 m (the calibration's disqualification). Of the
  survivors, the two with the lowest median raw ATE go on (ties: the smaller weight).
- Stage B: `frontier_info` closed loop on `ladder_tunnels` seeds 101-110 (no revisits, so the
  frontend's part is the cleanest), against the fourth holdout's `frontier_info` runs (median
  final-map ATE 0.264 m, one failure). A variant passes if its median final-map ATE is at least
  30 % lower, it is lower in at least 7 of 10 seeds, and it fails at most once. Of two passing,
  the lower median.
- Stage C (no harm): the passing variant on the `tunnels` set with `frontier_info` (median 0.090
  m at 1.0 m/s, no failure) must stay within +10 % with no failure, and on the four easy
  worlds' routes (seeds 1-3; median SE(2) ATE 0.0301 m at 1.0 m/s) within +10 %.
- If one passes A-C, it becomes the harness frontend, `active` vs `frontier_info` is re-measured
  on the `tunnels` set and `ladder_tunnels` (development), and only then a fifth holdout on new
  worlds is proposed. If none passes, the compensation is recorded as not enough at these
  settings, with the per-variant numbers.

### Frontend degeneracy compensation: result (2026-11-28): fails, it diverges in exploration

Stage A (`ladder_tunnels` route, seeds 1-3, odometry only; baseline raw ATE 0.260 / 0.304 /
0.336 m, largest live error 0.78 m). Raw ATE [m] per seed, largest live error in brackets:

| ratio | weight 0.25 | weight 0.5 |
| --- | --- | --- |
| 1e-5 | 0.205 / 0.236 / 0.280 (0.64) | 2.409 / 0.202 / 0.256 (4.29) |
| 1e-4 | 0.149 / 0.718 / 0.232 (1.36) | 0.085 / 0.122 / 0.304 (0.62) |
| 1e-3 | 0.216 / 0.251 / 0.180 (0.57) | 0.104 / 0.183 / 0.231 (0.51) |

None reached 5 m; the two lowest medians (1e-4 / 0.5: 0.122 m, 1e-3 / 0.5: 0.183 m) went on.

Stage B (`frontier_info` closed loop, seeds 101-110, against the fourth holdout's 0.264 m and
one failure):

| variant | median final-map ATE [m] | lower in | failed |
| --- | --- | --- | --- |
| 1e-4 / 0.5 | 0.448 (+70 %) | 6 / 10 | 5 |
| 1e-3 / 0.5 | 0.385 (+46 %) | 7 / 10 | 6 |

Both fail by the rule; stage C is not run, and nothing changes in the harness. Where a run
does not diverge it is often much better (seed 101: 0.07 vs 0.39 m; 109: 0.20 vs 1.62 m), but
in 10 of the 17 runs whose live error passed 1 m it grew from 0.3 m to 1 m within 5 s, 7 of
those 10 while turning (|w| >= 0.2 rad/s) at low speed, which the fixed routes hardly do. The
blend acts on eigen directions of the 6-DoF Hessian that mix rotation and translation, and the
IMU-propagated prior is weakest in a turn; a translation-only blend would be a code change in
the fork, not a parameter, and is not tried under this rule.

### Translation-only compensation: rule (written before its runs)

Requested by the maintainer (2026-11-28) after the 6-DoF blend diverged in turns. New option in
the RKO-LIO fork, off by default (`degeneracy_translation_only`, with `degeneracy_aware_solve`):
the weak direction is the smallest eigenvector of the translation information with the rotation
free (the Schur complement `H_tt - H_tr H_rr^-1 H_rt`), the threshold is on its share of that
block's trace (1/3 when every direction is alike), and only that pure translation is blended
with the prior; the other five coordinates take the least-cost adjustment, so the rotation stays
the ICP's best. Unit tests in `tests/core/test_weakest_translation_share.cpp`; with the option
off the 120 s smoke route gives the same trajectory bytes as before. The change is kept as
`tools/rne_active_slam_env/patches/rko_lio_translation_only.patch` until it is adopted.

Smoke route (120 s, seed 101, weight 0.5, before this rule): threshold 1e-3 changes almost
nothing (raw ATE 0.102 vs 0.102 m); 1e-2 and 5e-2 give 0.087 and 0.082 m. So the grid is:

- Variants: threshold in {1e-2, 3e-2, 1e-1} x weight in {0.25, 0.5} (six).
- Stages A-C exactly as in "Frontend degeneracy compensation: rule" (same routes, seeds,
  references and thresholds: A drops a variant whose route reaches 5 m and keeps the two lowest
  medians; B needs >= 30 % lower median final-map ATE than 0.264 m, lower in >= 7 of 10, at most
  one failure; C the `tunnels` set and the easy routes within +10 %, no failure).
- Same consequence if one passes (harness frontend, re-measure, then a fresh holdout); the
  product presets are not changed by this work either way.

### Translation-only compensation: result (2026-11-28): passes A-C, adopted in the harness

Stage A (`ladder_tunnels` route, seeds 1-3; baseline median raw ATE 0.304 m, largest live error
0.78 m). Raw ATE [m] per seed, largest live error in brackets:

| threshold | weight 0.25 | weight 0.5 |
| --- | --- | --- |
| 1e-2 | 1.201 / 0.214 / 0.275 (2.25) | 1.597 / 0.186 / 0.304 (2.92) |
| 3e-2 | 0.164 / 0.201 / 0.301 (0.72) | 0.796 / 0.189 / 0.712 (10.04, dropped) |
| 1e-1 | 0.167 / 1.411 / 0.685 (10.14, dropped) | 1.457 / 0.228 / 3.664 (4.49) |

On these routes it is worse than the 6-DoF blend; the two lowest medians (3e-2 / 0.25: 0.201 m,
1e-2 / 0.25: 0.275 m) went on.

Stage B (`frontier_info`, seeds 101-110, against 0.264 m and one failure):

| variant | median final-map ATE [m] | lower in | failed |
| --- | --- | --- | --- |
| 3e-2 / 0.25 | 0.928 | 3 / 10 | 0 |
| 1e-2 / 0.25 | 0.107 (-59 %) | 7 / 10 | 0 |

1e-2 / 0.25 passes. Per seed (variant / baseline): 0.063 / 0.390, 0.085 / 0.120, 0.095 / 0.113,
0.119 / 0.084, 0.079 / 0.089, 1.297 / 2.209, 0.137 / 0.323, 0.817 / 0.206, 2.056 / 1.624,
0.073 / 3.813; largest live error <= 0.55 m in 7 of 10 runs. Seed 109 ends at 0.69 coverage
(not a failure by the rule's 0.5).

Stage C (1e-2 / 0.25): `tunnels` with `frontier_info` median 0.060 m (reference 0.090 m; runs
0.037 / 0.222 / 0.051 on `tunnel_loop`, 0.061 / 0.162 / 0.059 on `long_tunnels`), no failure; easy
worlds' routes median raw SE(2) ATE 0.0265 m (reference 0.0301 m, same measure:
`diagnose_map_error.py`'s `ate_raw`), largest live error 0.27 m, no collision. Passes.

Reading: the 3e-2 variant's failure in stage B and the route divergences of others show the
blend is sensitive; the choice is one point of a six-point grid on one world, so it is a
development result. By the rule it becomes the harness frontend
(`tools/rne_active_slam_env/rko_lio_mid360_walking_translation_prior.yaml`: the walking preset
plus the four parameters; `eval_config.yaml`'s `rko_param`), the RKO-LIO option is in the fork
(branch `claude/epic-rubin-070eia`, off by default), and the product presets are unchanged.
`ladder_tunnels` moves to the seen worlds and the config's `ladder` set; the holdout set is
empty until a fifth is built.

Next (development, no rule changes): `active` vs `frontier_info` re-measured with this frontend
on the `tunnels` and `ladder` sets (the `frontier_info` runs of stages B and C are reused: same
parameters).

### Translation-only frontend: `active` vs `frontier_info` re-measured (2026-11-28, development)

Same harness and policy settings, frontend `rko_lio_mid360_walking_translation_prior.yaml`;
`frontier_info` runs reused from stages B and C. Rule verdicts are for reference (development
worlds, not a test).

| world | `active` median ATE [m] | `frontier_info` [m] | `active` lower | failed | verdict |
| --- | --- | --- | --- | --- | --- |
| `tunnel_loop` (3 seeds) | 0.051 | 0.0505 | 2 / 3 | 0 / 0 | fail |
| `long_tunnels` (3 seeds) | 0.064 | 0.061 | 1 / 3 | 0 / 0 | fail |
| `ladder_tunnels` (101-110) | 0.311 | 0.107 | 5 / 10 | 1 / 0 | fail |

`ladder_tunnels` per seed (`active` / `frontier_info`): 0.481 / 0.063, 1.079 / 0.085,
0.083 / 0.095, 0.075 / 0.119, 0.093 / 0.079, 1.302 / 1.297, 0.142 / 0.137, 0.720 / 0.817,
1.083 / 2.056 (`active` diverged), 0.047 / 0.073. `active` drives 5-25 % farther and closes more
loops (median 20 vs 14). Where its odometry stays good (raw ATE <= 0.33 m: 103, 104, 105, 107,
110) its map is equal or better (median 0.083 vs 0.095); in 101 and 102 the raw error jumps to
1.0-1.3 m (101 with 7 wall contacts during revisits) and loops do not bring it back.

Reading: the frontend fix removed most of the error `active` was meant to remove. On `tunnels`
`frontier_info` already reaches 0.05-0.06 m (it was 0.090 m), the level `active` reached before,
so revisits have nothing left to gain there. On `ladder_tunnels` the remaining large errors are
frontend events (raw jumps, contacts), and `active`'s longer, revisit-heavy paths meet more of
them. Under this frontend the uncertainty-driven revisits are not shown to help in any world;
the earlier `tunnels` gain (0.085 -> 0.045 m) was compensating for a frontend weakness that is now
fixed more directly.

### Translation-only frontend on real data: rule (written before its runs)

Question: does the translation-only blend, adopted in the simulated harness, also reduce
corridor error on real scans without harming a well-observed sequence? Substrate: HILTI 2022
(handheld, PandarXT-32 + Alphasense IMU, millimetre control points; evaluation only, CC BY-NC-SA),
the sequences already used for this question in `docs/roadmap/v0.8.md`.

- Arms. OFF: `configs/hilti2022/rko_lio_hilti2022_pandar.yaml`. ON: the same file plus the four
  lines of the harness preset, unchanged (`degeneracy_aware_solve: true`,
  `degeneracy_translation_only: true`, `degeneracy_well_conditioned_ratio: 1.0e-2`,
  `degeneracy_prior_weight: 0.25`). No value is tuned on these sequences.
- Run: `scripts/run_rko_lio_graph_core.py` (the core engine, same build as the harness) on the
  ROS 1 bag, `--lidarslam-param lidarslam/param/lidarslam_ntu_viral.yaml` (the benchmark
  script's default; the backend is passthrough on these non-revisiting sweeps), topics
  `/hesai/pandar`, `/alphasense/imu`. Each arm runs twice; if the two runs of an arm differ, the
  mean is used and the spread is reported.
- Metric: raw odometry APE against the control points, `scripts/ape_from_tum.py --interpolate
  --max-time-diff 3.0` on `traj_raw.tum` (the v0.8 method; reference values 0.318 m exp07,
  0.066 m exp01 at older code, so OFF is re-measured here).
- Pass: exp07 (long corridor, 6 control points) ON at least 15 % below OFF, and exp01
  (construction ground level, 13 points) ON no more than 10 % above OFF, neither diverging.
- Either way the product presets stay unchanged: two sequences with 6 and 13 points are evidence,
  not a release gate. A pass makes the option a candidate for the HILTI and MID-360 benchmark
  gates (`evaluate_slam_candidate_regression.py`); a fail on exp07 means the simulated result
  does not transfer to this sensor, and is recorded as such.

### Translation-only frontend on real data: result (2026-11-28): fails on exp07, does not transfer

exp07 (long corridor), raw odometry APE against the 6 control points (SE(3) Umeyama,
interpolated): OFF 0.254 m, ON 0.289 m (+14 %). Both arms ran twice; each arm's two
`traj_raw.tum` are byte-identical, and ON differs from OFF, so the blend did intervene. OFF is
below the older 0.318 m reference (newer code). The rule needs exp07 at least 15 % lower; it is
higher, so the rule fails and exp01 was not run (it cannot change the verdict).

Reading: the threshold and weight picked on the simulated Mid-360 do not help this sensor and
handheld motion; with 6 control points the comparison is coarse, but its sign is against the
blend. The option stays in the fork (off by default), the harness keeps it (it is what the
simulated results above were measured with), and nothing in the product changes. Making it work
on real data would mean tuning on real sequences under a new rule with separate holdout
sequences; that is not started.

### Translation-only frontend tuned on real data: rule (written before its runs, 2026-11-28)

The simulated setting failed on exp07. This tunes the two values on real sequences and tests the
choice on sequences not used for tuning. Same runner, metric and OFF arm as the previous rule;
one run per arm (the previous runs were byte-identical per arm).

- Tuning sequences: exp07 (long corridor, 6 control points) and exp04 (construction upper level,
  7 points). Grid: `degeneracy_well_conditioned_ratio` in {3e-3, 1e-2, 3e-2, 1e-1} x
  `degeneracy_prior_weight` in {0.1, 0.25, 0.5}, with `degeneracy_aware_solve` and
  `degeneracy_translation_only` true; 12 variants plus OFF on each.
- Choice: among variants with exp04 APE no more than 10 % above OFF and no divergence, the lowest
  exp07 APE. If that variant is not at least 15 % below OFF on exp07, stop: the option does not
  help on real data at any grid point, and no holdout is run.
- Holdout (run once, chosen variant vs OFF, after the choice is committed here): exp05, exp06
  (construction), exp11 (lower gallery), exp15 (attic to upper gallery). Pass: median relative
  APE change over the four at most -10 %, no sequence more than 10 % worse, no divergence.
- A pass makes the setting a candidate for the product benchmark gates; presets stay unchanged
  either way. Bags are downloaded one at a time and deleted after their runs.

### Translation-only frontend tuned on real data: result (2026-11-28): stops, no holdout

Raw APE against the control points (one run per arm), change against OFF:

| ratio / weight | exp07 [m] | exp04 [m] |
| --- | --- | --- |
| OFF | 0.254 | 0.052 |
| 3e-2 / 0.5 | 0.227 (-10.3 %) | 0.052 (0.0 %) |
| 1e-1 / 0.5 | 0.228 (-10.0 %) | 0.052 (0.0 %) |
| 1e-2 / 0.5 | 0.242 (-4.7 %) | 0.052 (0.0 %) |
| 1e-2 / 0.1 | 0.244 (-3.9 %) | 0.052 (0.0 %) |
| 1e-1 / 0.1 | 0.259 (+2.2 %) | 0.050 (-2.1 %) |
| 1e-1 / 0.25 | 0.269 (+5.9 %) | 0.051 (-0.9 %) |
| 3e-2 / 0.25 | 0.282 (+11.2 %) | 0.052 (0.0 %) |
| 3e-3 / 0.1, 0.25, 0.5 | 0.285, 0.294, 0.288 (+12.6 to +16.0 %) | 0.052 (0.0 %) |
| 3e-2 / 0.1 | 0.286 (+13.0 %) | 0.052 (0.0 %) |
| 1e-2 / 0.25 | 0.289 (+14.1 %) | 0.052 (0.0 %) |

No variant diverged or harmed exp04. The best (3e-2 / 0.5) is 10.3 % below OFF on exp07, short of
the 15 % the rule asks, so the rule stops here and the four holdout sequences were not run.

Reading: on this sensor the effect of the blend is not a smooth function of its two values (at
three of four thresholds weight 0.25 is worse than both 0.1 and 0.5), and on exp04 it barely
acts. With 6 control points, a 10 % difference is about 2.5 cm of RMSE. The translation-only
blend is not shown to help on real data; it stays an off-by-default option of the fork.

### Closed loop over ROS 2: plan (2026-11-28, before any run)

The harness runs the SLAM in process (`lidarslam.live.Session`). This step runs the same loop
through the ROS 2 nodes a user would launch, to show that autonomous exploration and mapping
work as a ROS 2 system. It is a demonstration, not a test of a policy: no rule is compared and
nothing is tuned on it.

- Nodes (one launch file, `tools/rne_active_slam_env/ros2/closed_loop.launch.py`):
  - `sim_bridge.py`: wraps the same simulator process and publishes `/clock`, `/livox/lidar`
    (`livox_ros_driver2` layout), `/livox/imu` and `/bumper`, and drives with `/cmd_vel`. It
    steps one 0.1 s frame per `1 / real_time_factor` of wall time and writes the truth-based
    metrics (coverage, live error against TF `map` <- `livox_frame`, distance, collisions).
  - `rko_lio_slam.launch.py` (online, no bag), with the harness's odometry and backend files.
  - `lidarslam_active` (P4 node) on `/rko_lio/frame`, `frontier_info`, inflation 0.8 m as in
    the harness.
  - `path_follower.py`: pure pursuit on `exploration_path` with the robot pose from TF, backing
    off 0.8 s on `/bumper` (the harness's controller).
- World: `tunnel_loop` seed 1, development world (`tunnels` set), 1.0 m/s, 900 s budget.
- Reported: the run's coverage, final map ATE (`diagnose_map_error.py`'s measure on the saved
  trajectory), live error, distance, collisions, whether the node reported `exploration_done`,
  and a GIF of the run. Reference, for the reader only: the harness's `frontier_info` run of
  the same world and seed (0.036 m ATE, 0.99 coverage).
- Not covered: Nav2 (not installed here), real time on a robot.

### Closed loop over ROS 2: result (2026-11-28, demonstration)

One run as planned (`tunnel_loop` seed 1, 1.0 m/s, real time), all nodes over ROS 2 topics:

| | ROS 2 run | harness `frontier_info`, same world and seed (reference) |
| --- | --- | --- |
| end | `exploration_done` at 406 s | `exploration_done` at 409 s |
| coverage | 0.987 | 0.99 |
| distance | 376 m | 391 m |
| final map ATE (SE(2)-aligned / raw) | 0.033 m / 0.075 m | 0.036 m / 0.083 m |
| collisions | 0 | 0 |
| live error (odometry frame) | RMSE 0.15 m, max 0.28 m | (graph-corrected frame) |

GIF of the run: `lidarslam/images/active_exploration_ros2_tunnel_loop.gif`
(`tools/rne_active_slam_env/ros2/render_run_gif.py`).

The explorer (lidarslam_active) chose goals until no frontier was left, the follower drove there,
and the graph's saved trajectory has the harness's accuracy. One goal was rejected on the way
(no progress). Found while building it: the live graph node did not read the loop degeneracy
gate (`loop_min_translation_information_ratio`, offline only until now; now read by both), and
it publishes no `map` -> `odom` TF, so exploration runs in the odometry frame. One world and one
seed: a demonstration that the parts work together over ROS 2, not a measurement. Not covered:
Nav2 (not installed here), a real robot.

### Closed loop over ROS 2: Nav2 and map -> odom (2026-11-28, demonstration)

Added after the first ROS 2 run: graph_based_slam's `publish_map_to_odom_tf` (default off:
map <- odometry frame, the newest submap's optimized pose times the inverse of its odometry
pose, updated after each optimization) and Nav2 as the navigator (`navigator:=nav2`: controller
with regulated pure pursuit, NavFn through unknown cells, behaviours, BT navigator, on
lidarslam_active's grid and the deskewed scan, driving to its `/goal_pose`). The bridge now
reports the live error in `map` and the odometry's own. One run each, not a measurement.

| run | end | coverage | distance | final map ATE aligned / raw | loops | live error map / odom |
| --- | --- | --- | --- | --- | --- | --- |
| `tunnel_loop` s1, Nav2, real time | budget at 90 s (trial) | 0.20 | 66 m | 0.083 / 0.256 m | 0 | 0.33 m / - |
| `tunnel_loop` s1, Nav2, half speed | `exploration_done` 404 s | 0.985 | 374 m | 0.065 / 0.181 m | 0 | 0.26 m / - |
| `ladder_tunnels` s101, follower, real time | `exploration_done` 827 s | 0.998 | 741 m | 1.070 / 1.197 m | 8 | 0.96 / 1.05 m |
| `ladder_tunnels` s101, follower, half speed | `exploration_done` 1019 s | 0.983 | 778 m | 0.138 / 1.604 m | 10 | 1.61 / 1.62 m |

Reading:

- Nav2 explores the world to the end. At real time on this 4-core machine the SLAM lags (a 90 s
  trial at half speed gave 0.012 / 0.022 m and 0.12 m live error instead), so full Nav2 runs use
  `real_time_factor:=0.5`. Its ATE is twice the follower's (0.065 against 0.033 m): it turns
  harder (mean yaw rate 2.4x) and in place (82 frames, rotate-to-heading), the motion RKO-LIO
  slides on in these simulated scans. Not tuned here.
- map -> odom does what it is for: in the real-time `ladder_tunnels` run the odometry jumped from
  0.4 to 1.6 m between 360 and 420 s, and once loops closed the map-frame pose was back at 0.6 m
  by 720 s. In the half-speed run the jump came in the first 120 s and stayed as an offset no
  loop observes, so map and odometry errors are alike there.
- `ladder_tunnels` seed 101 had 0.22 m raw / 0.063 m ATE in the lockstep harness. Over ROS 2 the
  frontend's corridor events (roadmap "Diagnosis") hit at other places, because the pipeline is
  not lockstep; the harness saw 1.0-1.3 m raw on other seeds of this world. The ROS 2 runs are
  not deterministic, so a single run here says nothing about a policy.

### To build before the runs

`--seed` in the harness (start pose and noise seeds), the two holdout worlds, the final-map ATE
(truth by stamp), the `frontier_info` policy, an `eval` driver that runs a world x seed x policy
table and writes the summary, and `eval_config.yaml`.

## Risks

- Simulation-to-real gap: the RNE Mid-360 model reduces it but does not remove it; no real
  closed-loop result is claimed.
- Cost of marginal covariance on large graphs: approximate (local subgraph or sparsified) if P1
  measurements require it.
- Determinism over ROS 2 may not hold (see P5); the byte-identical gates apply to P1 only until it
  does.
