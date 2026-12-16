// Checks the 2D SLAM simulator (docs/sim/sim_core.js) headless: on every world, scan matching
// with loop closure must keep the keyframe error well below the odometry's, every accepted loop
// edge must agree with the ground truth (no false loop closures), and with scan matching off
// loop closure alone must still pull the error down on the worlds with distinct places.
//
//   node web/sim_check.js
'use strict';
const Sim = require('../docs/sim/sim_core.js');

const STEPS = 3000;  // 300 s at 10 Hz, about 350 m
// [world, scan matching, loop closure, largest SLAM RMSE (m), fewest loops]
const CASES = [
  ['office', true, true, 0.15, 20],
  ['eight', true, true, 0.15, 20],
  ['pillars', true, true, 0.15, 20],
  ['corridor', true, true, 1.5, 5],  // degenerate along the corridors: the odometry decides there
  ['office', false, true, 2.0, 20],
  ['eight', false, true, 2.0, 20],
  ['pillars', false, true, 0.5, 20],
];

let failed = 0;
for (const [world, icp, loops, maxErr, minLoops] of CASES) {
  const sim = new Sim.Simulator({ icp, loops });
  sim.loadPreset(world);
  const t0 = Date.now();
  for (let i = 0; i < STEPS; ++i) sim.step(null);
  const e = sim.errors();
  let worstLoop = 0;
  for (const edge of sim.edges) {
    if (!edge.loop) continue;
    const truth = Sim.between(sim.kfs[edge.i].gt, sim.kfs[edge.j].gt);
    worstLoop = Math.max(worstLoop, Math.hypot(edge.z[0] - truth[0], edge.z[1] - truth[1]));
  }
  const problems = [];
  if (e.slam > maxErr) problems.push(`SLAM RMSE ${e.slam.toFixed(3)} m > ${maxErr} m`);
  if (e.slam > 0.5 * e.odom) problems.push(`SLAM RMSE ${e.slam.toFixed(3)} m not under half the odometry's`);
  if (sim.loops.length < minLoops) problems.push(`${sim.loops.length} loops < ${minLoops}`);
  if (worstLoop > 0.3) problems.push(`a loop edge is ${worstLoop.toFixed(2)} m off the truth`);
  if (sim.stuck) problems.push('the autopilot ran into a wall');
  console.log(`${problems.length ? 'FAIL' : 'ok  '} ${world.padEnd(8)} icp=${icp ? 'on ' : 'off'} ` +
    `${sim.distance.toFixed(0)} m, ${sim.kfs.length} keyframes, ${sim.loops.length} loops, ` +
    `odometry ${e.odom.toFixed(2)} m, SLAM ${e.slam.toFixed(3)} m, worst loop ${worstLoop.toFixed(3)} m, ` +
    `${Date.now() - t0} ms`);
  for (const p of problems) console.log('     ' + p);
  if (problems.length) failed += 1;
}

// Pose-graph optimizer on a square with a closing edge: the drifted chain snaps back exactly.
{
  const truth = [[0, 0, 0], [4, 0, Math.PI / 2], [4, 4, Math.PI], [0, 4, -Math.PI / 2]];
  const edges = [];
  for (let i = 0; i < 4; ++i) {
    edges.push({ i, j: (i + 1) % 4, z: Sim.between(truth[i], truth[(i + 1) % 4]), info: [100, 100, 1000] });
  }
  const poses = [[0, 0, 0], [4.3, 0.2, 1.7], [4.9, 4.6, 3.3], [0.8, 4.9, -1.2]];
  Sim.optimizePoseGraph(poses, edges, { iterations: 20 });
  const err = Math.max(...poses.map((p, n) => Math.hypot(p[0] - truth[n][0], p[1] - truth[n][1])));
  console.log(`${err < 1e-6 ? 'ok  ' : 'FAIL'} pose graph square: largest error ${err.toExponential(2)} m`);
  if (err >= 1e-6) failed += 1;
}

if (failed) {
  console.error(`${failed} check(s) failed`);
  process.exit(1);
}
