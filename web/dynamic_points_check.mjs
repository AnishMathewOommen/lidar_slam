// Checks the page's dynamic-point finder (docs/demo/dynamic_points.js) on the cases of the
// CloudAnalyzer tests it was ported from (rust/crates/ca-core/src/dynamic.rs): an object that
// stood in one scan only is dynamic and the wall behind it is not; flat ground between a sparse
// LiDAR's rings is not dynamic once beams that passed above it stop counting; a parked object
// every scan sees stays. Also: a LiDAR mounted off the base frame gives the same answer, and the
// scans fed one by one (VisibilityStream) give the same flags as all at once.
//
//   node web/dynamic_points_check.mjs
import {
  VISIBILITY_DEFAULTS, RangeImage, VisibilityStream, compose, invert, judgePoints, rigid,
} from '../docs/demo/dynamic_points.js';

const failures = [];
const check = (ok, what) => { if (!ok) failures.push(what); };
const IDENTITY_Q = [0, 0, 0, 1];
const pose = (x, y, z) => [x, y, z, ...IDENTITY_Q];
const applyRigid = (a, p) => [0, 1, 2].map((i) => a.r[i * 3] * p[0] + a.r[i * 3 + 1] * p[1] + a.r[i * 3 + 2] * p[2] + a.t[i]);

// Scans in their own frame -> one map-frame array per scan.
const toMap = (poses, scans) => scans.map((s, k) => {
  const m = rigid(poses[k]);
  return Float32Array.from(s.flatMap((p) => applyRigid(m, p)));
});
// All scans' flags, judging scan k against its neighbours (as dynamic.rs dynamic_points).
function flagsOf(poses, scans, params = VISIBILITY_DEFAULTS) {
  const mapScans = toMap(poses, scans);
  const toScan = poses.map((p) => invert(rigid(p)));
  const images = scans.map((s) => new RangeImage(Float32Array.from(s.flat()), s.length, params));
  return mapScans.map((pts, k) => {
    const neighbours = [];
    for (let j = Math.max(0, k - params.window); j <= Math.min(scans.length - 1, k + params.window); j++) {
      if (j !== k) neighbours.push({ toScan: toScan[j], image: images[j] });
    }
    return judgePoints(pts, 0, pts.length / 3, toScan[k], neighbours, params);
  });
}
const countOf = (flags) => flags.reduce((a, f) => a + f.reduce((b, v) => b + v, 0), 0);

// A wall 20 m ahead (x = 20).
const wall = () => {
  const out = [];
  for (let y = -40; y <= 40; y++) for (let z = -10; z <= 10; z++) out.push([20, y * 0.5, z * 0.2]);
  return out;
};
const box = () => {
  const out = [];
  for (let y = -8; y <= 8; y++) for (let z = -4; z <= 4; z++) out.push([10, y * 0.12, z * 0.12]);
  return out;
};

// 1. A passing object: in the middle of five scans a box 10 m ahead hides part of the wall.
{
  const poses = [0, 1, 2, 3, 4].map((k) => pose(0, k * 0.2, 0));
  const middle = wall().filter((p) => Math.abs(p[1]) > 2 || Math.abs(p[2]) > 1);
  const firstObject = middle.length;
  middle.push(...box());
  const scans = [0, 1, 2, 3, 4].map((k) => (k === 2 ? middle : wall()));
  const flags = flagsOf(poses, scans);
  const moving = flags[2].subarray(firstObject);
  const still = flags[2].subarray(0, firstObject);
  const movingCount = moving.reduce((a, v) => a + v, 0);
  const stillCount = still.reduce((a, v) => a + v, 0);
  check(movingCount * 10 >= moving.length * 9, `passing object: ${movingCount} / ${moving.length} dynamic`);
  check(stillCount * 100 <= still.length, `wall behind it: ${stillCount} / ${still.length} dynamic`);
  check(flags[0].every((v) => !v), 'a scan of the wall only has dynamic points');

  // The same with a LiDAR mounted 1 m up and turned 90 deg about z in the base frame.
  const lidarToBase = [0.3, -0.2, 1.0, 0, 0, Math.SQRT1_2, Math.SQRT1_2];
  const mount = rigid(lidarToBase);
  const basePoses = poses.map((p) => {
    const base = compose(rigid(p), invert(mount));  // base = lidar x mount^-1
    // back to x y z q: rotation about z by -90 deg composed with identity
    return { base, p };
  });
  const stream = new VisibilityStream(VISIBILITY_DEFAULTS, lidarToBase);
  const mapScans = toMap(poses, scans);
  basePoses.forEach(({ base }, k) => {
    // base pose as x y z q (rotation is -90 deg about z)
    const yaw = Math.atan2(base.r[3], base.r[0]);
    stream.add(k, mapScans[k], 0, mapScans[k].length / 3, [...base.t, 0, 0, Math.sin(yaw / 2), Math.cos(yaw / 2)]);
  });
  const mounted = stream.judge(2, mapScans[2], 0, mapScans[2].length / 3);
  check(mounted.every((v, i) => v === flags[2][i]), 'LiDAR off the base frame: flags differ');
}

// 2. Flat ground seen by a 32-beam LiDAR 1.8 m up, rings 1.33 deg apart, from poses 2 m apart.
{
  const poses = [0, 1, 2, 3, 4, 5, 6].map((k) => pose(k * 2, 0, 0));
  const scans = poses.map(() => {
    const pts = [];
    for (let ring = 0; ring < 24; ring++) {
      const el = ((-30.67 + 1.333 * ring) * Math.PI) / 180;
      const range = 1.8 / -Math.sin(el);
      for (let k = 0; k < 360; k++) {
        const az = (k * Math.PI) / 180;
        pts.push([range * Math.cos(el) * Math.cos(az), range * Math.cos(el) * Math.sin(az), range * Math.sin(el)]);
      }
    }
    return pts;
  });
  const plain = countOf(flagsOf(poses, scans, { ...VISIBILITY_DEFAULTS, elevationToleranceDeg: 0, objectLink: 0 }));
  const tolerant = countOf(flagsOf(poses, scans, { ...VISIBILITY_DEFAULTS, objectLink: 0 }));
  check(plain > 100, `sparse ground without the elevation check: ${plain} dynamic, expected > 100`);
  check(tolerant === 0, `sparse ground with the elevation check: ${tolerant} dynamic, expected 0`);
}

// 3. A parked object every scan sees stays.
{
  const poses = [0, 1, 2, 3, 4].map((k) => pose(0, k * 0.2, 0));
  const world = [...wall(), ...box()];
  const scans = poses.map((p) => {
    const back = invert(rigid(p));
    return world.map((q) => applyRigid(back, q));
  });
  const n = countOf(flagsOf(poses, scans));
  check(n === 0, `parked object: ${n} dynamic points`);
}

// 4. The stream, scans fed one by one and each judged once `window` more have come, against
// judging all at once (window 2).
{
  const params = { ...VISIBILITY_DEFAULTS, window: 2 };
  const poses = [0, 1, 2, 3, 4, 5, 6].map((k) => pose(0, k * 0.3, 0));
  const scans = poses.map((_, k) => (k === 3 ? [...wall(), ...box()] : wall()));
  const whole = flagsOf(poses, scans, params);
  const mapScans = toMap(poses, scans);
  const stream = new VisibilityStream(params);
  const streamed = [];
  for (let f = 0; f < scans.length; f++) {
    stream.add(f, mapScans[f], 0, mapScans[f].length / 3, poses[f]);
    const g = f - params.window;
    if (g >= 0) streamed[g] = stream.judge(g, mapScans[g], 0, mapScans[g].length / 3);
  }
  for (let g = scans.length - params.window; g < scans.length; g++) streamed[g] = stream.judge(g, mapScans[g], 0, mapScans[g].length / 3);
  check(streamed.every((f, k) => f.length === whole[k].length && f.every((v, i) => v === whole[k][i])), 'stream and whole differ');
  check(stream.scans.size <= 2 * params.window + 1, `stream keeps ${stream.scans.size} scans`);
  check(countOf(whole) > 0, 'stream case found nothing dynamic');

  // 5. The page keeps only some of a scan's points: judged on the full scan, every kept point gets
  // the flag its full-scan twin has.
  const stream2 = new VisibilityStream(params);
  for (let f = 0; f < scans.length; f++) stream2.add(f, mapScans[f], 0, mapScans[f].length / 3, poses[f]);
  const all = mapScans[3];
  const keptIdx = [];
  for (let i = 0; i < all.length / 3; i += 3) keptIdx.push(i);
  const kept = Float32Array.from(keptIdx.flatMap((i) => [all[i * 3], all[i * 3 + 1], all[i * 3 + 2]]));
  const subset = stream2.judge(3, kept, 0, keptIdx.length);
  check(keptIdx.every((i, k) => subset[k] === whole[3][i]), 'kept subset: flags differ from the full scan');
  check(subset.reduce((a, v) => a + v, 0) > 0, 'kept subset: nothing dynamic');
}

if (failures.length) {
  console.error(failures.join('\n'));
  process.exit(1);
}
console.log('dynamic points: passing object found, wall, sparse ground and parked object kept, stream = whole');
