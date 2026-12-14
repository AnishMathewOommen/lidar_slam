// Runs the page's map-quality check (web/map_quality_web.cpp in the backend module) in Node.js on
// a synthetic scene: a floor, two walls and scattered clutter, with small noise. Writes the points
// (points.f32), the report (report.yaml) and checks the per-point patch thickness the page colours
// by. web-demo.yml compares report.yaml with the native build of the same file
// (-DMAP_QUALITY_WEB_MAIN), byte for byte.
//
//   node web/map_quality_check.js BACKEND_NODE.js OUT_DIR
'use strict';
const fs = require('fs');
const path = require('path');

const [modulePath, out] = process.argv.slice(2);
if (!out) { console.error('usage: node web/map_quality_check.js BACKEND_NODE.js OUT_DIR'); process.exit(2); }
let seed = 7;
const rand = () => { seed = (seed * 16807) % 2147483647; return seed / 2147483647; };
const noise = (s) => (rand() + rand() + rand() - 1.5) * s;
const pts = [];
for (let i = 0; i < 60000; i++) pts.push(rand() * 20, rand() * 20, noise(0.02));          // floor
for (let i = 0; i < 30000; i++) pts.push(rand() * 20, noise(0.02), rand() * 4);           // wall y=0
for (let i = 0; i < 30000; i++) pts.push(noise(0.04), rand() * 20, rand() * 4);           // rougher wall x=0
for (let i = 0; i < 20000; i++) pts.push(5 + rand() * 10, 5 + rand() * 10, rand() * 2);   // clutter
const xyz = new Float32Array(pts);
fs.writeFileSync(path.join(out, 'points.f32'), Buffer.from(xyz.buffer));

(async () => {
  const B = await require(path.resolve(modulePath))();
  const ptr = B._malloc(xyz.length * 4);
  B.HEAPF32.set(xyz, ptr / 4);
  const n = B._quality_compute(xyz.length / 3, ptr, 0.1);
  if (n <= 0) throw new Error('quality_compute failed');
  const yaml = B.UTF8ToString(B._quality_report_yaml());
  fs.writeFileSync(path.join(out, 'report.yaml'), yaml);
  const values = B.HEAPF32.subarray(B._quality_values() / 4, B._quality_values() / 4 + n);
  const points = B.HEAPF32.subarray(B._quality_points() / 4, B._quality_points() / 4 + n * 3);
  // The floor and the y=0 wall are thin planes, the x=0 wall thicker, the clutter mostly off-plane.
  const median = (a) => { const s = [...a].sort((x, y) => x - y); return s.length ? s[s.length >> 1] : NaN; };
  const group = (pred) => { const v = []; for (let i = 0; i < n; i++) if (values[i] >= 0 && pred(points[i * 3], points[i * 3 + 1], points[i * 3 + 2])) v.push(values[i]); return v; };
  const floor = median(group((x, y, z) => Math.abs(z) < 0.1 && x > 1 && y > 1 && !(x > 5 && x < 15 && y > 5 && y < 15)));
  const thin = median(group((x, y, z) => Math.abs(y) < 0.1 && z > 0.2 && x > 1));
  const thick = median(group((x, y, z) => Math.abs(x) < 0.2 && z > 0.2 && y > 1));
  let planar = 0;
  for (let i = 0; i < n; i++) if (values[i] >= 0) planar += 1;
  const coverage = Number(/planar_coverage: ([\d.]+)/.exec(yaml)[1]);
  const failures = [];
  if (!(floor < 0.02 && thin < 0.02)) failures.push(`thin planes: floor ${floor}, wall ${thin}`);
  if (!(thick > thin * 1.5)) failures.push(`rough wall ${thick} not thicker than ${thin}`);
  if (Math.abs(planar / n - coverage) > 1e-6) failures.push(`planar points ${planar}/${n}, report coverage ${coverage}`);
  process.stdout.write(yaml);
  if (failures.length) { console.error(failures.join('\n')); process.exit(1); }
  console.log(`map quality OK: ${n} points, thickness floor ${floor.toFixed(4)} / wall ${thin.toFixed(4)} / rough wall ${thick.toFixed(4)} m`);
})().catch((e) => { console.error(e); process.exit(1); });
