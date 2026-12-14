// Writes a small random map and trajectory with the browser demo's encoders
// (docs/demo/map_export.js) into OUT_DIR, for checking with other readers (web/README.md).
//
//   node web/map_export_check.mjs OUT_DIR
import { writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { autowareMapFiles, encodeLas, encodePcd, encodePly, encodeTum, voxelDownsample, zipFiles } from '../docs/demo/map_export.js';

const out = process.argv[2];
if (!out) { console.error('usage: node web/map_export_check.mjs OUT_DIR'); process.exit(2); }
let seed = 1;
const rand = () => { seed = (seed * 16807) % 2147483647; return seed / 2147483647; };
const points = new Float32Array(3000 * 3);
for (let i = 0; i < points.length; i++) points[i] = (rand() - 0.5) * 200 + (i % 3 === 2 ? 5 : 1000);
points[30] = NaN;  // non-finite points are dropped
writeFileSync(join(out, 'points.f32'), Buffer.from(points.buffer));
writeFileSync(join(out, 'map.pcd'), encodePcd(points));
writeFileSync(join(out, 'map.ply'), encodePly(points));
writeFileSync(join(out, 'map.las'), encodeLas(points));
writeFileSync(join(out, 'map_voxel.pcd'), encodePcd(voxelDownsample(points, 20)));
writeFileSync(join(out, 'trajectory.tum'), encodeTum(new Float64Array([1.5, 2.5]), new Float64Array([1, 2, 3, 0, 0, 0, 1, 4, 5, 6, 0, 0, 0.7071068, 0.7071068])));
// The Autoware map of a cloud around the origin (negative cell corners, points on cell edges).
const around = new Float32Array(20000 * 3);
for (let i = 0; i < around.length; i++) around[i] = (rand() - 0.5) * 130 - (i % 3 === 0 ? 10.5 : 0);
around.set([-40, -20, 1, -0.01, 19.99, 0, 0, 0, 0], 0);
writeFileSync(join(out, 'around.f32'), Buffer.from(around.buffer));
writeFileSync(join(out, 'autoware_map.zip'), zipFiles(autowareMapFiles(around), 'lidarslam_autoware_map'));
console.log('wrote', out);
