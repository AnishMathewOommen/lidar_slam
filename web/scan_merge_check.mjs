// Checks docs/demo/scan_merge.js, which joins fast LiDAR scans (50, 100 Hz) into 0.1 s ones for the
// odometry: 50 Hz Livox clouds come out five at a time with their points' times moved onto the first
// stamp; ordinary 10 Hz sweeps, clouds without a relative time field and clouds after a gap pass as
// they are or end what is held.
//
//   node web/scan_merge_check.mjs
import { createRequire } from 'module';

const require = createRequire(import.meta.url);
const ScanMerge = require('../docs/demo/scan_merge.js');

const LIVOX = JSON.stringify([
  { name: 'offset_time', offset: 0, datatype: 6, count: 1 },
  { name: 'x', offset: 4, datatype: 7, count: 1 },
  { name: 'y', offset: 8, datatype: 7, count: 1 },
  { name: 'z', offset: 12, datatype: 7, count: 1 },
  { name: 'intensity', offset: 16, datatype: 2, count: 1 },
]);
const FLOAT_TIME = JSON.stringify([
  { name: 'x', offset: 0, datatype: 7, count: 1 },
  { name: 'y', offset: 4, datatype: 7, count: 1 },
  { name: 'z', offset: 8, datatype: 7, count: 1 },
  { name: 'time', offset: 12, datatype: 7, count: 1 },
]);

function check(ok, what) {
  if (!ok) throw new Error('scan_merge_check: ' + what);
}

// A Livox cloud of n points starting at t (s), its points evenly over `length` s; x is the point's
// index over all clouds made, so the order can be checked after joining.
let made = 0;
function livox(t, n, length) {
  const data = new Uint8Array(n * 20);
  const view = new DataView(data.buffer);
  for (let i = 0; i < n; i++) {
    view.setUint32(i * 20, Math.round((i / n) * length * 1e9), true);
    view.setFloat32(i * 20 + 4, made++, true);
  }
  const sec = Math.floor(t);
  return { kind: 'cloud', sec, nsec: Math.round((t - sec) * 1e9), n, width: n, height: 1, pointStep: 20, data, fieldsJson: LIVOX };
}
const times = (c) => {
  const v = new DataView(c.data.buffer, c.data.byteOffset, c.data.byteLength);
  return Array.from({ length: c.width }, (_, i) => v.getUint32(i * c.pointStep, true) * 1e-9);
};
const xs = (c) => {
  const v = new DataView(c.data.buffer, c.data.byteOffset, c.data.byteLength);
  return Array.from({ length: c.width }, (_, i) => v.getFloat32(i * c.pointStep + 4, true));
};

check(ScanMerge.relativeTime(JSON.parse(LIVOX)).name === 'offset_time', 'offset_time is a relative time');
check(ScanMerge.relativeTime(JSON.parse(FLOAT_TIME)) === null, 'a float time field is left alone');

// 50 Hz: twelve clouds of 0.02 s from t = 1000.99 (over a second boundary) come out as 5 + 5 + 2.
{
  const m = ScanMerge.merger(0.1);
  const out = [];
  const start = 1000.99;
  for (let k = 0; k < 12; k++) out.push(...m.push(livox(start + k * 0.02, 100, 0.02)));
  check(out.length === 2, `two full scans before the end (${out.length})`);
  out.push(...m.flush());
  check(out.length === 3, 'and the rest when flushed');
  check(out.map((c) => c.parts).join() === '5,5,2', `5, 5 and 2 clouds joined (${out.map((c) => c.parts)})`);
  check(out.map((c) => c.width).join() === '500,500,200', 'their points put together');
  check(out[0].sec === 1000 && Math.abs(out[0].nsec - 990000000) < 2, 'stamped at the first cloud');
  check(Math.abs(out[1].sec + out[1].nsec * 1e-9 - (start + 0.1)) < 1e-6, 'the second at the sixth cloud');
  for (const c of out) {
    const t = times(c);
    check(t.every((v, i) => i === 0 || v >= t[i - 1]), 'point times in order');
    check(Math.abs(t[t.length - 1] - (c.parts * 0.02 - 0.0002)) < 1e-6, `the last point at the end of the joined clouds (${t[t.length - 1]})`);
    check(Math.abs(t[100] - 0.02) < 1e-6 || c.parts === 1, 'the second cloud starts 20 ms on');
  }
  const order = out.flatMap(xs);
  check(order.every((v, i) => v === order[0] + i), 'no point lost or reordered');
}

// 10 Hz sweeps pass at once, the same objects.
{
  const m = ScanMerge.merger(0.1);
  for (let k = 0; k < 5; k++) {
    const c = livox(50 + k * 0.1, 50, 0.1);
    const out = m.push(c);
    check(out.length === 1 && out[0] === c, 'a 10 Hz sweep passes as it is');
  }
  check(m.flush().length === 0, 'nothing held');
}

// 20 Hz sweeps pass too (the doctor joins only above 30 Hz).
{
  const m = ScanMerge.merger(0.1);
  const c = livox(60, 40, 0.05);
  check(m.push(c)[0] === c, 'a 20 Hz sweep passes as it is');
}

// 100 Hz: ten at a time.
{
  const m = ScanMerge.merger(0.1);
  const out = [];
  for (let k = 0; k < 20; k++) out.push(...m.push(livox(7 + k * 0.01, 30, 0.01)));
  out.push(...m.flush());
  check(out.map((c) => c.parts).join() === '10,10', `100 Hz: 10 and 10 (${out.map((c) => c.parts)})`);
}

// A gap (scans dropped) ends what is held; so does a cloud of other fields, which passes as it is.
{
  const m = ScanMerge.merger(0.1);
  const out = [];
  out.push(...m.push(livox(20, 10, 0.02)), ...m.push(livox(20.02, 10, 0.02)));
  check(out.length === 0, 'two held');
  out.push(...m.push(livox(20.5, 10, 0.02)));
  check(out.length === 1 && out[0].parts === 2, 'a cloud 0.5 s later ends them');
  const other = { kind: 'cloud', sec: 21, nsec: 0, n: 1, width: 1, height: 1, pointStep: 16, data: new Uint8Array(16), fieldsJson: FLOAT_TIME };
  const next = m.push(other);
  check(next.length === 2 && (next[0].parts || 1) === 1 && next[1] === other, 'other fields: the held cloud, then it');
}

console.log('scan_merge OK: 50 Hz Livox clouds joined 5 at a time (100 Hz: 10), times moved onto the first stamp in order, '
  + 'no point lost; 10 Hz sweeps, float time fields and clouds after a gap pass or end what is held');
