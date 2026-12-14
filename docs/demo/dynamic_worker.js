// Finds the moving objects of a run off the page's main thread (dynamic_points.js): the page sends
// every scan's full point cloud and pose as it gets them, and gets back, per judged scan, the
// points of its moving objects (map frame). The page marks its own points of that scan within
// VISIBILITY_DEFAULTS.objectLink of them (nearObjects), which is what VisibilityStream.judge
// answers, wherever thinning has since moved them in its arrays.
//
//   { type: 'start', params, lidarToBase }
//   { type: 'scans', scans: [{ f, points, pose }], last }  judges the scans up to `last`
//   { type: 'end' }                                        judges the rest
// -> { type: 'objects', frames: [{ f, points }] } (scans with an object only), { type: 'done' }
import { VisibilityStream } from './dynamic_points.js';

let stream = null;
let next = 0;     // the next scan to judge
let added = -1;   // the last scan added

function judge(last) {
  const frames = [];
  const transfer = [];
  for (const end = Math.min(last, added) + 1; next < end; next++) {
    const points = stream.objects(next);
    if (!points.length) continue;
    frames.push({ f: next, points });
    transfer.push(points.buffer);
  }
  if (frames.length) self.postMessage({ type: 'objects', frames }, transfer);
}

self.onmessage = (event) => {
  const m = event.data;
  if (m.type === 'start') {
    stream = new VisibilityStream(m.params, m.lidarToBase);
    next = 0;
    added = -1;
  } else if (m.type === 'scans') {
    for (const s of m.scans) {
      stream.add(s.f, s.points, 0, s.points.length / 3, s.pose);
      added = Math.max(added, s.f);
    }
    judge(m.last);
  } else if (m.type === 'end') {
    judge(Infinity);
    self.postMessage({ type: 'done' });
  }
};
