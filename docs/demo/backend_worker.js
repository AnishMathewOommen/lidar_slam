// The graph_based_slam backend (slam_backend.js, web/build_wasm_backend.sh: submaps, loop closure,
// pose-graph optimization) in a worker of its own, so it runs in parallel with the odometry in
// slam_worker.js. The odometry worker sends every output frame (time, pose, deskewed points in
// the odometry frame) over a MessagePort, in order; this worker hands them to the backend one by one
// exactly as a single worker would, so the results are the same, and acknowledges each frame so the
// odometry stays at most a bounded number of frames ahead. To the page it reports each frame's
// submap, new submaps and, after an optimization, the whole graph.
//
//   page -> { type: 'start', port, backendParamsUrl | backendParams }
//   port <- { type: 'frames', frames: [{ time, pose (Float64Array 7), points (Float32Array) }] } ...
//           { type: 'end' }
//   port -> { type: 'ack', processed }
//   page <- { type: 'frames', first, submapIds, newSubmaps, submaps, time, backendMs },
//           { type: 'graph', ... }, { type: 'backend-done', backendMs }, { type: 'error', message }
//
// Once the graph exists (during the run or after it), the page can edit its loops: reject one (by
// its index in the graph's list) or ask for one between two submaps (registered and added if the
// registration converges). Each edit that changes the graph sends the graph again, marked edit.
//   page -> { type: 'reject-loop', index } | { type: 'add-loop', a, b }
//   page <- { type: 'graph', ..., edit: true }, then
//           { type: 'loop-edit', action, result (1 done, 0 did not converge, -1 not a valid pair),
//             fitness, correction (m) }
//
// It also runs the map-quality check (web/map_quality_web.cpp: graph_based_slam's
// map_quality_metrics.hpp, as map_quality_report) on the page's map, with or without a run:
//   page -> { type: 'quality', points (Float32Array), downsample }
//   page <- { type: 'quality', yaml, points (Float32Array), values (Float32Array: patch thickness
//            per point, -1 off planes), ms }
//
// When the page is cross-origin isolated (coi-sw.js), the worker loads the multi-threaded build
// (slam_backend_mt.js, build_wasm_backend.sh --threads: NDT's per-point loop on a thread pool, with
// the same results as the single-threaded one) if the site has it; the page learns which from
// { type: 'backend-info', threads } on start.
/* global importScripts, createBackendModule */
const threaded = self.crossOriginIsolated === true && typeof SharedArrayBuffer === 'function';
let threads = 1;
if (threaded) {
  try {
    importScripts('slam_backend_mt.js');
    threads = Math.max(1, Math.min(8, navigator.hardwareConcurrency || 1));
  } catch (err) {
    threads = 1;
  }
}
if (threads === 1) importScripts('slam_backend.js');

// Views of the module's memory. Taken afresh each time: in the multi-threaded build another thread
// can grow the (shared) memory, which leaves the module's own HEAP* views short.
const heap = (B, Type) => new Type(B.wasmMemory ? B.wasmMemory.buffer : B.HEAPU8.buffer);

// The pose of a backend call (7 doubles: x y z qx qy qz qw) as a copy.
const pose7 = (B, ptr) => Array.from(heap(B, Float64Array).subarray(ptr / 8, ptr / 8 + 7));

let modulePromise = null;
// The threaded build's own workers load the module script again; in a worker the module cannot
// tell its URL itself.
const backendModule = () => modulePromise || (modulePromise = createBackendModule(threads > 1
  ? { mainScriptUrlOrBlob: new URL('slam_backend_mt.js', self.location.href).href } : {}));

self.onmessage = (event) => {
  if (event.data.type === 'start') start(event.data).catch(fail);
  if (event.data.type === 'quality') quality(event.data).catch(fail);
  if (event.data.type === 'reject-loop' || event.data.type === 'add-loop') editLoops(event.data).catch(fail);
};

async function editLoops(msg) {
  const B = await backendModule();
  const result = msg.type === 'reject-loop' ? B._backend_reject_loop(msg.index) : B._backend_add_loop(msg.a, msg.b);
  if (result < -1) throw new Error(`${msg.type} failed`);
  // Read before postGraph, which reuses the backend's pose buffer.
  const r = B._backend_last_registration() / 8;
  const f64 = heap(B, Float64Array);
  const [fitness, correction] = [f64[r], f64[r + 1]];
  if (result === 1) postGraph(B, true);
  self.postMessage({ type: 'loop-edit', action: msg.type, result, fitness, correction });
}

async function quality(msg) {
  const B = await backendModule();
  const t0 = performance.now();
  const ptr = B._malloc(msg.points.length * 4);
  heap(B, Float32Array).set(msg.points, ptr / 4);
  const n = B._quality_compute(msg.points.length / 3, ptr, msg.downsample);
  B._free(ptr);
  if (n < 0) throw new Error('quality_compute failed');
  const yaml = B.UTF8ToString(B._quality_report_yaml());
  const f32 = heap(B, Float32Array);
  const points = f32.slice(B._quality_points() / 4, B._quality_points() / 4 + n * 3);
  const values = f32.slice(B._quality_values() / 4, B._quality_values() / 4 + n);
  self.postMessage({ type: 'quality', yaml, points, values, ms: performance.now() - t0 }, [points.buffer, values.buffer]);
}
function fail(e) {
  self.postMessage({ type: 'error', message: String(e && e.message || e), code: e && e.code });
}

async function start(msg) {
  const [B, params] = await Promise.all([backendModule(),
    msg.backendParams || fetch(msg.backendParamsUrl).then((r) => r.text())]);
  if (!B.ccall('backend_create', 'number', ['string'], [params])) throw new Error('backend_create failed');
  self.postMessage({ type: 'backend-info', threads });
  const posePtr = B._malloc(7 * 8);
  let pointsCap = 0;
  let pointsPtr = 0;
  let processed = 0;
  let backendMs = 0;
  const port = msg.port;
  port.onmessage = (e) => {
    try {
      const m = e.data;
      if (m.type === 'end') {
        self.postMessage({ type: 'backend-done', backendMs });
        return;
      }
      const submapIds = new Int32Array(m.frames.length);
      let newSubmaps = [];
      let reported = 0;  // frames of this batch already reported to the page
      const report = (upTo, time) => {
        self.postMessage({
          type: 'frames', first: processed - (upTo - reported), submapIds: submapIds.slice(reported, upTo),
          newSubmaps, submaps: B._backend_submap_count(), time, backendMs,
        });
        reported = upTo;
        newSubmaps = [];
      };
      m.frames.forEach((f, k) => {
        const b0 = performance.now();
        const n = f.points.length / 3;
        if (f.points.length > pointsCap) {
          if (pointsCap) B._free(pointsPtr);
          pointsCap = f.points.length;
          pointsPtr = B._malloc(pointsCap * 4);
        }
        heap(B, Float32Array).set(f.points, pointsPtr / 4);
        heap(B, Float64Array).set(f.pose, posePtr / 8);
        const status = B._backend_add_frame(f.time, posePtr, n, pointsPtr);
        if (status < 0) throw new Error('backend_add_frame failed');
        const submap = B._backend_submap_count() - 1;
        submapIds[k] = submap;
        if (status >= 1) {
          newSubmaps.push({
            id: submap, odometry: pose7(B, B._backend_submap_odometry_pose(submap)),
            optimized: pose7(B, B._backend_submap_optimized_pose(submap)),
          });
        }
        backendMs += performance.now() - b0;
        processed += 1;
        // An optimization moves every submap: report the frames so far, then the new graph.
        if (status === 2 || k === m.frames.length - 1) report(k + 1, f.time);
        if (status === 2) postGraph(B);
      });
      port.postMessage({ type: 'ack', processed });
    } catch (err) {
      fail(err);
    }
  };
}

// Every submap's odometry and optimized pose and the loop edges (pairs, fitness, whether the user
// added it, how the search found it, how far it moves its two submaps from the odometry), after an
// optimization.
function postGraph(B, edit = false) {
  const count = B._backend_submap_count();
  const odometry = new Float64Array(count * 7);
  const optimized = new Float64Array(count * 7);
  for (let i = 0; i < count; i++) {
    odometry.set(pose7(B, B._backend_submap_odometry_pose(i)), i * 7);
    optimized.set(pose7(B, B._backend_submap_optimized_pose(i)), i * 7);
  }
  const loops = new Int32Array(B._backend_loop_count() * 2);
  for (let i = 0; i < loops.length / 2; i++) {
    const pair = B._backend_loop_pair(i) / 4;
    const i32 = heap(B, Int32Array);
    loops[i * 2] = i32[pair];
    loops[i * 2 + 1] = i32[pair + 1];
  }
  const fitness = new Float64Array(loops.length / 2);
  const manual = new Uint8Array(loops.length / 2);
  const source = new Int8Array(loops.length / 2);  // 0 distance, 1 ScanContext, -1 the user's
  const correction = new Float64Array(loops.length);  // per loop: metres, degrees
  for (let i = 0; i < fitness.length; i++) {
    fitness[i] = B._backend_loop_fitness(i);
    manual[i] = B._backend_loop_manual(i);
    source[i] = B._backend_loop_source(i);
    const c = B._backend_loop_correction(i) / 8;
    const f64 = heap(B, Float64Array);
    correction[i * 2] = f64[c];
    correction[i * 2 + 1] = f64[c + 1];
  }
  self.postMessage({
    type: 'graph', odometry, optimized, loops, fitness, manual, source, correction, edit,
    optimizations: B._backend_optimization_count(),
  }, [odometry.buffer, optimized.buffer, loops.buffer, fitness.buffer, manual.buffer, source.buffer, correction.buffer]);
}
