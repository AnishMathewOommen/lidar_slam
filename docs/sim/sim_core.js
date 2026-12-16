// Copyright 2026 Sasaki
// SPDX-License-Identifier: BSD-2-Clause
//
// A 2D LiDAR SLAM simulator for teaching: a robot drives through a floor plan, a simulated
// 2D LiDAR and noisy wheel odometry feed a scan-to-map ICP frontend (point-to-line), keyframes
// go into a pose graph, loop closures are found by registering a keyframe against an old
// one, and the graph is optimized with Gauss-Newton (preconditioned conjugate gradient).
// It is a sketch of the same pipeline as lidar_slam (frontend odometry + graph_based_slam
// backend), in 2D and in plain JavaScript, so it runs anywhere: the page and Node.js.
(function (root) {
  'use strict';

  const DEG = Math.PI / 180;
  const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));

  // ---------- SE(2)
  function compose(a, b) {
    const c = Math.cos(a[2]);
    const s = Math.sin(a[2]);
    return [a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2])];
  }
  function inverse(a) {
    const c = Math.cos(a[2]);
    const s = Math.sin(a[2]);
    return [-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]];
  }
  const between = (a, b) => compose(inverse(a), b);

  // ---------- random numbers (seeded, so a run can be repeated)
  function mulberry32(seed) {
    let a = seed >>> 0;
    return function () {
      a = (a + 0x6d2b79f5) | 0;
      let t = Math.imul(a ^ (a >>> 15), 1 | a);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }
  function gaussian(rand) {
    let spare = null;
    return function () {
      if (spare !== null) {
        const v = spare;
        spare = null;
        return v;
      }
      let u;
      let v;
      let s;
      do {
        u = rand() * 2 - 1;
        v = rand() * 2 - 1;
        s = u * u + v * v;
      } while (s >= 1 || s === 0);
      const m = Math.sqrt((-2 * Math.log(s)) / s);
      spare = v * m;
      return u * m;
    };
  }

  // ---------- worlds: wall segments [x1, y1, x2, y2] and a waypoint loop for the autopilot
  function box(segs, x0, y0, x1, y1) {
    segs.push([x0, y0, x1, y0], [x1, y0, x1, y1], [x1, y1, x0, y1], [x0, y1, x0, y0]);
  }

  const PRESETS = {
    office() {
      const s = [];
      box(s, 0, 0, 30, 20);
      box(s, 5, 5, 25, 15);
      // Cabinets, door frames and alcoves, so the scans have corners to lock onto.
      for (const x of [6, 13, 21]) box(s, x, 0, x + 1, 0.7);
      for (const x of [8, 16, 23]) box(s, x, 19.3, x + 1, 20);
      for (const y of [8, 12.5]) box(s, 0, y, 0.7, y + 1);
      for (const y of [6.5, 13]) box(s, 29.3, y, 30, y + 1.2);
      box(s, 9, 4.4, 10, 5);
      box(s, 17, 4.4, 18.5, 5);
      box(s, 12, 15, 13, 15.6);
      box(s, 20, 15, 21, 15.6);
      box(s, 4.4, 9, 5, 10.5);
      box(s, 25, 11, 25.6, 12);
      box(s, 21.8, 0.9, 22.3, 1.4);
      return { segs: s, waypoints: [[2.5, 2.5], [27.5, 2.5], [27.5, 17.5], [2.5, 17.5]] };
    },
    corridor() {
      // Two 2 m wide, 56 m long featureless corridors joined at their ends: along each
      // corridor the scans see only two parallel walls, and scan matching is degenerate.
      const s = [];
      box(s, 0, 0, 60, 8);
      box(s, 2, 2, 58, 6);
      return { segs: s, waypoints: [[1, 1], [59, 1], [59, 7], [1, 7]] };
    },
    eight() {
      const s = [];
      box(s, 0, 0, 44, 22);
      box(s, 5, 5, 19, 17);
      box(s, 25, 5, 39, 17);
      const rand = mulberry32(8);
      const bumps = [
        [5, 19, 0, 'x', 0],  // bottom wall (y = 0)
        [25, 39, 0, 'x', 0],
        [5, 19, 22, 'x', 1],  // top wall (y = 22)
        [25, 39, 22, 'x', 1],
        [5, 19, 5, 'x', 1],  // blocks' bottom sides (seen from below)
        [25, 39, 5, 'x', 1],
        [5, 19, 17, 'x', 0],  // blocks' top sides
        [25, 39, 17, 'x', 0],
      ];
      for (const [a, b, at, , below] of bumps) {
        for (let x = a + 1 + rand() * 2; x < b - 1.5; x += 3 + rand() * 3) {
          const w = 0.5 + rand() * 0.8;
          const d = 0.4 + rand() * 0.4;
          if (below) box(s, x, at - d, x + w, at);
          else box(s, x, at, x + w, at + d);
        }
      }
      for (const y of [7, 13]) box(s, 0, y, 0.6, y + 1);
      for (const y of [9, 14]) box(s, 43.4, y, 44, y + 0.8);
      return {
        segs: s,
        waypoints: [[2.5, 2.5], [22, 2.5], [22, 19.5], [41.5, 19.5], [41.5, 2.5], [22, 2.5], [22, 19.5],
          [2.5, 19.5]],
      };
    },
    pillars() {
      const s = [];
      box(s, 0, 0, 30, 30);
      const rand = mulberry32(3);
      let placed = 0;
      for (let k = 0; k < 400 && placed < 45; ++k) {
        const x = 1.5 + rand() * 27;
        const y = 1.5 + rand() * 27;
        const r = Math.hypot(x - 15, y - 15);
        if (Math.abs(r - 10) < 1.6) continue;
        const h = 0.2 + rand() * 0.25;
        box(s, x - h, y - h, x + h, y + h);
        ++placed;
      }
      const wps = [];
      for (let k = 0; k < 16; ++k) {
        const a = (k / 16) * 2 * Math.PI;
        wps.push([15 + 10 * Math.cos(a), 15 + 10 * Math.sin(a)]);
      }
      return { segs: s, waypoints: wps };
    },
  };

  function worldBounds(segs) {
    let x0 = Infinity;
    let y0 = Infinity;
    let x1 = -Infinity;
    let y1 = -Infinity;
    for (const g of segs) {
      x0 = Math.min(x0, g[0], g[2]);
      y0 = Math.min(y0, g[1], g[3]);
      x1 = Math.max(x1, g[0], g[2]);
      y1 = Math.max(y1, g[1], g[3]);
    }
    if (!isFinite(x0)) return [0, 0, 20, 20];
    return [x0, y0, x1, y1];
  }

  // ---------- sensor
  function castRay(segs, ox, oy, dx, dy, maxRange) {
    let best = maxRange;
    for (let k = 0; k < segs.length; ++k) {
      const g = segs[k];
      const ex = g[2] - g[0];
      const ey = g[3] - g[1];
      const den = dx * ey - dy * ex;
      if (Math.abs(den) < 1e-12) continue;
      const wx = g[0] - ox;
      const wy = g[1] - oy;
      const t = (wx * ey - wy * ex) / den;
      if (t <= 0.05 || t >= best) continue;
      const u = (wx * dy - wy * dx) / den;
      if (u >= 0 && u <= 1) best = t;
    }
    return best;
  }

  function distToSegment(px, py, g) {
    const ex = g[2] - g[0];
    const ey = g[3] - g[1];
    const l2 = ex * ex + ey * ey;
    let t = l2 > 0 ? ((px - g[0]) * ex + (py - g[1]) * ey) / l2 : 0;
    t = clamp(t, 0, 1);
    return Math.hypot(px - g[0] - t * ex, py - g[1] - t * ey);
  }

  // ---------- small linear algebra
  function eig2(a, b, c) {
    // Eigen decomposition of [[a, b], [b, c]]: {lmin, lmax, v: eigenvector of lmin}.
    const tr = a + c;
    const disc = Math.sqrt(Math.max(0, ((a - c) * (a - c)) / 4 + b * b));
    const lmin = tr / 2 - disc;
    const lmax = tr / 2 + disc;
    let vx = b;
    let vy = lmin - a;
    if (Math.abs(vx) + Math.abs(vy) < 1e-12) {
      vx = lmin - c;
      vy = b;
    }
    if (Math.abs(vx) + Math.abs(vy) < 1e-12) {
      vx = a <= c ? 1 : 0;
      vy = a <= c ? 0 : 1;
    }
    const n = Math.hypot(vx, vy);
    return { lmin, lmax, vx: vx / n, vy: vy / n };
  }

  function solve3(H, g) {
    // Solve H x = g for symmetric 3x3 H (row-major array of 9) by Gaussian elimination.
    const m = [
      [H[0], H[1], H[2], g[0]],
      [H[3], H[4], H[5], g[1]],
      [H[6], H[7], H[8], g[2]],
    ];
    for (let c = 0; c < 3; ++c) {
      let p = c;
      for (let r = c + 1; r < 3; ++r) if (Math.abs(m[r][c]) > Math.abs(m[p][c])) p = r;
      [m[c], m[p]] = [m[p], m[c]];
      if (Math.abs(m[c][c]) < 1e-15) return [0, 0, 0];
      for (let r = 0; r < 3; ++r) {
        if (r === c) continue;
        const f = m[r][c] / m[c][c];
        for (let k = c; k < 4; ++k) m[r][k] -= f * m[c][k];
      }
    }
    return [m[0][3] / m[0][0], m[1][3] / m[1][1], m[2][3] / m[2][2]];
  }

  function inv3(M) {
    const [a, b, c, d, e, f, g, h, i] = M;
    const A = e * i - f * h;
    const B = -(d * i - f * g);
    const C = d * h - e * g;
    const det = a * A + b * B + c * C;
    if (Math.abs(det) < 1e-300) return [1, 0, 0, 0, 1, 0, 0, 0, 1];
    const k = 1 / det;
    return [
      A * k, -(b * i - c * h) * k, (b * f - c * e) * k,
      B * k, (a * i - c * g) * k, -(a * f - c * d) * k,
      C * k, -(a * h - b * g) * k, (a * e - b * d) * k,
    ];
  }

  // ---------- keyframe point cloud: points with line normals estimated along the scan
  function scanFeatures(scan) {
    const n = scan.length;
    const pts = [];
    const nrm = [];
    for (let i = 0; i < n; ++i) {
      const p = scan[i];
      if (!p) continue;
      const r = Math.hypot(p[0], p[1]);
      const thr = Math.max(0.3, r * 0.06);
      let sx = 0;
      let sy = 0;
      const nb = [];
      for (let k = -3; k <= 3; ++k) {
        const q = scan[(i + k + n) % n];
        if (!q || Math.hypot(q[0] - p[0], q[1] - p[1]) > thr) continue;
        nb.push(q);
        sx += q[0];
        sy += q[1];
      }
      if (nb.length < 4) continue;
      const mx = sx / nb.length;
      const my = sy / nb.length;
      let cxx = 0;
      let cxy = 0;
      let cyy = 0;
      for (const q of nb) {
        const dx = q[0] - mx;
        const dy = q[1] - my;
        cxx += dx * dx;
        cxy += dx * dy;
        cyy += dy * dy;
      }
      const e = eig2(cxx, cxy, cyy);
      if (e.lmin > 0.15 * e.lmax) continue;  // not on a line: a corner or clutter
      let nx = e.vx;
      let ny = e.vy;
      if (nx * p[0] + ny * p[1] > 0) {
        nx = -nx;
        ny = -ny;
      }
      pts.push(p[0], p[1]);
      nrm.push(nx, ny);
    }
    return { pts, nrm };
  }

  // ---------- spatial hash of map points (world frame) for nearest-neighbour search
  const CELL = 0.5;
  const cellKey = (ix, iy) => (ix + 32768) * 65536 + (iy + 32768);

  function buildGrid(kfs, poseOf) {
    const xs = [];
    const ys = [];
    const nxs = [];
    const nys = [];
    const cells = new Map();
    for (const kf of kfs) {
      const T = poseOf(kf);
      const c = Math.cos(T[2]);
      const s = Math.sin(T[2]);
      for (let k = 0; k < kf.pts.length; k += 2) {
        const px = kf.pts[k];
        const py = kf.pts[k + 1];
        const x = T[0] + c * px - s * py;
        const y = T[1] + s * px + c * py;
        const idx = xs.length;
        xs.push(x);
        ys.push(y);
        nxs.push(c * kf.nrm[k] - s * kf.nrm[k + 1]);
        nys.push(s * kf.nrm[k] + c * kf.nrm[k + 1]);
        const key = cellKey(Math.floor(x / CELL), Math.floor(y / CELL));
        let list = cells.get(key);
        if (!list) cells.set(key, (list = []));
        list.push(idx);
      }
    }
    return { xs, ys, nxs, nys, cells, size: xs.length };
  }

  function nearest(grid, x, y, gate) {
    const ix = Math.floor(x / CELL);
    const iy = Math.floor(y / CELL);
    const R = Math.ceil(gate / CELL);
    let best = -1;
    let bd = gate * gate;
    for (let dx = -R; dx <= R; ++dx) {
      for (let dy = -R; dy <= R; ++dy) {
        const list = grid.cells.get(cellKey(ix + dx, iy + dy));
        if (!list) continue;
        for (let k = 0; k < list.length; ++k) {
          const i = list[k];
          const ex = grid.xs[i] - x;
          const ey = grid.ys[i] - y;
          const d2 = ex * ex + ey * ey;
          if (d2 < bd) {
            bd = d2;
            best = i;
          }
        }
      }
    }
    return best;
  }

  // ---------- point-to-line ICP (Gauss-Newton, Huber weights). src: flat [x, y, ...] robot frame
  function icp(src, grid, init, gates, itersPerGate) {
    const x = init.slice();
    let H = null;
    let inliers = 0;
    let used = 0;
    let sse = 0;
    for (const gate of gates) {
      for (let it = 0; it < itersPerGate; ++it) {
        const c = Math.cos(x[2]);
        const s = Math.sin(x[2]);
        H = [0, 0, 0, 0, 0, 0, 0, 0, 0];
        const g = [0, 0, 0];
        inliers = 0;
        used = 0;
        sse = 0;
        for (let k = 0; k < src.length; k += 2) {
          const px = src[k];
          const py = src[k + 1];
          const wx = c * px - s * py + x[0];
          const wy = s * px + c * py + x[1];
          const q = nearest(grid, wx, wy, gate);
          if (q < 0) continue;
          const nx = grid.nxs[q];
          const ny = grid.nys[q];
          const r = nx * (wx - grid.xs[q]) + ny * (wy - grid.ys[q]);
          const J0 = nx;
          const J1 = ny;
          const J2 = nx * (-s * px - c * py) + ny * (c * px - s * py);
          const kH = Math.max(0.05, gate * 0.25);
          const w = Math.abs(r) < kH ? 1 : kH / Math.abs(r);
          H[0] += w * J0 * J0;
          H[1] += w * J0 * J1;
          H[2] += w * J0 * J2;
          H[4] += w * J1 * J1;
          H[5] += w * J1 * J2;
          H[8] += w * J2 * J2;
          g[0] -= w * J0 * r;
          g[1] -= w * J1 * r;
          g[2] -= w * J2 * r;
          ++used;
          if (Math.abs(r) < 0.08 && Math.hypot(wx - grid.xs[q], wy - grid.ys[q]) < 0.3) {
            ++inliers;
            sse += r * r;
          }
        }
        H[3] = H[1];
        H[6] = H[2];
        H[7] = H[5];
        if (used < 10) break;
        // Damping keeps directions the scan cannot observe where the prior put them.
        const lambda = 1e-6 * (H[0] + H[4] + H[8]) + 1e-9;
        const Hd = H.slice();
        Hd[0] += lambda;
        Hd[4] += lambda;
        Hd[8] += lambda;
        const dx = solve3(Hd, g);
        x[0] += dx[0];
        x[1] += dx[1];
        x[2] = wrap(x[2] + dx[2]);
        if (Math.abs(dx[0]) + Math.abs(dx[1]) < 1e-4 && Math.abs(dx[2]) < 1e-5) break;
      }
    }
    const total = src.length / 2;
    let degeneracy = 0;
    let weakAxis = [1, 0];
    if (H) {
      const e = eig2(H[0], H[1], H[4]);
      degeneracy = e.lmax > 0 ? e.lmin / e.lmax : 0;
      weakAxis = [e.vx, e.vy];
    }
    return {
      pose: x,
      fitness: total ? inliers / total : 0,
      rmse: inliers ? Math.sqrt(sse / inliers) : Infinity,
      used,
      degeneracy,
      weakAxis,
    };
  }

  // ---------- 2D pose-graph optimization: Gauss-Newton, linear systems by block-Jacobi PCG
  function optimizePoseGraph(poses, edges, opts) {
    const N = poses.length;
    const maxIters = (opts && opts.iterations) || 8;
    let lastCost = 0;
    let gnIters = 0;
    for (let it = 0; it < maxIters; ++it) {
      ++gnIters;
      const D = new Float64Array(9 * N);
      const b = new Float64Array(3 * N);
      const offMap = new Map();
      let cost = 0;
      for (const e of edges) {
        const xi = poses[e.i];
        const xj = poses[e.j];
        const z = e.z;
        const ci = Math.cos(xi[2]);
        const si = Math.sin(xi[2]);
        const cz = Math.cos(z[2]);
        const sz = Math.sin(z[2]);
        const dx = xj[0] - xi[0];
        const dy = xj[1] - xi[1];
        const rx = ci * dx + si * dy;
        const ry = -si * dx + ci * dy;
        const ux = rx - z[0];
        const uy = ry - z[1];
        const err = [cz * ux + sz * uy, -sz * ux + cz * uy, wrap(xj[2] - xi[2] - z[2])];
        const cc = Math.cos(xi[2] + z[2]);
        const ss = Math.sin(xi[2] + z[2]);
        const A = [-cc, -ss, cz * ry - sz * rx, ss, -cc, -sz * ry - cz * rx, 0, 0, -1];
        const B = [cc, ss, 0, -ss, cc, 0, 0, 0, 1];
        const w = e.info;
        cost += w[0] * err[0] * err[0] + w[1] * err[1] * err[1] + w[2] * err[2] * err[2];
        // Accumulate J^T W J blocks and J^T W e.
        const blocks = [[e.i, A], [e.j, B]];
        for (const [n, J] of blocks) {
          for (let r = 0; r < 3; ++r) {
            let acc = 0;
            for (let k = 0; k < 3; ++k) acc += J[k * 3 + r] * w[k] * err[k];
            b[3 * n + r] += acc;
            for (let c = 0; c < 3; ++c) {
              let h = 0;
              for (let k = 0; k < 3; ++k) h += J[k * 3 + r] * w[k] * J[k * 3 + c];
              D[9 * n + 3 * r + c] += h;
            }
          }
        }
        const [lo, Jl, hi, Jh] = e.i < e.j ? [e.i, A, e.j, B] : [e.j, B, e.i, A];
        const key = lo * N + hi;
        let M = offMap.get(key);
        if (!M) offMap.set(key, (M = { a: lo, c: hi, m: new Float64Array(9) }));
        for (let r = 0; r < 3; ++r) {
          for (let c = 0; c < 3; ++c) {
            let h = 0;
            for (let k = 0; k < 3; ++k) h += Jl[k * 3 + r] * w[k] * Jh[k * 3 + c];
            M.m[3 * r + c] += h;
          }
        }
      }
      lastCost = cost;
      // Anchor the first pose.
      D[0] += 1e8;
      D[4] += 1e8;
      D[8] += 1e8;
      const off = Array.from(offMap.values());
      const Pinv = [];
      for (let n = 0; n < N; ++n) Pinv.push(inv3(Array.from(D.subarray(9 * n, 9 * n + 9))));
      const matvec = (x, y) => {
        for (let n = 0; n < N; ++n) {
          const o = 9 * n;
          const p = 3 * n;
          y[p] = D[o] * x[p] + D[o + 1] * x[p + 1] + D[o + 2] * x[p + 2];
          y[p + 1] = D[o + 3] * x[p] + D[o + 4] * x[p + 1] + D[o + 5] * x[p + 2];
          y[p + 2] = D[o + 6] * x[p] + D[o + 7] * x[p + 1] + D[o + 8] * x[p + 2];
        }
        for (const { a, c, m } of off) {
          const pa = 3 * a;
          const pc = 3 * c;
          y[pa] += m[0] * x[pc] + m[1] * x[pc + 1] + m[2] * x[pc + 2];
          y[pa + 1] += m[3] * x[pc] + m[4] * x[pc + 1] + m[5] * x[pc + 2];
          y[pa + 2] += m[6] * x[pc] + m[7] * x[pc + 1] + m[8] * x[pc + 2];
          y[pc] += m[0] * x[pa] + m[3] * x[pa + 1] + m[6] * x[pa + 2];
          y[pc + 1] += m[1] * x[pa] + m[4] * x[pa + 1] + m[7] * x[pa + 2];
          y[pc + 2] += m[2] * x[pa] + m[5] * x[pa + 1] + m[8] * x[pa + 2];
        }
      };
      const precond = (r, z) => {
        for (let n = 0; n < N; ++n) {
          const P = Pinv[n];
          const p = 3 * n;
          z[p] = P[0] * r[p] + P[1] * r[p + 1] + P[2] * r[p + 2];
          z[p + 1] = P[3] * r[p] + P[4] * r[p + 1] + P[5] * r[p + 2];
          z[p + 2] = P[6] * r[p] + P[7] * r[p + 1] + P[8] * r[p + 2];
        }
      };
      // PCG on H dx = -b.
      const M3 = 3 * N;
      const dxv = new Float64Array(M3);
      const r = new Float64Array(M3);
      for (let k = 0; k < M3; ++k) r[k] = -b[k];
      const z = new Float64Array(M3);
      precond(r, z);
      const p = Float64Array.from(z);
      const Ap = new Float64Array(M3);
      let rz = 0;
      let bnorm = 0;
      for (let k = 0; k < M3; ++k) {
        rz += r[k] * z[k];
        bnorm += r[k] * r[k];
      }
      const tol = 1e-20 * Math.max(bnorm, 1e-30);
      const maxCg = Math.max(200, 4 * N);
      for (let k = 0; k < maxCg; ++k) {
        matvec(p, Ap);
        let pAp = 0;
        for (let q = 0; q < M3; ++q) pAp += p[q] * Ap[q];
        if (pAp <= 0) break;
        const alpha = rz / pAp;
        let rr = 0;
        for (let q = 0; q < M3; ++q) {
          dxv[q] += alpha * p[q];
          r[q] -= alpha * Ap[q];
          rr += r[q] * r[q];
        }
        if (rr < tol) break;
        precond(r, z);
        let rzNew = 0;
        for (let q = 0; q < M3; ++q) rzNew += r[q] * z[q];
        const beta = rzNew / rz;
        rz = rzNew;
        for (let q = 0; q < M3; ++q) p[q] = z[q] + beta * p[q];
      }
      let maxStep = 0;
      for (let n = 0; n < N; ++n) {
        poses[n][0] += dxv[3 * n];
        poses[n][1] += dxv[3 * n + 1];
        poses[n][2] = wrap(poses[n][2] + dxv[3 * n + 2]);
        maxStep = Math.max(maxStep, Math.abs(dxv[3 * n]), Math.abs(dxv[3 * n + 1]), Math.abs(dxv[3 * n + 2]));
      }
      if (maxStep < 1e-4) break;
    }
    return { cost: lastCost, iterations: gnIters };
  }

  // ---------- the simulator
  const DEFAULTS = {
    seed: 1,
    dt: 0.1,  // LiDAR at 10 Hz
    speed: 1.2,  // m/s, autopilot
    beams: 360,
    maxRange: 15,
    rangeNoise: 0.02,  // m (1 sigma)
    transNoise: 0.02,  // odometry: fraction of distance (1 sigma)
    rotNoise: 0.5 * DEG,  // odometry: rad per metre (1 sigma)
    yawBias: 0.3 * DEG,  // odometry: systematic yaw drift, rad per metre
    icp: true,
    loops: true,
    loopRadius: 6,  // m, search radius around the current estimate
    kfDist: 1.0,
    kfAngle: 20 * DEG,
    localKfs: 12,
    robotRadius: 0.25,
  };

  class Simulator {
    constructor(params) {
      this.p = Object.assign({}, DEFAULTS, params || {});
      this.world = { segs: [], waypoints: [] };
      this.reset();
    }

    loadPreset(name) {
      const w = PRESETS[name]();
      this.world = { segs: w.segs, waypoints: w.waypoints };
      this.reset();
    }

    startPose() {
      const wp = this.world.waypoints;
      if (wp.length >= 2) return [wp[0][0], wp[0][1], Math.atan2(wp[1][1] - wp[0][1], wp[1][0] - wp[0][0])];
      if (wp.length === 1) return [wp[0][0], wp[0][1], 0];
      const b = worldBounds(this.world.segs);
      return [(b[0] + b[2]) / 2, (b[1] + b[3]) / 2, 0];
    }

    reset(startPose) {
      this.rand = mulberry32(this.p.seed);
      this.gauss = gaussian(this.rand);
      const start = startPose || this.startPose();
      this.gt = start.slice();
      this.odom = start.slice();
      this.est = start.slice();
      this.time = 0;
      this.distance = 0;
      this.wpIdx = 1;
      this.kfs = [];
      this.edges = [];
      this.loops = [];
      this.loopTries = 0;
      this.gtTraj = [start.slice()];
      this.odomTraj = [start.slice()];
      this.scan = null;
      this.localGrid = null;
      this.degeneracy = 1;
      this.weakAxis = [1, 0];
      this.fitness = 1;
      this.pendingSlip = 0;
      this.lastOptMs = 0;
      this.version = 0;  // bumps whenever keyframe poses change (for cached drawing)
      this.lastLoopKf = -1000;
      this.stuck = false;
      this.lastControl = { v: 0, w: 0 };
    }

    slip(yaw) {
      this.pendingSlip += yaw;
    }

    autopilot() {
      const wp = this.world.waypoints;
      if (wp.length < 2) return { v: 0, w: 0 };
      let t = wp[this.wpIdx % wp.length];
      if (Math.hypot(t[0] - this.gt[0], t[1] - this.gt[1]) < 0.6) {
        this.wpIdx += 1;
        t = wp[this.wpIdx % wp.length];
      }
      const err = wrap(Math.atan2(t[1] - this.gt[1], t[0] - this.gt[0]) - this.gt[2]);
      const w = clamp(2.5 * err, -1.2, 1.2);
      const v = this.p.speed * Math.pow(Math.max(0, Math.cos(err)), 4);
      return { v, w };
    }

    collides(x, y) {
      for (const g of this.world.segs) if (distToSegment(x, y, g) < this.p.robotRadius) return true;
      return false;
    }

    simulateScan(pose) {
      const n = Math.max(8, Math.round(this.p.beams));
      const scan = new Array(n);
      for (let i = 0; i < n; ++i) {
        const a = -Math.PI + (i * 2 * Math.PI) / n;
        const wa = pose[2] + a;
        const r = castRay(this.world.segs, pose[0], pose[1], Math.cos(wa), Math.sin(wa), this.p.maxRange);
        if (r >= this.p.maxRange) {
          scan[i] = null;
          continue;
        }
        const rn = r + this.gauss() * this.p.rangeNoise;
        scan[i] = [rn * Math.cos(a), rn * Math.sin(a)];
      }
      return scan;
    }

    // One LiDAR period. control: {v, w} for manual driving, or null for the autopilot.
    step(control) {
      const p = this.p;
      const dt = p.dt;
      const u = control || this.autopilot();
      this.lastControl = u;
      // Ground-truth motion along an arc.
      const th = u.w * dt;
      const arc = Math.abs(u.w) < 1e-9 ? [u.v * dt, 0, 0]
        : [(u.v / u.w) * Math.sin(th), (u.v / u.w) * (1 - Math.cos(th)), th];
      let next = compose(this.gt, arc);
      this.stuck = false;
      if (this.collides(next[0], next[1])) {
        next = [this.gt[0], this.gt[1], wrap(this.gt[2] + th)];
        this.stuck = true;
      }
      const d = between(this.gt, next);
      this.gt = next;
      const dl = Math.hypot(d[0], d[1]);
      this.distance += dl;
      this.time += dt;
      // Wheel odometry: noise grows with distance, plus a yaw bias (e.g. unequal wheel radii).
      const g = this.gauss;
      const nd = [
        d[0] + g() * p.transNoise * dl,
        d[1] + g() * p.transNoise * 0.3 * dl,
        d[2] + g() * (p.rotNoise * dl + 0.02 * Math.abs(d[2])) + p.yawBias * dl + this.pendingSlip,
      ];
      this.pendingSlip = 0;
      this.odom = compose(this.odom, nd);
      // LiDAR scan at the true pose.
      const scan = this.simulateScan(this.gt);
      this.scan = scan;
      // Frontend: predict with odometry, correct by scan-to-map registration.
      const pred = compose(this.est, nd);
      const src = [];
      for (let i = 0; i < scan.length; i += 2) if (scan[i]) src.push(scan[i][0], scan[i][1]);
      let usedIcp = false;
      if (p.icp && this.localGrid && this.localGrid.size > 30 && src.length > 20) {
        const res = icp(src, this.localGrid, pred, [0.8, 0.4, 0.25], 5);
        this.degeneracy = res.degeneracy;
        this.weakAxis = res.weakAxis;
        this.fitness = res.fitness;
        if (res.fitness > 0.25 && Math.hypot(res.pose[0] - pred[0], res.pose[1] - pred[1]) < 1.0) {
          this.est = res.pose;
          usedIcp = true;
        } else {
          this.est = pred;
        }
      } else {
        this.est = pred;
        if (!p.icp) {
          this.degeneracy = 1;
          this.fitness = 0;
        }
      }
      // Trajectories for drawing.
      const lastG = this.gtTraj[this.gtTraj.length - 1];
      if (Math.hypot(lastG[0] - this.gt[0], lastG[1] - this.gt[1]) > 0.1) {
        this.gtTraj.push(this.gt.slice());
        this.odomTraj.push(this.odom.slice());
      }
      // Keyframes.
      const last = this.kfs[this.kfs.length - 1];
      if (!last || Math.hypot(this.est[0] - last.pose[0], this.est[1] - last.pose[1]) > p.kfDist ||
        Math.abs(wrap(this.est[2] - last.pose[2])) > p.kfAngle) {
        this.addKeyframe(scan, src, usedIcp);
      }
    }

    addKeyframe(scan, src, usedIcp) {
      const f = scanFeatures(scan);
      const kf = {
        id: this.kfs.length,
        pose: this.est.slice(),
        odom: this.odom.slice(),
        gt: this.gt.slice(),
        pts: f.pts,
        nrm: f.nrm,
        src,
        dist: this.distance,
      };
      const prev = this.kfs[this.kfs.length - 1];
      this.kfs.push(kf);
      if (prev) {
        const z = between(prev.pose, kf.pose);
        const info = usedIcp ? [400, 400, 1 / (0.5 * DEG) ** 2] : [100, 100, 1 / (2 * DEG) ** 2];
        this.edges.push({ i: prev.id, j: kf.id, z, info, loop: false });
      }
      if (this.p.loops) this.detectLoop(kf);
      this.rebuildLocalMap();
      this.version += 1;
    }

    rebuildLocalMap() {
      const from = Math.max(0, this.kfs.length - this.p.localKfs);
      this.localGrid = buildGrid(this.kfs.slice(from), (k) => k.pose);
    }

    detectLoop(kf) {
      if (kf.id - this.lastLoopKf < 3) return;
      let best = null;
      let bestD = this.p.loopRadius;
      for (const old of this.kfs) {
        if (kf.dist - old.dist < 15) break;
        const d = Math.hypot(old.pose[0] - kf.pose[0], old.pose[1] - kf.pose[1]);
        if (d < bestD) {
          bestD = d;
          best = old;
        }
      }
      if (!best) return;
      this.loopTries += 1;
      const near = this.kfs.slice(Math.max(0, best.id - 3), best.id + 4)
        .filter((k) => kf.dist - k.dist >= 15);
      const grid = buildGrid(near, (k) => k.pose);
      if (grid.size < 50) return;
      // Coarse-to-fine registration from the drifted estimate. Accumulated yaw drift is what
      // usually stops a loop from closing, so the coarse pass tries headings up to 25 degrees
      // off, on every other point; the best one is refined with all of them.
      const coarseSrc = kf.src.filter((v, k) => k % 4 < 2);
      let coarse = null;
      for (const dyaw of [0, 5, -5, 10, -10, 15, -15, 20, -20, 25, -25]) {
        const init = [kf.pose[0], kf.pose[1], wrap(kf.pose[2] + dyaw * DEG)];
        const r = icp(coarseSrc, grid, init, [2.0, 1.0], 4);
        if (!coarse || r.fitness > coarse.fitness) coarse = r;
        if (r.fitness > 0.7) break;
      }
      const res = icp(kf.src, grid, coarse.pose, [0.7, 0.4, 0.25], 6);
      const shift = Math.hypot(res.pose[0] - kf.pose[0], res.pose[1] - kf.pose[1]);
      const turn = Math.abs(wrap(res.pose[2] - kf.pose[2]));
      // A corridor corner matches itself turned by 90 or 180 degrees: a correction that large
      // is not drift, it is the wrong place.
      if (res.fitness < 0.6 || res.rmse > 0.05 || res.degeneracy < 0.08 || shift > this.p.loopRadius ||
        turn > 30 * DEG) {
        return;
      }
      const z = between(best.pose, res.pose);
      this.edges.push({ i: best.id, j: kf.id, z, info: [400, 400, 1 / (0.5 * DEG) ** 2], loop: true });
      this.loops.push({ i: best.id, j: kf.id });
      this.lastLoopKf = kf.id;
      this.optimize();
    }

    optimize() {
      if (this.kfs.length < 2) return;
      const t0 = Date.now();
      const lastKf = this.kfs[this.kfs.length - 1];
      const rel = between(lastKf.pose, this.est);
      const poses = this.kfs.map((k) => k.pose.slice());
      optimizePoseGraph(poses, this.edges, { iterations: 10 });
      this.kfs.forEach((k, n) => {
        k.pose = poses[n];
      });
      this.est = compose(lastKf.pose, rel);
      this.lastOptMs = Date.now() - t0;
      this.version += 1;
    }

    // Root-mean-square position error over keyframes: SLAM poses and raw odometry.
    errors() {
      let es = 0;
      let eo = 0;
      for (const k of this.kfs) {
        es += (k.pose[0] - k.gt[0]) ** 2 + (k.pose[1] - k.gt[1]) ** 2;
        eo += (k.odom[0] - k.gt[0]) ** 2 + (k.odom[1] - k.gt[1]) ** 2;
      }
      const n = Math.max(1, this.kfs.length);
      return { slam: Math.sqrt(es / n), odom: Math.sqrt(eo / n) };
    }
  }

  const api = {
    DEG,
    PRESETS,
    DEFAULTS,
    Simulator,
    compose,
    inverse,
    between,
    wrap,
    worldBounds,
    distToSegment,
    icp,
    buildGrid,
    scanFeatures,
    optimizePoseGraph,
  };
  if (typeof module !== 'undefined' && module.exports) module.exports = api;
  else root.LidarSim = api;
})(typeof globalThis !== 'undefined' ? globalThis : this);
