// Gradient-boosted decision trees for telling several kinds apart (multi-class, softmax), small
// enough to learn in a page from the pieces a person has named: each round adds, for each kind, a
// shallow tree fitted to how far the current guesses are from the names (Newton steps, as XGBoost
// and LightGBM do). Pure JavaScript, the same result every time for the same examples:
// web/segments_check.mjs runs it in Node.
//
// A model is plain JSON ({kinds, features, base, rate, trees}), so it can be saved, opened again
// and used on another map.

export const BOOSTING_DEFAULTS = {
  rounds: 80,
  rate: 0.15,      // each tree's part
  depth: 4,
  minLeaf: 2,      // examples in a leaf, at least
  lambda: 1,       // keeps the leaves' values small where they have few examples
  bins: 32,        // split points tried for each feature: its quantiles
};

// rows: arrays of numbers (one per feature); names: the kind of each row (strings).
export function trainBoosting(rows, names, options = {}) {
  const o = { ...BOOSTING_DEFAULTS, ...options };
  const kinds = [...new Set(names)].sort();
  const K = kinds.length, n = rows.length, F = rows.length ? rows[0].length : 0;
  const y = names.map((s) => kinds.indexOf(s));
  // The kinds' shares to start from.
  const base = kinds.map((_, k) => Math.log((y.filter((v) => v === k).length + 1) / (n + K)));
  const score = rows.map(() => base.slice());
  // Split points: each feature's quantiles among the rows.
  const cuts = [];
  for (let f = 0; f < F; f++) {
    const v = [...new Set(rows.map((r) => r[f]))].sort((a, b) => a - b);
    const c = [];
    if (v.length <= o.bins) for (let i = 1; i < v.length; i++) c.push((v[i - 1] + v[i]) / 2);
    else for (let b = 1; b < o.bins; b++) {
      const i = Math.floor((b * v.length) / o.bins);
      c.push((v[i - 1] + v[i]) / 2);
    }
    cuts.push([...new Set(c)]);
  }
  const trees = [];
  if (K < 2) return { kinds, features: options.features || null, base, rate: o.rate, trees };
  const all = rows.map((_, i) => i);
  for (let round = 0; round < o.rounds; round++) {
    const prob = score.map(softmax);
    const roundTrees = [];
    for (let k = 0; k < K; k++) {
      const g = new Float64Array(n), h = new Float64Array(n);
      for (let i = 0; i < n; i++) {
        const p = prob[i][k];
        g[i] = p - (y[i] === k ? 1 : 0);
        h[i] = Math.max(p * (1 - p), 1e-6);
      }
      const tree = [];
      grow(tree, all, 0, rows, g, h, cuts, o);
      roundTrees.push(tree);
      for (let i = 0; i < n; i++) score[i][k] += o.rate * leaf(tree, rows[i]);
    }
    trees.push(roundTrees);
  }
  return { kinds, features: options.features || null, base, rate: o.rate, trees };
}

// One tree, as a flat list of nodes: {f, t, l, r} (feature, threshold, left and right node: below
// the threshold goes left) or {v} (a leaf's value).
function grow(tree, idx, depth, rows, g, h, cuts, o) {
  const me = tree.length;
  tree.push(null);
  let G = 0, H = 0;
  for (const i of idx) { G += g[i]; H += h[i]; }
  const value = -G / (H + o.lambda);
  if (depth >= o.depth || idx.length < 2 * o.minLeaf) { tree[me] = { v: value }; return me; }
  const parentGain = (G * G) / (H + o.lambda);
  let best = null;
  for (let f = 0; f < cuts.length; f++) {
    const c = cuts[f];
    if (!c.length) continue;
    // Sums of g and h below each cut.
    const gs = new Float64Array(c.length + 1), hs = new Float64Array(c.length + 1), ns = new Int32Array(c.length + 1);
    for (const i of idx) {
      const b = bucket(c, rows[i][f]);
      gs[b] += g[i]; hs[b] += h[i]; ns[b]++;
    }
    let gl = 0, hl = 0, nl = 0;
    for (let b = 0; b < c.length; b++) {
      gl += gs[b]; hl += hs[b]; nl += ns[b];
      const nr = idx.length - nl;
      if (nl < o.minLeaf || nr < o.minLeaf) continue;
      const gr = G - gl, hr = H - hl;
      const gain = (gl * gl) / (hl + o.lambda) + (gr * gr) / (hr + o.lambda) - parentGain;
      if (gain > 1e-9 && (!best || gain > best.gain)) best = { gain, f, t: c[b] };
    }
  }
  if (!best) { tree[me] = { v: value }; return me; }
  const left = [], right = [];
  for (const i of idx) (rows[i][best.f] < best.t ? left : right).push(i);
  const l = grow(tree, left, depth + 1, rows, g, h, cuts, o);
  const r = grow(tree, right, depth + 1, rows, g, h, cuts, o);
  tree[me] = { f: best.f, t: best.t, l, r };
  return me;
}

// The cut bucket of a value: the number of cuts at or below it.
function bucket(cuts, v) {
  let lo = 0, hi = cuts.length;
  while (lo < hi) { const m = (lo + hi) >> 1; if (cuts[m] <= v) lo = m + 1; else hi = m; }
  return lo;
}

function leaf(tree, row) {
  let node = tree[0];
  while (node.v === undefined) node = tree[row[node.f] < node.t ? node.l : node.r];
  return node.v;
}

function softmax(s) {
  const m = Math.max(...s);
  const e = s.map((v) => Math.exp(v - m));
  const sum = e.reduce((a, b) => a + b, 0);
  return e.map((v) => v / sum);
}

// A row's chances of each kind: {kind, chance, chances: {kind: chance}}.
export function predictBoosting(model, row) {
  const s = model.base.slice();
  for (const round of model.trees) round.forEach((tree, k) => { s[k] += model.rate * leaf(tree, row); });
  const p = model.kinds.length < 2 ? [1] : softmax(s);
  let best = 0;
  for (let k = 1; k < p.length; k++) if (p[k] > p[best]) best = k;
  const chances = {};
  model.kinds.forEach((kind, k) => { chances[kind] = p[k]; });
  return { kind: model.kinds[best], chance: p[best], chances };
}
