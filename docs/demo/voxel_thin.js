// Keeps the map's points within the page's point budget without losing places: instead of keeping
// every n-th point of the whole recording, keep one point per voxel. A slow walk sees the same wall
// in hundreds of scans; those repeats are what fills the budget, not new places.
//
// The voxels are taken in the odometry frame and only among the points of the same block of
// consecutive frames (BLOCK_FRAMES, about 5 s at 10 Hz): within a few seconds the odometry does not
// drift, so a voxel is one place; across blocks a revisit is kept, so loop closure can still move
// each submap's points by its own correction.
//
// When the budget is reached the page compacts the map (index.html compactPoints): the stored
// points are thinned over the whole map in the frame they are drawn in, with a voxel that grows by
// GROW until they fit, so the map covers the whole recording, a little coarser.
//
//   new VoxelSet(bits)        a set of voxel keys (open addressing; clear() is O(1))
//   voxelKey(x, y, z, inv)    the key of the voxel of size 1 / inv holding (x, y, z)
//   new LiveThinner(voxel, blockFrames).keep(x, y, z, frame) -> bool
//   thinRange(xyz, from, to, voxel, set, out, outAt) -> next outAt  (keep one point per voxel of
//     xyz[from..to), writing the kept indices to out)

export const START_VOXEL = 0.05; // metres: finer than any export (map_export voxel filters are 0.1 m+)
export const BLOCK_FRAMES = 50;
export const GROW = 1.5;
export const COMPACT_TO = 0.8; // after compaction the map uses at most this share of the budget

const AXIS = 2 ** 17; // voxels per axis before keys wrap (6.5 km at 5 cm; a wrap only merges far points)
const HALF = AXIS / 2;

export function voxelKey(x, y, z, inv) {
  const ix = ((Math.floor(x * inv) + HALF) % AXIS + AXIS) % AXIS;
  const iy = ((Math.floor(y * inv) + HALF) % AXIS + AXIS) % AXIS;
  const iz = ((Math.floor(z * inv) + HALF) % AXIS + AXIS) % AXIS;
  return ix + iy * AXIS + iz * AXIS * AXIS; // < 2^51: exact in a double
}

export class VoxelSet {
  constructor(bits = 16) {
    this.alloc(bits);
  }

  alloc(bits) {
    this.bits = bits;
    this.mask = (1 << bits) - 1;
    this.keys = new Float64Array(1 << bits);
    this.gens = new Uint32Array(1 << bits);
    this.gen = 1;
    this.size = 0;
  }

  clear() {
    this.gen += 1;
    this.size = 0;
    if (this.gen === 0xffffffff) this.alloc(this.bits);
  }

  // Adds the key; true when it was not there.
  add(key) {
    if (this.size * 2 >= this.mask) this.grow();
    const lo = key % 4294967296;
    const hi = (key - lo) / 4294967296;
    let h = (Math.imul(lo | 0, 0x9e3779b1) ^ Math.imul(hi | 0, 0x85ebca6b)) >>> 0;
    h = (h ^ (h >>> 15)) & this.mask;
    while (this.gens[h] === this.gen) {
      if (this.keys[h] === key) return false;
      h = (h + 1) & this.mask;
    }
    this.gens[h] = this.gen;
    this.keys[h] = key;
    this.size += 1;
    return true;
  }

  grow() {
    const { keys, gens, gen } = this;
    this.alloc(this.bits + 1);
    for (let i = 0; i < keys.length; i++) if (gens[i] === gen) this.add(keys[i]);
  }
}

// Points as they arrive, frame by frame.
export class LiveThinner {
  constructor(voxel = START_VOXEL, blockFrames = BLOCK_FRAMES) {
    this.set = new VoxelSet();
    this.blockFrames = blockFrames;
    this.block = -1;
    this.setVoxel(voxel);
  }

  setVoxel(voxel) {
    this.voxel = voxel;
    this.inv = 1 / voxel;
    this.set.clear();
  }

  keep(x, y, z, frame) {
    const block = Math.floor(frame / this.blockFrames);
    if (block !== this.block) {
      this.block = block;
      this.set.clear();
    }
    return this.set.add(voxelKey(x, y, z, this.inv));
  }
}

export function thinRange(xyz, from, to, voxel, set, out, outAt) {
  const inv = 1 / voxel;
  set.clear();
  let k = outAt;
  for (let i = from; i < to; i++) {
    if (set.add(voxelKey(xyz[i * 3], xyz[i * 3 + 1], xyz[i * 3 + 2], inv))) out[k++] = i;
  }
  return k;
}

// The kept indices of all n points with one voxel set for everything (a saved map, already in one
// frame): the voxel grows from START_VOXEL until at most `max` remain. n <= max keeps everything.
export function thinToFit(xyz, n, max) {
  if (n <= max) return { indices: null, voxel: 0, count: n };
  const out = new Uint32Array(n);
  const set = new VoxelSet(20);
  let voxel = START_VOXEL;
  for (;;) {
    const count = thinRange(xyz, 0, n, voxel, set, out, 0);
    if (count <= max) return { indices: out.subarray(0, count), voxel, count };
    voxel *= GROW;
  }
}
