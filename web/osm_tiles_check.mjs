// Checks the page's OpenStreetMap tile placement (docs/demo/osm_tiles.js): for maps of several
// sizes about Tokyo Station, the chosen tiles must cover the map (with its padding), stay within
// the tile budget, tile the ground without gaps or overlaps (neighbours share edges), and the tile
// under the origin must be the slippy-map tile of the origin's latitude/longitude.
//
//   node web/osm_tiles_check.mjs
import { tilesForBounds } from '../docs/demo/osm_tiles.js';

const origin = { latitude: 35.681236, longitude: 139.767125, altitude: 40 };
const failures = [];
for (const size of [20, 200, 2000, 20000]) {
  const bounds = { minE: -size * 0.3, maxE: size * 0.7, minN: -size * 0.6, maxN: size * 0.4 };
  const tiles = tilesForBounds(origin, bounds, { maxTiles: 64 });
  const z = tiles[0].z;
  if (tiles.length > 64) failures.push(`${size} m: ${tiles.length} tiles`);
  const west = Math.min(...tiles.map((t) => t.west));
  const east = Math.max(...tiles.map((t) => t.east));
  const south = Math.min(...tiles.map((t) => t.south));
  const north = Math.max(...tiles.map((t) => t.north));
  if (west > bounds.minE || east < bounds.maxE || south > bounds.minN || north < bounds.maxN) {
    failures.push(`${size} m: tiles ${west},${east},${south},${north} do not cover the map`);
  }
  const byKey = new Map(tiles.map((t) => [`${t.x},${t.y}`, t]));
  for (const t of tiles) {
    const right = byKey.get(`${t.x + 1},${t.y}`);
    const below = byKey.get(`${t.x},${t.y + 1}`);
    if (right && Math.abs(right.west - t.east) > 1e-6) failures.push(`${size} m: gap/overlap east of ${t.x},${t.y}`);
    if (below && Math.abs(below.north - t.south) > 1e-6) failures.push(`${size} m: gap/overlap south of ${t.x},${t.y}`);
    if (!(t.east > t.west && t.north > t.south)) failures.push(`${size} m: tile ${t.x},${t.y} is not oriented east/north`);
  }
  const ox = Math.floor((origin.longitude + 180) / 360 * 2 ** z);
  const r = origin.latitude * Math.PI / 180;
  const oy = Math.floor((1 - Math.log(Math.tan(r) + 1 / Math.cos(r)) / Math.PI) / 2 * 2 ** z);
  const under = tiles.find((t) => t.west <= 0 && t.east > 0 && t.south <= 0 && t.north > 0);
  if (!under || under.x !== ox || under.y !== oy) failures.push(`${size} m: the tile under the origin is not ${z}/${ox}/${oy}`);
  console.log(`${size} m map: zoom ${z}, ${tiles.length} tiles`);
}
if (failures.length) { console.error(failures.join('\n')); process.exit(1); }
console.log('OSM tiles OK');
