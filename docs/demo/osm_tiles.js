// OpenStreetMap tiles under a georeferenced map: which slippy-map tiles (Web Mercator, z/x/y)
// cover the map's east-north extent about its GNSS origin, and where each tile's corners land in
// that east-north frame (georef.js), so the page can lay them on the ground of the 3D view.
// Tiles come from tile.openstreetmap.org (https://operations.osmfoundation.org/policies/tiles/):
// a few dozen per map, loaded only when the user turns the overlay on, with the attribution shown.

import { enuToGeodetic, geodeticToEnu } from './georef.js';

export const TILE_URL = (z, x, y) => `https://tile.openstreetmap.org/${z}/${x}/${y}.png`;
export const ATTRIBUTION = '© OpenStreetMap contributors';

const lonToX = (lon, z) => ((lon + 180) / 360) * 2 ** z;
const latToY = (lat, z) => {
  const r = lat * Math.PI / 180;
  return (1 - Math.log(Math.tan(r) + 1 / Math.cos(r)) / Math.PI) / 2 * 2 ** z;
};
const xToLon = (x, z) => x / 2 ** z * 360 - 180;
const yToLat = (y, z) => Math.atan(Math.sinh(Math.PI * (1 - 2 * y / 2 ** z))) * 180 / Math.PI;

// The tiles covering bounds { minE, maxE, minN, maxN } (metres about origin { latitude,
// longitude }), padded by `pad` of its size, at the finest zoom (<= maxZoom) that needs at most
// maxTiles tiles. Each tile: { z, x, y, url, west, east, south, north } with the edges in metres.
export function tilesForBounds(origin, bounds, { maxTiles = 64, maxZoom = 19, pad = 0.15 } = {}) {
  const padE = (bounds.maxE - bounds.minE) * pad + 10;
  const padN = (bounds.maxN - bounds.minN) * pad + 10;
  const [south, west] = enuToGeodetic(bounds.minE - padE, bounds.minN - padN, origin);
  const [north, east] = enuToGeodetic(bounds.maxE + padE, bounds.maxN + padN, origin);
  for (let z = maxZoom; z >= 1; z--) {
    const x0 = Math.floor(lonToX(west, z));
    const x1 = Math.floor(lonToX(east, z));
    const y0 = Math.floor(latToY(north, z));
    const y1 = Math.floor(latToY(south, z));
    if ((x1 - x0 + 1) * (y1 - y0 + 1) > maxTiles && z > 1) continue;
    const tiles = [];
    for (let x = x0; x <= x1; x++) {
      for (let y = y0; y <= y1; y++) {
        const [w, n] = geodeticToEnu(yToLat(y, z), xToLon(x, z), 0, { ...origin, altitude: 0 });
        const [e, s] = geodeticToEnu(yToLat(y + 1, z), xToLon(x + 1, z), 0, { ...origin, altitude: 0 });
        tiles.push({ z, x, y, url: TILE_URL(z, x, y), west: w, east: e, south: s, north: n });
      }
    }
    return tiles;
  }
  return [];
}
