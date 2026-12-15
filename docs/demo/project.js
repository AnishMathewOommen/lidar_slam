// A project: the work on a map saved in one zip to be opened again later (or by someone else) and
// carried on. It holds the map as edited (map.pcd, in the map's own frame), the trajectory
// (trajectory.tum), the other map opened to compare (compare.pcd) and the page's state
// (lidarslam_project.json): where the map is on the globe, the ground control points and their
// picks, the measured points, the section line, the wall plan's edits by hand, the objects' names, the tools' settings. The undo history of the edits
// is not kept: the map is saved as edited. Pure JavaScript: web/project_check.mjs runs it in Node.
//
//   projectZip({ map, trajectory: { times, poses (7 per pose) } | null, compare | null, state }) -> zip bytes
//   readProject(bytes) -> { state, map, trajectory: { times, positions, poses }, compare } | null (not a project)

import { encodePcd, encodeTum, zipFiles } from './map_export.js';
import { parsePcd, zipEntryList } from './map_import.js';

export const PROJECT_FORMAT = 'lidarslam-project';
export const PROJECT_VERSION = 1;
export const PROJECT_FILE = 'lidarslam_project.json';
const FOLDER = 'lidarslam_project';

export function projectZip({ map, trajectory = null, compare = null, state = {} }) {
  const enc = new TextEncoder();
  const json = { format: PROJECT_FORMAT, version: PROJECT_VERSION, ...state };
  const files = [
    { name: PROJECT_FILE, bytes: enc.encode(JSON.stringify(json, null, 1)) },
    // 32-bit, as the page keeps the points: read back exactly.
    { name: 'map.pcd', bytes: encodePcd(map, { precision: 'float' }) },
  ];
  if (trajectory && trajectory.times.length) files.push({ name: 'trajectory.tum', bytes: encodeTum(trajectory.times, trajectory.poses) });
  if (compare && compare.length) files.push({ name: 'compare.pcd', bytes: encodePcd(compare, { precision: 'float' }) });
  return zipFiles(files, FOLDER);
}

// A zip's entry by its name's end, or null.
async function entry(bytes, entries, name) {
  const e = entries.find((x) => x.name === name || x.name.endsWith(`/${name}`));
  if (!e) return null;
  const raw = bytes.subarray(e.dataOffset, e.dataOffset + e.compressedSize);
  if (e.method === 0) return raw;
  if (e.method !== 8) throw new Error(`${e.name}: zip method ${e.method} is not supported`);
  const stream = new Blob([raw]).stream().pipeThrough(new DecompressionStream('deflate-raw'));
  return new Uint8Array(await new Response(stream).arrayBuffer());
}

export async function readProject(bytes) {
  let entries;
  try { entries = zipEntryList(bytes); } catch (e) { return null; }
  const jsonBytes = await entry(bytes, entries, PROJECT_FILE);
  if (!jsonBytes) return null;
  const state = JSON.parse(new TextDecoder().decode(jsonBytes));
  if (state.format !== PROJECT_FORMAT) return null;
  if (!(state.version <= PROJECT_VERSION)) throw new Error(`project version ${state.version} is newer than this page reads`);
  const mapBytes = await entry(bytes, entries, 'map.pcd');
  if (!mapBytes) throw new Error('the project has no map.pcd');
  const map = parsePcd(mapBytes);
  const tumBytes = await entry(bytes, entries, 'trajectory.tum');
  let trajectory = null;
  if (tumBytes) {
    const rows = new TextDecoder().decode(tumBytes).split('\n').map((l) => l.trim()).filter(Boolean)
      .map((l) => l.split(/\s+/).map(Number)).filter((r) => r.length >= 8 && r.every(Number.isFinite));
    if (rows.length) {
      trajectory = {
        times: Float64Array.from(rows.map((r) => r[0])),
        positions: Float64Array.from(rows.flatMap((r) => r.slice(1, 4))),
        poses: Float64Array.from(rows.flatMap((r) => r.slice(1, 8))),
      };
    }
  }
  const compareBytes = await entry(bytes, entries, 'compare.pcd');
  return { state, map, trajectory, compare: compareBytes ? parsePcd(compareBytes) : null };
}
