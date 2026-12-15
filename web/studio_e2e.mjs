// The page end to end in a real browser (Playwright, Chromium): the demo clip mapped by the
// WebAssembly SLAM, then each tab of step 3 used as a person would, the files it saves read back.
// A page error, a console error, a missing label or a file that does not hold what it should fails.
//
//   node web/studio_e2e.mjs SITE_DIR [--out DIR] [--headed]
//
// SITE_DIR holds docs/demo's files and the WebAssembly modules (web/build_wasm.sh and
// web/build_wasm_backend.sh, single- and multi-threaded); the page is served from it with the
// cross-origin isolation headers, so the multi-threaded build runs as on the site. --out keeps the
// files saved and a screenshot of each tab. Playwright is imported from PLAYWRIGHT_DIR when set
// (its node_modules' parent), else from the usual places.
import { createServer } from 'node:http';
import { createRequire } from 'node:module';
import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { extname, join, normalize, resolve } from 'node:path';
import { tmpdir } from 'node:os';
import { parsePcd } from '../docs/demo/map_import.js';
import { encodePcd } from '../docs/demo/map_export.js';

const args = process.argv.slice(2);
const site = args[0] && resolve(args[0]);
if (!site) {
  console.error('usage: node web/studio_e2e.mjs SITE_DIR [--out DIR] [--headed]');
  process.exit(2);
}
const out = args.includes('--out') ? resolve(args[args.indexOf('--out') + 1]) : join(tmpdir(), `studio_e2e_${process.pid}`);
mkdirSync(out, { recursive: true });
const require = createRequire(process.env.PLAYWRIGHT_DIR ? join(resolve(process.env.PLAYWRIGHT_DIR), 'x.js') : import.meta.url);
const { chromium } = require('playwright');

// ------------------------------------------------------------------------------ the server ---
const TYPES = {
  '.html': 'text/html; charset=utf-8', '.js': 'text/javascript', '.mjs': 'text/javascript', '.json': 'application/json',
  '.wasm': 'application/wasm', '.css': 'text/css', '.svg': 'image/svg+xml', '.png': 'image/png',
};
const server = createServer((req, res) => {
  const path = normalize(decodeURIComponent(new URL(req.url, 'http://x').pathname)).replace(/^(\.\.[/\\])+/, '');
  let body;
  try {
    body = readFileSync(join(site, path.endsWith('/') ? `${path}index.html` : path));
  } catch {
    res.writeHead(404).end();
    return;
  }
  res.writeHead(200, {
    'Content-Type': TYPES[extname(path)] || 'application/octet-stream',
    'Cross-Origin-Opener-Policy': 'same-origin',
    'Cross-Origin-Embedder-Policy': 'require-corp',
    'Cache-Control': 'no-store',
  });
  res.end(req.method === 'HEAD' ? undefined : body);
});
await new Promise((ok) => server.listen(0, '127.0.0.1', ok));
const base = `http://127.0.0.1:${server.address().port}/index.html`;

// ------------------------------------------------------------------------------- the checks ---
const failures = [];
const timings = [];
const check = (ok, what) => {
  if (!ok) failures.push(what);
  console.log(`${ok ? 'ok  ' : 'FAIL'} ${what}`);
};
const browser = await chromium.launch({ headless: !args.includes('--headed') });
const context = await browser.newContext({ viewport: { width: 1400, height: 900 }, acceptDownloads: true });
const page = await context.newPage();
const errors = [];
page.on('pageerror', (e) => errors.push(`page error: ${e.message}`));
page.on('console', (m) => {
  // Only the page's own errors: a font or a tile that did not load is not the page's fault.
  if (m.type() === 'error' && !/Failed to load resource|fonts\.g/.test(m.text())) errors.push(`console: ${m.text().slice(0, 300)}`);
});
const text = (id) => page.textContent(`#${id}`);
const enabled = (id, timeout = 120000) => page.waitForFunction((i) => !document.getElementById(i).disabled, id, { timeout });
// Clicks `id` and reads the file it saves.
async function save(id, name, timeout = 120000) {
  const [download] = await Promise.all([page.waitForEvent('download', { timeout }), page.click(`#${id}`)]);
  const path = join(out, name || download.suggestedFilename());
  await download.saveAs(path);
  return { name: download.suggestedFilename(), bytes: readFileSync(path), path };
}
async function step(name, run) {
  const t0 = Date.now();
  try {
    await run();
  } catch (e) {
    // What the page showed when the step stopped: the tab's notes and a screenshot.
    const notes = await page.evaluate(() => [...document.querySelectorAll('.tab-panel:not([hidden]) [id$="-note"]')]
      .map((el) => el.textContent.trim()).filter(Boolean).join(' | ')).catch(() => '');
    await page.screenshot({ path: join(out, `failed_${name.replace(/\W+/g, '_')}.png`) }).catch(() => {});
    check(false, `${name}: ${e.message.split('\n')[0]}${notes ? ` (page: ${notes.slice(0, 300)})` : ''}`);
  }
  timings.push(`${name} ${((Date.now() - t0) / 1000).toFixed(1)} s`);
}
// Spots on the map shown in a light grey (canvas pixels: the canvas fills the window) (objects not named yet), far apart, in a stable order.
async function greySpots() {
  const png = (await page.locator('canvas').first().screenshot()).toString('base64');
  const box = await page.locator('canvas').first().boundingBox();
  const spots = await page.evaluate(async (data) => {
    const img = await createImageBitmap(await (await fetch(`data:image/png;base64,${data}`)).blob());
    const c = new OffscreenCanvas(img.width, img.height), g = c.getContext('2d');
    g.drawImage(img, 0, 0);
    const d = g.getImageData(0, 0, img.width, img.height).data;
    const out = [];
    for (let y = 40; y < img.height - 40; y += 7) {
      for (let x = 40; x < img.width - 40; x += 7) {
        const i = 4 * (y * img.width + x), r = d[i], gg = d[i + 1], b = d[i + 2];
        const hi = Math.max(r, gg, b), lo = Math.min(r, gg, b);
        if (hi > 110 && hi < 190 && hi - lo < 40 && !out.some(([u, v]) => Math.hypot(u - x, v - y) < 60)) out.push([x, y]);
      }
    }
    return out;
  }, png);
  // Only where the map itself is on top (not under the panels over it).
  const free = await page.evaluate((list) => list.map(([x, y]) => document.elementFromPoint(x, y)?.tagName === 'CANVAS'),
    spots.map(([x, y]) => [box.x + x, box.y + y]));
  return spots.map(([x, y]) => [box.x + x, box.y + y]).filter((_, i) => free[i]);
}
const clickMap = async (points) => { for (const [x, y] of points) { await page.mouse.click(x, y); await page.waitForTimeout(400); } };
const shot = (name) => page.screenshot({ path: join(out, `${name}.png`) });
const utf8 = (b) => new TextDecoder().decode(b);

let mapPoints = 0;
await step('map the demo clip', async () => {
  await page.goto(`${base}?source=demo&lang=ja`, { waitUntil: 'networkidle' });
  check(await page.evaluate(() => self.crossOriginIsolated), 'the page is cross-origin isolated (multi-threaded build)');
  await page.click('#hero-demo');
  await page.selectOption('#dataset', 'clip60');
  await page.selectOption('#speed', '0');
  await page.click('#start');
  await page.waitForFunction(() => !document.getElementById('export').hidden, null, { timeout: 900000 });
  await page.waitForTimeout(1000);
  const [done, all] = (await text('s-scans')).split('/').map((s) => Number(s.replace(/[^0-9]/g, '')));
  check(done > 0 && done === all, `every scan mapped (${done} / ${all})`);
  mapPoints = Number((await text('s-points')).replace(/[^0-9]/g, ''));
  check(mapPoints > 100000, `a map of ${mapPoints} points`);
  await shot('map');
});

await step('save', async () => {
  await page.click('[data-tab="save"]');
  await page.selectOption('#export-format', 'pcd');
  await page.selectOption('#export-voxel', '0');
  const pcd = await save('export-save', 'map.pcd');
  check(parsePcd(new Uint8Array(pcd.bytes)).length / 3 === mapPoints, 'the PCD holds every point of the map');
  await page.selectOption('#export-voxel', '0.2');
  await page.selectOption('#export-format', 'las');
  const las = await save('export-save', 'map.las');
  check(utf8(las.bytes.subarray(0, 4)) === 'LASF' && las.bytes.readUInt32LE(107) > 0 && las.bytes.readUInt32LE(107) < mapPoints,
    `the LAS file, voxel-filtered (${las.bytes.readUInt32LE(107)} points)`);
  // Its classes (point format 0: 20-byte records from the offset at byte 96, the class at byte 15).
  const classCounts = {};
  for (let o = las.bytes.readUInt32LE(96); o + 20 <= las.bytes.length; o += 20) classCounts[las.bytes[o + 15]] = (classCounts[las.bytes[o + 15]] || 0) + 1;
  check([1, 2, 5, 6].every((c) => classCounts[c] > 0), `the LAS classes: ground, building, trees and other (${JSON.stringify(classCounts)})`);
  await page.selectOption('#export-format', 'tum');
  const tum = utf8((await save('export-save', 'trajectory.tum')).bytes).trim().split('\n');
  check(tum.length > 100 && tum.every((l) => l.split(' ').length === 8), `the TUM trajectory (${tum.length} poses)`);
  await page.selectOption('#export-format', 'autoware');
  const zip = await save('export-save', 'autoware.zip');
  check(zip.bytes.readUInt32LE(0) === 0x04034b50 && zip.bytes.includes('pointcloud_map_metadata.yaml') && zip.bytes.includes('lanelet2_map.osm'),
    'the Autoware map zip (tiles, metadata, lanelet2)');
  const report = utf8((await save('report-save', 'report.html')).bytes);
  check(/^<!doctype html>/i.test(report) && report.includes('data:image/jpeg;base64,'), 'the report (HTML with the map seen from above)');
  await shot('tab_save');
});

await step('clean up', async () => {
  await page.click('[data-tab="clean"]');
  await page.click('#stray-find');
  await enabled('stray-find');
  const found = await page.evaluate(() => !document.getElementById('stray-delete').disabled);
  check(found, `stray points found: ${await text('stray-note')}`);
  if (found) {
    await page.click('#stray-delete');
    await page.waitForTimeout(800);
    const after = Number((await text('s-points')).replace(/[^0-9]/g, ''));
    check(after < mapPoints, `stray points deleted (${mapPoints} -> ${after})`);
    await page.click('#edit-undo');
    await page.waitForTimeout(800);
    check(Number((await text('s-points')).replace(/[^0-9]/g, '')) === mapPoints, 'undo brings them back');
  }
  await shot('tab_clean');
});

await step('measure', async () => {
  await page.click('[data-tab="measure"]');
  await page.click('#measure-mode');
  await clickMap([[600, 560], [700, 600], [780, 520], [680, 480]]);
  check(/m/.test(await text('measure-note')), `a measured area: ${await text('measure-note')}`);
  await page.click('#vol-run');
  await enabled('vol-csv');
  const csv = utf8((await save('vol-csv', 'volume.csv')).bytes);
  check(/cut|fill/i.test(csv) && csv.split('\n').length > 3, 'the volume CSV');
  check(utf8((await save('vol-svg', 'volume.svg')).bytes).includes('<svg'), 'the volume SVG');
  await page.click('#measure-clear');
  await page.click('#poles-run');
  await enabled('poles-csv');
  const poles = utf8((await save('poles-csv', 'poles_trees.csv')).bytes).trim().split('\n');
  const kinds = poles.slice(3).map((l) => l.split(',')[1]);
  const dbh = poles.slice(3).filter((l) => l.split(',')[7] !== '').length;
  check(poles[2].startsWith('id,kind,x,y,ground_z,height,stem_width,dbh_cm') && kinds.includes('pole') && kinds.includes('tree') && dbh > 0,
    `poles and trees, ${dbh} with a diameter: ${await text('poles-note')}`);
  await page.click('#poles-list li:first-child span');
  check((await page.$$('#poles-list li.selected')).length === 1, 'the tallest one looked at');
  // Objects by kind: found (grey on the map), two kinds named by clicking grey objects, the rest
  // named by the model learnt, the CSV and the model saved.
  await page.click('#objects-run');
  await page.waitForFunction(() => !document.getElementById('objects-name-row').hidden, null, { timeout: 120000 });
  const spots = await greySpots();
  await page.click('#objects-name');
  let named = 0;
  for (const kind of ['car', 'tree']) {
    await page.selectOption('#objects-kind', kind);
    for (const [x, y] of spots.splice(0, 6)) {
      await page.mouse.click(x, y);
      await page.waitForTimeout(300);
      const n = Number((/[（(](\d+)/.exec(await text('objects-note')) || [])[1] || 0);
      if (n > named) { named = n; break; }
    }
  }
  check(named === 2, `two objects named by clicking: ${await text('objects-note')}`);
  await page.click('#objects-name');
  await page.click('#objects-learn');
  await enabled('objects-csv');
  const objects = utf8((await save('objects-csv', 'objects.csv')).bytes).trim().split('\n');
  const rows = objects.slice(3).map((l) => l.split(','));
  const byHand = rows.filter((r) => r[7] === 'yes').length, guessed = rows.filter((r) => r[7] === 'no').length;
  check(objects[2] === 'id,x,y,ground_z,top,points,kind,named,chance' && byHand === 2 && guessed > 10
    && rows.every((r) => ['car', 'tree'].includes(r[6])), `objects: ${byHand} named, ${guessed} guessed: ${await text('objects-note')}`);
  const model = JSON.parse(utf8((await save('objects-model-save', 'objects_model.json')).bytes));
  check(model.kinds.join() === 'car,tree' && model.trees.length > 0, 'the model saved');
  await page.click('#quality-run');
  await page.waitForFunction(() => document.getElementById('quality-badge').textContent.trim().length > 0, null, { timeout: 300000 });
  check(utf8((await save('quality-yaml', 'quality.yaml', 60000)).bytes).includes(':'), `the map quality check: ${await text('quality-badge')}`);
  await shot('tab_measure');
});

await step('drawings', async () => {
  await page.click('[data-tab="draw"]');
  const svg = utf8((await save('plan-svg', 'plan.svg')).bytes);
  const walls = (svg.match(/<line /g) || []).length;
  check(svg.includes('<svg') && walls > 5, `the wall plan SVG (${walls} lines)`);
  check(utf8((await save('plan-dxf', 'plan.dxf')).bytes).includes('ENTITIES'), 'the wall plan DXF');
  const ifc = utf8((await save('plan-ifc', 'walls.ifc')).bytes);
  check(ifc.startsWith('ISO-10303-21;') && ifc.includes('IFCWALL'), `the IFC model (${(ifc.match(/IFCWALL\(/g) || []).length} walls)`);
  // A street, not a building of several storeys: no storey to choose.
  check(await page.$eval('#plan-floor-field', (e) => e.hidden) && (await page.$$('#plan-floor option')).length === 0, 'no storeys in a street');
  await page.click('#sec-slice');
  await enabled('sec-slice-svg');
  check(utf8((await save('sec-slice-svg', 'slice.svg')).bytes).includes('<svg'), 'the horizontal slice SVG');
  await page.click('#ter-run');
  await enabled('ter-asc');
  check(/^ncols\s+\d+/.test(utf8((await save('ter-asc', 'terrain.asc')).bytes)), 'the terrain grid (ESRI ASCII)');
  check(utf8((await save('ter-dxf', 'contours.dxf')).bytes).includes('POLYLINE'), 'the contours DXF');
  await shot('tab_draw');
});

await step('compare', async () => {
  // The map saved above, turned 70 degrees and moved, with what stands in a 6 m square gone.
  const a = parsePcd(new Uint8Array(readFileSync(join(out, 'map.pcd'))));
  const n = a.length / 3;
  const xs = [];
  for (let p = 0; p < n; p += 97) xs.push([a[3 * p], a[3 * p + 1]]);
  xs.sort((u, v) => u[0] - v[0]);
  const [bx, by] = xs[Math.floor(0.6 * xs.length)];
  const low = new Map();
  const key = (x, y) => Math.floor(x) * 100000 + Math.floor(y);
  for (let p = 0; p < n; p++) { const k = key(a[3 * p], a[3 * p + 1]); if (!(low.get(k) <= a[3 * p + 2])) low.set(k, a[3 * p + 2]); }
  const yaw = (70 * Math.PI) / 180, c = Math.cos(yaw), s = Math.sin(yaw);
  const moved = [];
  let gone = 0;
  for (let p = 0; p < n; p++) {
    const x = a[3 * p], y = a[3 * p + 1], z = a[3 * p + 2];
    if (Math.abs(x - bx) < 3 && Math.abs(y - by) < 3 && z > low.get(key(x, y)) + 0.3) { gone++; continue; }
    moved.push(c * x - s * y + 12, s * x + c * y - 5, z + 0.5);
  }
  writeFileSync(join(out, 'second.pcd'), encodePcd(Float32Array.from(moved)));
  await page.click('[data-tab="compare"]');
  await page.setInputFiles('#diff-file', join(out, 'second.pcd'));
  await enabled('diff-ply', 300000);
  const note = await text('diff-note');
  const turn = Number((note.match(/(-?\d+(?:\.\d+)?)°/) || [])[1]);
  check(Math.abs(turn + 70) < 0.5, `aligned: turned ${turn}° (the copy was turned 70°): ${note}`);
  // Counted on the thinned maps the comparison uses: some removed, next to nothing added.
  const count = (re) => Number((note.match(re) || [])[1]?.replace(/,/g, ''));
  const removed = count(/減った点 ([\d,]+)/), added = count(/増えた点 ([\d,]+)/);
  check(removed > 100 && added < removed / 10, `the cut found: ${removed} points removed, ${added} added (${gone} points cut)`);
  const ply = await save('diff-ply', 'compare.ply');
  check(utf8(ply.bytes.subarray(0, 3)) === 'ply', 'the coloured PLY');
  check(utf8((await save('diff-csv', 'compare.csv')).bytes).includes('removed'), 'the comparison CSV');
  await page.selectOption('#merge-format', 'pcd');
  const merged = await save('merge-save', 'merged.pcd');
  check(parsePcd(new Uint8Array(merged.bytes)).length / 3 > 0, `the merged map: ${await text('merge-note')}`);
  await shot('tab_compare');
});

await step('project', async () => {
  // Saved with a measured area and the comparison, then opened in a fresh page: the same map, the
  // area and the comparison back.
  await page.click('[data-tab="measure"]');
  await page.click('#measure-mode');
  await clickMap([[600, 560], [700, 600], [780, 520]]);
  await page.click('#measure-mode');
  const measured = await text('measure-note');
  const points = await text('s-points');
  await page.click('[data-tab="save"]');
  const project = await save('project-save', 'project.zip');
  check(/\d/.test(await text('project-note')), `the project saved: ${await text('project-note')}`);
  // Kept in the browser too (once the work stood still 4 s), offered in the fresh page.
  await page.waitForFunction(() => /\d/.test(document.getElementById('autosave-note').textContent), null, { timeout: 120000 });
  await page.goto(`${base}?lang=ja`, { waitUntil: 'networkidle' });
  await page.waitForFunction(() => !document.getElementById('hero-resume').hidden, null, { timeout: 10000 });
  check(/前回の作業/.test(await text('resume-text')), `the last work offered: ${await text('resume-text')}`);
  await page.setInputFiles('#bag-file', project.path);
  await page.waitForFunction(() => /\d/.test(document.getElementById('diff-note').textContent) &&
    !document.getElementById('diff-csv').disabled, null, { timeout: 300000 });
  check(/プロジェクト/.test(await text('map-info')), `opened as a project: ${await text('map-info')}`);
  check(await text('s-points') === points, `the same map (${await text('s-points')} points)`);
  await page.click('[data-tab="measure"]');
  check(await text('measure-note') === measured, `the measured area back: ${await text('measure-note')}`);
  // The two objects named come back on their objects, and the rest are named again.
  await page.waitForFunction(() => /2 個（2 種類）/.test(document.getElementById('objects-note').textContent), null, { timeout: 120000 })
    .catch(() => {});
  check(/2 個（2 種類）/.test(await text('objects-note')), `the objects' names back: ${await text('objects-note')}`);
  await page.click('[data-tab="compare"]');
  check(/減った物 [1-9]/.test(await text('diff-note')), `the comparison back: ${(await text('diff-note')).slice(0, 120)}`);
  await shot('project_opened');
});

await step('languages', async () => {
  // Every label of the page in English, none left a key or in Japanese.
  await page.click('#lang-en');
  await page.waitForTimeout(300);
  const left = await page.evaluate(() => [...document.querySelectorAll('[data-i18n]')]
    .filter((el) => el.offsetParent !== null || el.tagName === 'OPTION')
    .map((el) => el.textContent.trim())
    .filter((t) => !t || /^[a-z]+(_[a-z0-9]+)+$/.test(t) || /[぀-ヿ一-鿿]/.test(t)));
  check(left.length === 0, `every label in English${left.length ? `: ${left.slice(0, 5).join(' | ')}` : ''}`);
  await page.click('#lang-ja');
});

check(errors.length === 0, `no page or console errors${errors.length ? `:\n  ${errors.slice(0, 10).join('\n  ')}` : ''}`);
await browser.close();
server.close();
console.log(`times: ${timings.join(', ')}`);
console.log(`files and screenshots in ${out}`);
if (failures.length) {
  console.error(`studio_e2e: FAILED (${failures.length})`);
  process.exit(1);
}
console.log('studio_e2e: ok');
