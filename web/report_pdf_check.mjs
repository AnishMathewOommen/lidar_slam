// Checks the PDF report (docs/demo/report_pdf.js) without a browser:
// - layout: every section of the report is laid out in both languages, inside the A4 margins;
//   English wraps between words, Japanese between characters, a long token is cut;
//   a long report flows onto more pages, each numbered; the OpenStreetMap link becomes a link;
// - the PDF writer: a valid xref (every offset points at its object), one JPEG image per page, the
//   URI annotation.
// With OUT_DIR the PDF is also written there (CI: checked with pypdf and pdftoppm when present).
//
//   node web/report_pdf_check.mjs [OUT_DIR]
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { reportContent } from '../docs/demo/report.js';
import { PAGE_H, PAGE_W, buildPdf, layoutReport, wrapText } from '../docs/demo/report_pdf.js';
import { setLanguage, t } from '../docs/demo/i18n.js';

const JPEG_B64 = '/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAYEBQYFBAYGBQYHBwYIChAKCgkJChQODwwQFxQYGBcUFhYaHSUfGhsjHBYWICwgIyYnKSopGR8tMC0oMCUoKSj/2wBDAQcHBwoIChMKChMoGhYaKCgoKCgoKCgoKCgoKCgoKCgoKCgoKCgoKCgoKCgoKCgoKCgoKCgoKCgoKCgoKCgoKCj/wAARCAAIAAgDASIAAhEBAxEB/8QAHwAAAQUBAQEBAQEAAAAAAAAAAAECAwQFBgcICQoL/8QAtRAAAgEDAwIEAwUFBAQAAAF9AQIDAAQRBRIhMUEGE1FhByJxFDKBkaEII0KxwRVS0fAkM2JyggkKFhcYGRolJicoKSo0NTY3ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqDhIWGh4iJipKTlJWWl5iZmqKjpKWmp6ipqrKztLW2t7i5usLDxMXGx8jJytLT1NXW19jZ2uHi4+Tl5ufo6erx8vP09fb3+Pn6/8QAHwEAAwEBAQEBAQEBAQAAAAAAAAECAwQFBgcICQoL/8QAtREAAgECBAQDBAcFBAQAAQJ3AAECAxEEBSExBhJBUQdhcRMiMoEIFEKRobHBCSMzUvAVYnLRChYkNOEl8RcYGRomJygpKjU2Nzg5OkNERUZHSElKU1RVVldYWVpjZGVmZ2hpanN0dXZ3eHl6goOEhYaHiImKkpOUlZaXmJmaoqOkpaanqKmqsrO0tba3uLm6wsPExcbHyMnK0tPU1dbX2Nna4uPk5ebn6Onq8vP09fb3+Pn6/9oADAMBAAIRAxEAPwDnKKKK+/PhD//Z';
const image = `data:image/jpeg;base64,${JPEG_B64}`;
// A stand-in for canvas measureText: 0.55 em per Latin character, 1 em per CJK character.
const measure = (text, f) => {
  const size = Number(/(\d+(?:\.\d+)?)px/.exec(f)[1]);
  let w = 0;
  for (const ch of text) w += /[　-鿿＀-￯]/.test(ch) ? size : size * 0.55;
  return w;
};
const imageSize = (src) => (src === image ? { width: 1600, height: 1200 } : null);

// Wrapping.
const f = '400 10px sans-serif';
assert.deepEqual(wrapText('the quick brown fox', 60, f, measure), ['the quick', 'brown fox']);
const ja = wrapText('地図の品質を確認しました。壁と床の厚みは平均4.6cmです。', 100, f, measure);
assert.ok(ja.length >= 3 && ja.every((l) => measure(l, f) <= 100), JSON.stringify(ja));
for (let w = 40; w <= 120; w += 7) {
  const lines = wrapText('戻ってループ閉じ込みで補正できるようにしてください、知っている場所。（例）です。', w, f, measure);
  assert.ok(lines.slice(1).every((l) => !/^[、。）]/.test(l)), `no line starts with punctuation: ${JSON.stringify(lines)}`);
}
assert.ok(wrapText('/a/very/long/topic/name/that/does/not/fit/anywhere', 80, f, measure).every((l) => measure(l, f) <= 80));

const data = {
  created: '2026-12-01 10:00',
  source: { name: 'parking_lot.mcap', topics: '/livox/lidar, /livox/imu' },
  sensor: 'Livox MID-360',
  settings: { voxel_size: 0.5, extrinsic_lidar2base_quat_xyzw_xyz: [0, 0, 0, 1, 0, 0, 0] },
  stats: { scans: '600 / 600', seconds: 59.9, distance: 177.9, points: 1682312, loops: 1, drift: 4.09 },
  quality: { verdict: 'ready_with_warnings', profile: 'indoor_construction', lines: ['Walls and floors are 4.6 cm thick on average.', 'Coverage 92 %.'] },
  issues: Array.from({ length: 6 }, (_, k) => ({ text: `Issue ${k + 1}: data is missing for 1.2 s.`, next: 'Check the recording.', image })),
  overview: image,
  origin: { latitude: 35.681236, longitude: 139.767125 },
  autoware: { lanes: 7, width: 3.5, speed: 10 },
  plan: { storeys: 2, doors: 3, windows: 2, image, rooms: Array.from({ length: 24 }, (_, k) => ({ storey: k % 2, name: (k >> 1) + 1, area: 60 - 2 * k })) },
  gcp: { name: 'site<b>.csv', applied: true, northFirst: true, controls: 3, checks: 1, yaw: 2.1537, scalePpm: 41.6,
    control: { horizontal: 0.0123, vertical: 0.0071 }, check: { horizontal: 0.0345, vertical: 0.0212 },
    residuals: [{ name: 'K1', check: false, de: 0.0102, dn: -0.0041, dz: 0.0063, horizontal: 0.011 },
      { name: 'K2', check: false, de: -0.0089, dn: 0.0112, dz: -0.0078, horizontal: 0.0143 },
      { name: 'K3', check: false, de: -0.0013, dn: -0.0071, dz: 0.0015, horizontal: 0.0072 },
      { name: 'C1', check: true, de: 0.0201, dn: 0.028, dz: -0.0212, horizontal: 0.0345 }], unpicked: ['K4'] },
};
let lastPdf = null;
for (const lang of ['en', 'ja']) {
  setLanguage(lang);
  const content = reportContent(data, t, lang);
  const pages = layoutReport(content, measure, imageSize);
  const texts = pages.flatMap((p) => p.ops.filter((o) => o.t === 'text').map((o) => o.text)).join('\n');
  for (const s of content.sections) assert.ok(texts.includes(s.heading), `${lang}: heading ${s.heading}`);
  for (const must of ['1,682,312', '177.9 m', 'Issue 6', t('quality_badge', { verdict: t(`quality_${data.quality.verdict}`), profile: 'indoor_construction' }), 'OpenStreetMap', t('gcp_title'), `C1 (${t('gcp_check')})`,
    t('rep_rooms'), t('rep_room_in', { k: 2, name: 12 }), '14.0 m²',
    t('rep_gcp_residual', { dx: '+2.8', dy: '+2.0', dz: '−2.1', h: '3.5' })]) {
    assert.ok(texts.includes(must), `${lang}: ${must}`);
  }
  assert.ok(pages.length >= 2, `${lang}: 6 issues with images take more than one page`);
  pages.forEach((p, k) => assert.ok(p.ops.some((o) => o.t === 'text' && o.text === `${k + 1} / ${pages.length}`), 'page number'));
  for (const p of pages) {
    for (const o of p.ops) {
      const bottom = o.t === 'text' ? o.y : o.y + (o.h || 0);
      assert.ok(o.x >= 0 && bottom <= PAGE_H - 10, `${lang}: ${o.t} inside the page (${o.x}, ${bottom})`);
      if (o.t === 'text') assert.ok(o.x + measure(o.text, o.font) <= PAGE_W - 30, `${lang}: line fits: ${o.text}`);
    }
  }
  const images = pages.flatMap((p) => p.ops.filter((o) => o.t === 'image'));
  assert.equal(images.length, 8, `${lang}: overview, 6 issue close-ups and the plan`);
  const links = pages.flatMap((p) => p.links);
  assert.equal(links.length, 1);
  assert.ok(links[0].uri.startsWith('https://www.openstreetmap.org/?mlat=35.6812360&mlon=139.7671250'));

  const jpeg = Uint8Array.from(Buffer.from(JPEG_B64, 'base64'));
  const pdf = buildPdf(pages.map((p) => ({ jpeg, width: 8, height: 8, links: p.links })));
  const text = Buffer.from(pdf).toString('latin1');
  assert.ok(text.startsWith('%PDF-1.4') && text.trimEnd().endsWith('%%EOF'));
  const startxref = Number(/startxref\n(\d+)/.exec(text)[1]);
  assert.ok(text.slice(startxref).startsWith('xref'));
  const entries = text.slice(startxref).split('\n').slice(3).filter((l) => / n $/.test(l));
  entries.forEach((l, k) => assert.ok(text.slice(Number(l.slice(0, 10))).startsWith(`${k + 1} 0 obj`), `xref entry ${k + 1}`));
  assert.equal((text.match(/\/Subtype \/Image/g) || []).length, pages.length);
  assert.equal((text.match(/\/Type \/Page /g) || []).length, pages.length);
  assert.ok(text.includes('/URI (https://www.openstreetmap.org/?mlat=35.6812360&mlon=139.7671250#map=18/35.6812360/139.7671250)'));
  lastPdf = pdf;
}
if (process.argv[2]) {
  fs.mkdirSync(process.argv[2], { recursive: true });
  fs.writeFileSync(path.join(process.argv[2], 'report.pdf'), lastPdf);
}
console.log('report PDF OK: both languages, wrapped, paginated, numbered, link kept, valid xref');
