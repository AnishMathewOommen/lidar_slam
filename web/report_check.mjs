// Checks the result report (docs/demo/report.js) in both languages: every section and value is
// there, text from the bag (names, topics, settings) is escaped (a bag named like markup cannot put
// markup or scripts into the page), only data-URL images are embedded, and the page has no script.
//
//   node web/report_check.mjs
import { buildReportHtml, escapeHtml } from '../docs/demo/report.js';
import { setLanguage, t } from '../docs/demo/i18n.js';

const image = 'data:image/jpeg;base64,/9j/4AAQSkZJRgABAQAAAQABAAD/2w==';
const data = {
  created: '2026-12-01 10:00',
  source: { name: '<script>alert(1)</script>.bag', topics: '/livox/lidar, /livox/imu' },
  sensor: 'Livox MID-360',
  settings: { voxel_size: 0.5, base_frame: '"><img src=x onerror=alert(1)>', extrinsic_lidar2base_quat_xyzw_xyz: [0, 0, 0, 1, 0, 0, 0] },
  stats: { scans: '600 / 600', seconds: 59.9, distance: 177.9, points: 1682312, loops: 1, drift: 4.09 },
  quality: { verdict: 'ready', profile: 'indoor_construction', lines: ['Walls and floors are 4.6 cm thick on average.'] },
  issues: [
    { text: 'Data is missing for 1.2 s at 6.9 s.', next: 'Check the recording.', image },
    { text: 'Second', next: 'x', image: 'javascript:alert(1)' },
  ],
  overview: image,
  origin: { latitude: 35.681236, longitude: 139.767125 },
  autoware: { lanes: 7, width: 3.5, speed: 10 },
  plan: { storeys: 2, doors: 3, windows: 2, image, rooms: [{ storey: 0, name: 1, area: 41.234 }, { storey: 0, name: 2, area: 12.04 },
    { storey: 1, name: '<i>1</i>', area: 30 }] },
  gcp: { name: 'site<b>.csv', applied: true, northFirst: true, controls: 3, checks: 1, yaw: 2.1537, scalePpm: 41.6,
    control: { horizontal: 0.0123, vertical: 0.0071 }, check: { horizontal: 0.0345, vertical: 0.0212 },
    residuals: [{ name: 'K1', check: false, de: 0.0102, dn: -0.0041, dz: 0.0063, horizontal: 0.011 },
      { name: 'K2', check: false, de: -0.0089, dn: 0.0112, dz: -0.0078, horizontal: 0.0143 },
      { name: 'K3', check: false, de: -0.0013, dn: -0.0071, dz: 0.0015, horizontal: 0.0072 },
      { name: 'C1', check: true, de: 0.0201, dn: 0.028, dz: -0.0212, horizontal: 0.0345 }], unpicked: ['K4'] },
};
const failures = [];
for (const lang of ['en', 'ja']) {
  setLanguage(lang);
  const html = buildReportHtml(data, t, lang);
  const must = [t('rep_summary'), t('rep_overview'), t('rep_quality'), t('report_title'), t('rep_location'), t('rep_autoware'),
    t('rep_settings'), '1,682,312', '177.9 m', '59.9 s', '35.6812360', 'openstreetmap.org/?mlat=35.6812360&amp;mlon=139.7671250',
    '&lt;script&gt;alert(1)&lt;/script&gt;.bag', '&quot;&gt;&lt;img src=x onerror=alert(1)&gt;', 'Data is missing for 1.2 s',
    t('quality_badge', { verdict: t('quality_ready'), profile: 'indoor_construction' })];
  // GCP: the fit, each residual with X as the northing (northFirst), the unpicked point, the file name escaped.
  must.push(t('gcp_title'), t('gcp_checks', { n: 1, h: '3.5', v: '2.1' }), `K2 (${t('gcp_control')})`, `C1 (${t('gcp_check')})`,
    t('rep_gcp_residual', { dx: '+1.1', dy: '−0.9', dz: '−0.8', h: '1.4' }), t('rep_gcp_unpicked', { names: 'K4' }),
    escapeHtml(t('rep_gcp_applied', { name: 'site<b>.csv' })));
  // Rooms: the totals, each storey's, each room's area, a name escaped.
  const area = (v) => v.toLocaleString(lang === 'ja' ? 'ja-JP' : 'en-US', { minimumFractionDigits: 1, maximumFractionDigits: 1 });
  must.push(t('rep_rooms'), t('rep_rooms_text', { n: 3, area: area(83.3), doors: 3, windows: 2 }),
    t('rep_storey_value', { n: 2, area: area(53.3) }), t('rep_storey_value', { n: 1, area: area(30) }),
    `${t('rep_room_in', { k: 1, name: 1 })}</th><td>41.2 m²`, escapeHtml(t('rep_room_in', { k: 2, name: '<i>1</i>' })));
  for (const text of must) if (!html.includes(text)) failures.push(`${lang}: missing ${text}`);
  if (html.includes('site<b>')) failures.push(`${lang}: GCP file name not escaped`);
  const off = buildReportHtml({ ...data, gcp: { ...data.gcp, applied: false, check: null, checks: 0 } }, t, lang);
  if (!off.includes(escapeHtml(t('rep_gcp_not_applied'))) || off.includes(t('gcp_checks', { n: 1, h: '3.5', v: '2.1' }))) failures.push(`${lang}: GCP off / no checks`);
  if (html.includes('<i>1</i>')) failures.push(`${lang}: room name not escaped`);
  const one = buildReportHtml({ ...data, plan: { storeys: 1, doors: 0, windows: 0,
    rooms: Array.from({ length: 65 }, (_, k) => ({ storey: 0, name: k + 1, area: 70 - k })) } }, t, lang);
  if (!one.includes(`${t('rep_room', { name: 60 })}</th>`) || one.includes(`${t('rep_room', { name: 61 })}</th>`) ||
    !one.includes(t('rep_rooms_more', { n: 5 })) || one.includes(t('rep_storey', { k: 1 }) + '</th>')) failures.push(`${lang}: one storey, 65 rooms`);
  if (buildReportHtml({ ...data, plan: null }, t, lang).includes(t('rep_rooms_note'))) failures.push(`${lang}: rooms without a plan`);
  if (/<script/i.test(html)) failures.push(`${lang}: a <script> tag`);
  if (html.includes('javascript:')) failures.push(`${lang}: a non-data image URL was embedded`);
  if ((html.match(/<img /g) || []).length !== 3) failures.push(`${lang}: expected 3 images (overview, first issue, plan)`);
  if (!html.includes(escapeHtml(t('rep_plan_note')))) failures.push(`${lang}: the plan's caption`);
  const badPlan = buildReportHtml({ ...data, plan: { ...data.plan, image: 'javascript:alert(1)' } }, t, lang);
  if (badPlan.includes('javascript:') || (badPlan.match(/<img /g) || []).length !== 2) failures.push(`${lang}: a non-data plan image was embedded`);
  if (!html.startsWith('<!doctype html>') || !html.includes(`<html lang="${lang}">`)) failures.push(`${lang}: document head`);
  const none = buildReportHtml({ stats: {}, issues: [] }, t, lang);
  if (!none.includes(t('rep_quality_none')) || !none.includes(t('report_none'))) failures.push(`${lang}: empty report texts`);
}
if (failures.length) {
  console.error(failures.join('\n'));
  process.exit(1);
}
console.log('report OK: both languages, escaped, data-URL images only, no scripts');
