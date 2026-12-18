// The result report: one self-contained HTML page (inline styles, images as data URLs, no
// scripts) that tells someone who was not there what was mapped and how well. It covers:
// - the map from above with the trajectory;
// - the quality check;
// - what may have gone wrong while mapping (with a close-up of each place);
// - the sensor and settings;
// - the GNSS origin;
// - the ground control points: each point's residual and the RMSE of the control and check points;
// - the rooms with their areas, and the doors and windows (when a wall plan was made);
// - what the Autoware export holds.
// The page gathers the values and renders the images (index.html); this builds the text, in the
// page's language, for the HTML page here and for the PDF (report_pdf.js).
//
//   buildReportHtml(data, t, lang) -> HTML string
//     data: { title, created (ISO), source: { kind, name, topics }, sensor, settings: {key: value},
//       stats: { scans, seconds, distance, points, submaps, loops, drift }, quality: { verdict, profile?, lines[] } | null,
//       issues: [{ text, next, image }], overview (data URL) | null, origin: { latitude, longitude } | null,
//       autoware: { lanes, width, speed } | null,
//       design: { name, elements, points, near, within, tolerance, median, p90, aligned, worst: [{ kind, name, storey, median, p90 }] } | null,
//       plan: { storeys, rooms: [{ storey, name, area }], doors, windows, image (data URL of the plan) } | null (the wall plan's rooms
//         (rooms.js) and doors and windows (openings.js), when a plan was made of the map as it is),
//       gcp: { name, applied, northFirst, controls, checks, control, check, yaw, scalePpm,
//         residuals: [{ name, check, de, dn, dz, horizontal }], unpicked: [name] } | null }
//       (gcp: fitGcp's result in gcp.js, metres and radians)
//     t(key, params): the page's translations (i18n.js)

const ESCAPES = { '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' };
export const escapeHtml = (value) => String(value ?? '').replace(/[&<>"']/g, (c) => ESCAPES[c]);
const isImage = (url) => typeof url === 'string' && /^data:image\/(png|jpeg|webp);base64,[A-Za-z0-9+/=]+$/.test(url);

// The report's content, shared by the HTML page and the PDF (report_pdf.js):
//   { title, created, footer, sections: [{ heading, blocks }] } with blocks
//   { kind: 'rows', rows: [[label, value]], small } | { kind: 'image', src, alt, note } |
//   { kind: 'badge', verdict, text } | { kind: 'list', items } | { kind: 'note', text } |
//   { kind: 'text', text } | { kind: 'issue', n, text, next, image, alt } |
//   { kind: 'link', text, label, href }
// Images are kept only when they are data URLs (isImage).
export function reportContent(data, t, lang = 'en') {
  const s = data.stats || {};
  const sections = [];
  const value = (v) => (v == null ? '–' : String(v));
  sections.push({ heading: t('rep_summary'), blocks: [{ kind: 'rows', rows: [
    [t('rep_source'), data.source ? `${data.source.name}${data.source.topics ? ` (${data.source.topics})` : ''}` : '–'],
    [t('rep_sensor'), data.sensor || '–'],
    [t('rep_scans'), value(s.scans)],
    [t('rep_duration'), s.seconds != null ? `${Number(s.seconds).toFixed(1)} s` : '–'],
    [t('rep_distance'), s.distance != null ? `${Number(s.distance).toFixed(1)} m` : '–'],
    [t('rep_points'), s.points != null ? Number(s.points).toLocaleString(lang === 'ja' ? 'ja-JP' : 'en-US') : '–'],
    ...(s.voxel ? [[t('rep_detail'), t('rep_detail_value', { cm: (Number(s.voxel) * 100).toFixed(1) })]] : []),
    [t('rep_loops'), s.loops != null ? t('rep_loops_value', { n: s.loops, m: Number(s.drift || 0).toFixed(2) }) : t('off')],
  ] }] });

  if (isImage(data.overview)) {
    sections.push({ heading: t('rep_overview'), blocks: [
      { kind: 'image', src: data.overview, alt: t('rep_overview'), note: t('rep_overview_note') }] });
  }

  const q = data.quality;
  sections.push({ heading: t('rep_quality'), blocks: q ?
    [{ kind: 'badge', verdict: q.verdict, text: q.profile ?
      t('quality_badge', { verdict: t(`quality_${q.verdict}`), profile: String(q.profile) }) : t(`quality_${q.verdict}`) }, { kind: 'list', items: q.lines.map(String) }] :
    [{ kind: 'note', text: t('rep_quality_none') }] });

  const issues = data.issues || [];
  sections.push({ heading: t('report_title'), blocks: issues.length ? issues.map((i, k) => ({
    kind: 'issue', n: k + 1, text: String(i.text ?? ''), next: String(i.next ?? ''),
    image: isImage(i.image) ? i.image : null, alt: t('rep_issue_image', { k: k + 1 }) })) :
    [{ kind: 'text', text: t('report_none') }] });

  if (data.origin) {
    const lat = Number(data.origin.latitude).toFixed(7);
    const lon = Number(data.origin.longitude).toFixed(7);
    sections.push({ heading: t('rep_location'), blocks: [{ kind: 'link', text: t('rep_origin', { lat, lon }),
      label: 'OpenStreetMap', href: `https://www.openstreetmap.org/?mlat=${lat}&mlon=${lon}#map=18/${lat}/${lon}` }] });
  }

  if (data.gcp) sections.push({ heading: t('gcp_title'), blocks: gcpBlocks(data.gcp, t) });

  if (data.plan) sections.push({ heading: t('rep_rooms'), blocks: planBlocks(data.plan, t, lang) });

  if (data.design) sections.push({ heading: t('rep_design'), blocks: designBlocks(data.design, t) });

  if (data.autoware) {
    sections.push({ heading: t('rep_autoware'), blocks: [{ kind: 'text', text: t('rep_autoware_text', {
      lanes: data.autoware.lanes, width: data.autoware.width, speed: data.autoware.speed }) }] });
  }

  const settings = Object.entries(data.settings || {});
  if (settings.length) {
    sections.push({ heading: t('rep_settings'), blocks: [{ kind: 'rows', small: true, rows: settings.map(([k, v]) =>
      [k, typeof v === 'object' ? JSON.stringify(v) : String(v)]) }] });
  }
  return {
    title: data.title || t('rep_title'),
    created: t('rep_created', { date: data.created || '' }),
    footer: `${t('rep_footer')} — https://rsasaki0109.github.io/lidar_slam/`,
    sections,
  };
}

// The rooms section: how many rooms, doors and windows, the floor area of each storey, and each
// room's area (the largest first in each storey, as named on the plan), at most MAX_ROOMS of them.
const MAX_ROOMS = 60;
function planBlocks(p, t, lang) {
  const rooms = p.rooms || [];
  const number = (v) => Number(v).toLocaleString(lang === 'ja' ? 'ja-JP' : 'en-US', { maximumFractionDigits: 1, minimumFractionDigits: 1 });
  const total = rooms.reduce((sum, r) => sum + Number(r.area), 0);
  const blocks = [];
  if (isImage(p.image)) blocks.push({ kind: 'image', src: p.image, alt: t('rep_plan'), note: t('rep_plan_note') });
  blocks.push({ kind: 'text', text: t('rep_rooms_text', { n: rooms.length, area: number(total), doors: p.doors || 0, windows: p.windows || 0 }) });
  const storeys = Math.max(1, p.storeys | 0);
  if (storeys > 1) {
    blocks.push({ kind: 'rows', rows: Array.from({ length: storeys }, (_, k) => {
      const own = rooms.filter((r) => (r.storey | 0) === k);
      return [t('rep_storey', { k: k + 1 }), t('rep_storey_value', { n: own.length, area: number(own.reduce((sum, r) => sum + Number(r.area), 0)) })];
    }) });
  }
  if (rooms.length) {
    blocks.push({ kind: 'rows', small: true, rows: rooms.slice(0, MAX_ROOMS).map((r) => [
      storeys > 1 ? t('rep_room_in', { k: (r.storey | 0) + 1, name: String(r.name) }) : t('rep_room', { name: String(r.name) }),
      `${number(r.area)} m²`]) });
    if (rooms.length > MAX_ROOMS) blocks.push({ kind: 'note', text: t('rep_rooms_more', { n: rooms.length - MAX_ROOMS }) });
  }
  blocks.push({ kind: 'note', text: t('rep_rooms_note') });
  return blocks;
}

// The design section: how much of the map is near the design and within the tolerance, the
// distances, and the elements farthest from it.
function designBlocks(d, t) {
  const cm = (v) => (Number.isFinite(Number(v)) ? (100 * Number(v)).toFixed(1) : '–');
  const pct = (a, b) => (100 * Number(a) / Math.max(1, Number(b))).toFixed(0);
  const blocks = [{ kind: 'text', text: t('rep_design_text', { name: String(d.name), n: d.elements, near: pct(d.near, d.points),
    within: pct(d.within, d.near), tol: cm(d.tolerance), median: cm(d.median), p90: cm(d.p90) }) }];
  if (d.worst && d.worst.length) {
    blocks.push({ kind: 'note', text: t('rep_design_worst') });
    blocks.push({ kind: 'rows', small: true, rows: d.worst.map((e) => [
      `${String(e.kind)} ${String(e.name)}${e.storey ? ` (${String(e.storey)})` : ''}`,
      t('rep_design_value', { median: cm(e.median), p90: cm(e.p90) })]) });
  }
  blocks.push({ kind: 'note', text: t(d.aligned ? 'rep_design_note_aligned' : 'rep_design_note_same') });
  return blocks;
}

// The GCP section: the fit, each point's residual (X and Y as the points were given) and whether
// the saved files are in the points' coordinates.
function gcpBlocks(g, t) {
  const cm = (v) => (100 * Number(v)).toFixed(1);
  const signed = (v) => `${Number(cm(v)) < 0 ? '−' : '+'}${cm(Math.abs(v))}`; // no "−0.0"
  const blocks = [{ kind: 'text', text: t('gcp_fit', { n: g.controls, h: cm(g.control.horizontal), v: cm(g.control.vertical),
    deg: ((Number(g.yaw) * 180) / Math.PI).toFixed(3), ppm: Math.round(Number(g.scalePpm)) }) }];
  if (g.check) blocks.push({ kind: 'text', text: t('gcp_checks', { n: g.checks, h: cm(g.check.horizontal), v: cm(g.check.vertical) }) });
  blocks.push({ kind: 'rows', rows: (g.residuals || []).map((r) => {
    const [dx, dy] = g.northFirst ? [r.dn, r.de] : [r.de, r.dn];
    return [`${r.name} (${t(r.check ? 'gcp_check' : 'gcp_control')})`,
      t('rep_gcp_residual', { dx: signed(dx), dy: signed(dy), dz: signed(r.dz), h: cm(r.horizontal) })];
  }) });
  if (g.unpicked && g.unpicked.length) blocks.push({ kind: 'note', text: t('rep_gcp_unpicked', { names: g.unpicked.join(', ') }) });
  blocks.push({ kind: 'note', text: t(g.applied ? 'rep_gcp_applied' : 'rep_gcp_not_applied', { name: g.name || '' }) });
  return blocks;
}

function blockHtml(b) {
  const e = escapeHtml;
  switch (b.kind) {
    case 'rows': return `<table${b.small ? ' class="small"' : ''}>${b.rows.map(([k, v]) => `<tr><th>${e(k)}</th><td>${e(v)}</td></tr>`).join('')}</table>`;
    case 'image': return `<img class="map" src="${b.src}" alt="${e(b.alt)}">${b.note ? `<p class="note">${e(b.note)}</p>` : ''}`;
    case 'badge': return `<p class="badge ${e(b.verdict)}">${e(b.text)}</p>`;
    case 'list': return `<ul>${b.items.map((l) => `<li>${e(l)}</li>`).join('')}</ul>`;
    case 'note': return `<p class="note">${e(b.text)}</p>`;
    case 'text': return `<p>${e(b.text)}</p>`;
    case 'issue': return `<div class="issue"><p><b>${b.n}.</b> ${e(b.text)}<br><span class="note">${e(b.next)}</span></p>${
      b.image ? `<img src="${b.image}" alt="${e(b.alt)}">` : ''}</div>`;
    case 'link': return `<p>${e(b.text)} <a href="${e(b.href)}">${e(b.label)}</a></p>`;
    default: return '';
  }
}

export function buildReportHtml(data, t, lang = 'en') {
  const e = escapeHtml;
  const c = reportContent(data, t, lang);
  const sections = c.sections.map((s) => `<section><h2>${e(s.heading)}</h2>${s.blocks.map(blockHtml).join('\n')}</section>`);

  return `<!doctype html>
<html lang="${e(lang)}"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>${e(c.title)}</title>
<style>
  body { font: 15px/1.55 system-ui, -apple-system, "Segoe UI", "Noto Sans JP", sans-serif; margin: 0; background: #f6f7f9; color: #1d2330; }
  main { max-width: 860px; margin: 0 auto; padding: 24px 16px 48px; }
  h1 { font-size: 24px; margin: 0 0 4px; } h2 { font-size: 17px; margin: 0 0 10px; }
  section { background: #fff; border: 1px solid #e3e6ec; border-radius: 12px; padding: 16px 18px; margin: 14px 0; }
  table { border-collapse: collapse; width: 100%; } th { text-align: left; font-weight: 600; width: 38%; padding: 4px 8px 4px 0; vertical-align: top; }
  td { padding: 4px 0; } th, td { overflow-wrap: anywhere; } table.small { font-size: 12.5px; } table.small th { font-weight: 500; color: #555c6b; }
  img { max-width: 100%; border-radius: 8px; display: block; background: #07090e; } img.map { margin-top: 4px; }
  .note { color: #636b7a; font-size: 13px; } .issue { border-top: 1px solid #eceef2; padding: 10px 0; } .issue:first-child { border-top: 0; }
  .issue img { max-width: min(420px, 100%); margin-top: 6px; }
  .badge { display: inline-block; padding: 2px 12px; border-radius: 999px; font-weight: 600; }
  .badge.ready { background: #dcfce7; color: #166534; } .badge.ready_with_warnings { background: #fef3c7; color: #92400e; }
  .badge.action_required { background: #fee2e2; color: #991b1b; }
  footer { color: #8a909c; font-size: 12px; margin-top: 18px; }
</style></head>
<body><main>
<h1>${e(c.title)}</h1>
<p class="note">${e(c.created)}</p>
${sections.join('\n')}
<footer>${e(c.footer)}</footer>
</main></body></html>
`;
}
