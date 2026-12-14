// Checks the browser app's text (docs/demo/i18n.js) is complete: every label the page uses
// (data-i18n / data-i18n-html in docs/demo/index.html, t('...') calls, the sensor presets of
// docs/demo/sensor_presets.js) has English and Japanese,
// and every finding code docs/demo/bag_doctor.js can report has plain-language text in both.
//
//   node web/i18n_check.mjs
import { readFileSync } from 'node:fs';
import { doctorText, hasText, setLanguage } from '../docs/demo/i18n.js';

const root = new URL('../docs/demo/', import.meta.url);
const html = readFileSync(new URL('index.html', root), 'utf8');
const doctor = readFileSync(new URL('bag_doctor.js', root), 'utf8');
const presets = readFileSync(new URL('sensor_presets.js', root), 'utf8');
const report = readFileSync(new URL('report.js', root), 'utf8');
const keys = new Set([
  ...[...html.matchAll(/data-i18n(?:-html)?="([\w-]+)"/g)].map((m) => m[1]),
  ...[...html.matchAll(/\bt\('([\w]+)'/g)].map((m) => m[1]),
  ...[...report.matchAll(/\bt\('([\w]+)'/g)].map((m) => m[1]),
  ...[...html.matchAll(/label: '([\w]+)'/g)].map((m) => m[1]),
  'status_ready', 'status_ready_with_warnings', 'status_action_required',
  'fmt_pcd', 'fmt_ply', 'fmt_las', 'fmt_autoware', 'fmt_tum',
  'err_storage_full', 'err_no_storage', 'err_bad_cloud', 'err_map_empty', 'err_map_laz',
  ...[...presets.matchAll(/\bid: '(\w+)'/g)].map((m) => `sensor_${m[1]}`),
  'sensor_why_frame', 'sensor_why_fields', 'geo_no_fix', 'geo_few_pairs', 'geo_short',
  'quality_ready', 'quality_ready_with_warnings', 'quality_action_required',
  ...['gap', 'jump', 'weak_geometry', 'dropped'].flatMap((k) => [`issue_${k}`, `issue_${k}_next`]),
]);
const problems = [];
for (const key of keys) {
  for (const lang of ['en', 'ja']) {
    if (!hasText(key, lang)) problems.push(`"${key}" has no ${lang} text`);
  }
}
const codes = new Set([...doctor.matchAll(/finding\('(?:pass|warn|fail)',\s*'(\w+)'/g)].map((m) => m[1]));
for (const code of codes) {
  for (const status of ['pass', 'warn', 'fail']) {
    for (const lang of ['en', 'ja']) {
      setLanguage(lang);
      const text = doctorText({ code, status, params: {}, message: '__fallback__' });
      if (text.text === '__fallback__' || !text.text) problems.push(`doctor "${code}" has no ${lang} text`);
    }
  }
}
if (problems.length) {
  console.error(problems.join('\n'));
  process.exit(1);
}
console.log(`i18n OK: ${keys.size} labels and ${codes.size} doctor findings in English and Japanese`);
