"""A report of a map run to share, as HTML and PDF, like the browser app's (docs/demo/report.js).

``python -m lidarslam share-report OUT_DIR`` reads what ``lidarslam-map run --engine core`` (and
``python -m lidarslam map``) write to their output directory:
- ``map.pcd``;
- ``trajectory_optimized.tum`` / ``trajectory_raw.tum`` (or ``odometry_tum.txt``);
- ``loop_edges.csv``;
- ``map_projector_info.yaml``;
- and, when present, ``*_run_report.json`` and ``lanelet2_map.osm``.

It writes ``report.html`` (one self-contained page: inline styles, images as data URLs, no
scripts) and ``report.pdf`` (A4, for phones: a PDF opens in any mail, chat or file app). The
report holds:
- the map from above with the path;
- what may have gone wrong while mapping (``lidarslam.run_report``), with a close-up of each place;
- the GNSS origin with an OpenStreetMap link.

Images and the PDF need Pillow (``pip install "lidarslam[gsplat]"``). Without it the HTML report is
written without images and the PDF is skipped. The PDF draws its text with a font of this computer:
a Japanese report needs a Japanese font (Noto Sans CJK, Hiragino, Yu Gothic, Meiryo, ...); without
one the PDF is written in English.
"""

from __future__ import annotations

import base64
import csv
from datetime import datetime
import html
import io
import json
from pathlib import Path
import re
import shutil
import subprocess
from typing import Any

import numpy as np

from lidarslam import run_report

STRINGS = {
    'title': ('LiDAR map report', 'LiDAR 地図レポート'),
    'created': ('Made with lidar_slam on {date}.', '{date} に lidar_slam で作成。'),
    'summary': ('Summary', '概要'),
    'source': ('Data', 'データ'),
    'duration': ('Recording time', '記録時間'),
    'distance': ('Distance travelled', '移動距離'),
    'poses': ('Poses', '姿勢の数'),
    'points': ('Map points', '地図の点数'),
    'loops': ('Loop closure', 'ループ閉じ込み'),
    'loops_value': ('{n} loop edge(s), up to {m} m of drift corrected',
                    'ループ {n} 本、ずれを最大 {m} m 補正'),
    'loops_none': ('no loop found', 'ループは見つかりませんでした'),
    'overview': ('The map from above', '上から見た地図'),
    'overview_note': ('Colours show height; the yellow line is the path travelled.',
                      '色は高さ、黄色の線は通った経路です。'),
    'issues': ('What happened while mapping', '地図づくりの振り返り'),
    'issues_none': ('No gaps or jumps were found.', 'データの欠けや位置の飛びは見つかりませんでした。'),
    'issue_gap': ('Data is missing for {s} s at {t} s.', '{t} 秒の地点でデータが {s} 秒間抜けています。'),
    'issue_gap_next': ('The map may have a step there. Check that the recording did not drop messages.',
                       'その場所で地図に段差やずれがあるかもしれません。記録時にメッセージが落ちていないか確認してください。'),
    'issue_jump': ('The position jumped by {m} m (turned {deg}°) at {t} s.',
                   '{t} 秒の地点で位置が {m} m 飛びました（向きの変化 {deg}°）。'),
    'issue_jump_next': ('The odometry probably lost track. Check the map there.',
                        '位置の推定が一瞬見失った可能性があります。その場所の地図を確認してください。'),
    'issue_weak_geometry': ('For {s} s from {t} s the scans could not tell how far you moved.',
                            '{t} 秒から {s} 秒間、スキャンから移動距離を判断できませんでした。'),
    'issue_weak_geometry_next': ('The map is probably too short there (a corridor, tunnel or open area).',
                                 'その区間は地図が実際より短くなっている可能性があります（廊下・トンネル・開けた場所など）。'),
    'issue_image': ('The place of item {k}, from above', '項目 {k} の場所（上から）'),
    'location': ('Location', '場所'),
    'origin': ('Placed on the globe at {lat}, {lon} (the map origin).', '地図の原点：{lat}, {lon}。'),
    'autoware': ('For Autoware', 'Autoware 用'),
    'autoware_text': ('The output holds an Autoware map: the point cloud map{lanes}.',
                      '出力には Autoware 用の地図が入っています：点群地図{lanes}。'),
    'autoware_lanes': (' and lanelet2_map.osm with {n} lanelet(s)', 'と lanelet2_map.osm（{n} 区間）'),
    'files': ('Files (for engineers)', 'ファイル（技術者向け）'),
    'footer': ('lidar_slam — https://rsasaki0109.github.io/lidar_slam/',
               'lidar_slam — https://rsasaki0109.github.io/lidar_slam/'),
}


def tr(key: str, lang: str, **params: Any) -> str:
    """The text of ``key`` in ``lang`` ('en' or 'ja') with ``params`` filled in."""
    text = STRINGS[key][1 if lang == 'ja' else 0]
    return text.format(**params) if params else text


# ------------------------------------------------------------------------------- inputs ---
def read_pcd_xyz(path: str | Path) -> np.ndarray:
    """The x, y, z of a PCD file (ascii, binary or binary_compressed) as float32 (N, 3)."""
    from lidarslam.gsplat_export import read_pcd_xyz as read  # numpy only; Pillow is imported lazily there

    return read(Path(path)).astype(np.float32)


def read_tum(path: str | Path) -> np.ndarray:
    """A TUM trajectory (t x y z qx qy qz qw) as an (N, 8) array; empty when missing."""
    path = Path(path)
    if not path.is_file():
        return np.zeros((0, 8))
    rows = [line.split() for line in path.read_text().splitlines() if line.strip() and not line.startswith('#')]
    return np.array([[float(v) for v in r[:8]] for r in rows if len(r) >= 8]).reshape(-1, 8)


def read_origin(path: str | Path) -> dict[str, float] | None:
    """The map origin of a LocalCartesian map_projector_info.yaml, or None."""
    import yaml

    path = Path(path)
    if not path.is_file():
        return None
    info = yaml.safe_load(path.read_text()) or {}
    origin = info.get('map_origin') or {}
    if info.get('projector_type') not in ('LocalCartesian', 'LocalCartesianUTM') or 'latitude' not in origin:
        return None
    return {'latitude': float(origin['latitude']), 'longitude': float(origin['longitude'])}


def collect(out_dir: str | Path, lang: str = 'en') -> dict[str, Any]:
    """The report's values from a run's output directory."""
    out = Path(out_dir)
    track = read_tum(out / 'trajectory_optimized.tum')
    raw = read_tum(out / 'trajectory_raw.tum')
    if not len(track):
        track = read_tum(out / 'odometry_tum.txt')
    if not len(raw):
        raw = track
    points = read_pcd_xyz(out / 'map.pcd') if (out / 'map.pcd').is_file() else np.zeros((0, 3), np.float32)
    loops = 0
    if (out / 'loop_edges.csv').is_file():
        with (out / 'loop_edges.csv').open(newline='') as handle:
            loops = sum(1 for row in csv.reader(handle) if row and not row[0].startswith('#')) - 1
    drift = 0.0
    if len(track) and len(raw) == len(track):
        drift = float(np.max(np.linalg.norm(track[:, 1:4] - raw[:, 1:4], axis=1)))
    distance = float(np.sum(np.linalg.norm(np.diff(track[:, 1:4], axis=0), axis=1))) if len(track) > 1 else 0.0

    issues: list[dict[str, Any]] = []
    reports = sorted(out.glob('*_run_report.json'))
    if reports:
        issues = json.loads(reports[0].read_text()).get('issues', [])
    elif len(raw) > 2:
        times = raw[:, 0].tolist()
        speeds = [0.0] * len(times)  # no speed estimates here: gaps and jumps only
        issues = run_report.analyze(times, raw[:, 1:4].tolist(), raw[:, 4:8].tolist(), speeds)
    t0 = float(raw[0, 0]) if len(raw) else 0.0
    lanelets = 0
    if (out / 'lanelet2_map.osm').is_file():
        lanelets = len(re.findall(r'<tag k="type" v="lanelet"', (out / 'lanelet2_map.osm').read_text()))
    files = [p.name for p in sorted(out.iterdir()) if p.is_file()][:40]
    return {
        'out': str(out), 'track': track, 'points': points, 'loops': max(0, loops), 'drift': drift,
        'distance': distance, 'seconds': float(track[-1, 0] - track[0, 0]) if len(track) > 1 else 0.0,
        'issues': issues, 't0': t0, 'origin': read_origin(out / 'map_projector_info.yaml'),
        'autoware': (out / 'pointcloud_map').is_dir() or (out / 'map.pcd').is_file(), 'lanelets': lanelets,
        'files': files, 'created': datetime.now().strftime('%Y-%m-%d %H:%M'),
    }


# ------------------------------------------------------------------------------- images ---
RAMP = [(0.0, (0x3b, 0x5b, 0xdb)), (0.33, (0x38, 0xd1, 0xff)), (0.68, (0xc0, 0x84, 0xfc)), (1.0, (0xfd, 0xe6, 0x8a))]


def _height_colors(z: np.ndarray, lo: float, hi: float) -> np.ndarray:
    t = np.clip((z - lo) / max(hi - lo, 1e-6), 0, 1)
    out = np.zeros((len(z), 3))
    for (a0, c0), (a1, c1) in zip(RAMP, RAMP[1:]):
        m = (t >= a0) & (t <= a1)
        f = ((t[m] - a0) / (a1 - a0))[:, None]
        out[m] = np.array(c0) * (1 - f) + np.array(c1) * f
    return out.astype(np.uint8)


def top_view(points: np.ndarray, track: np.ndarray, center: tuple[float, float], half: tuple[float, float],
             width: int, z_range: tuple[float, float], mark: tuple[float, float] | None = None):
    """A Pillow image of the map from above: highest point per pixel, coloured by height."""
    from PIL import Image, ImageDraw, ImageFilter

    height = max(1, int(round(width * half[1] / half[0])))
    img = np.zeros((height, width, 3), np.uint8)
    img[:] = (7, 9, 14)
    if len(points):
        px = ((points[:, 0] - (center[0] - half[0])) / (2 * half[0]) * width).astype(np.int64)
        py = (((center[1] + half[1]) - points[:, 1]) / (2 * half[1]) * height).astype(np.int64)
        ok = (px >= 0) & (px < width) & (py >= 0) & (py < height)
        px, py, z = px[ok], py[ok], points[ok, 2]
        order = np.argsort(z)  # later (higher) points overwrite lower ones
        img[py[order], px[order]] = _height_colors(z[order], *z_range)
    image = Image.fromarray(img).filter(ImageFilter.MaxFilter(3))
    draw = ImageDraw.Draw(image)

    def pixel(x: float, y: float) -> tuple[float, float]:
        return ((x - (center[0] - half[0])) / (2 * half[0]) * width, ((center[1] + half[1]) - y) / (2 * half[1]) * height)

    if len(track) > 1:
        draw.line([pixel(x, y) for x, y in track[:, 1:3]], fill=(255, 209, 102), width=max(2, width // 400))
    if mark is not None:
        x, y = pixel(*mark)
        r = max(8, width // 40)
        draw.ellipse([x - r, y - r, x + r, y + r], outline=(248, 113, 113), width=max(3, width // 200))
    return image


def _data_url(image, quality: int = 82) -> str:
    buffer = io.BytesIO()
    image.convert('RGB').save(buffer, 'JPEG', quality=quality)
    return 'data:image/jpeg;base64,' + base64.b64encode(buffer.getvalue()).decode('ascii')


def images(data: dict[str, Any]) -> dict[str, Any]:
    """The overview and each issue's close-up as JPEG data URLs (empty without Pillow or points)."""
    try:
        import PIL  # noqa: F401
    except ImportError:
        return {'overview': None, 'issues': []}
    points, track = data['points'], data['track']
    xy = np.concatenate([points[:, :2], track[:, 1:3]]) if len(track) else points[:, :2]
    if not len(xy):
        return {'overview': None, 'issues': []}
    lo, hi = xy.min(axis=0), xy.max(axis=0)
    center = (float(lo[0] + hi[0]) / 2, float(lo[1] + hi[1]) / 2)
    half = ((hi[0] - lo[0]) / 2 * 1.05 + 1, (hi[1] - lo[1]) / 2 * 1.05 + 1)
    half = (max(half[0], half[1] * 4 / 3), max(half[1], half[0] * 3 / 4))
    z_range = (float(np.percentile(points[:, 2], 2)), float(np.percentile(points[:, 2], 98))) if len(points) else (0.0, 1.0)
    overview = _data_url(top_view(points, track, center, half, 1600, z_range))
    closeups = []
    times = track[:, 0] if len(track) else np.zeros(0)
    for issue in data['issues'][:8]:
        if not len(times):
            closeups.append(None)
            continue
        k = int(np.argmin(np.abs(times - issue['start'])))
        x, y = float(track[k, 1]), float(track[k, 2])
        closeups.append(_data_url(top_view(points, track, (x, y), (30.0, 22.5), 640, z_range, mark=(x, y))))
    return {'overview': overview, 'issues': closeups}


# ------------------------------------------------------------------------------- content ---
def content(data: dict[str, Any], lang: str, pictures: dict[str, Any] | None = None) -> dict[str, Any]:
    """The report as sections of blocks, as report.js reportContent builds it."""
    pictures = pictures or {'overview': None, 'issues': []}
    rows = [
        [tr('source', lang), Path(data['out']).name],
        [tr('duration', lang), f"{data['seconds']:.1f} s"],
        [tr('distance', lang), f"{data['distance']:.1f} m"],
        [tr('poses', lang), f"{len(data['track']):,d}"],
        [tr('points', lang), f"{len(data['points']):,d}"],
        [tr('loops', lang), tr('loops_value', lang, n=data['loops'], m=f"{data['drift']:.2f}") if data['loops'] else tr('loops_none', lang)],
    ]
    sections = [{'heading': tr('summary', lang), 'blocks': [{'kind': 'rows', 'rows': rows}]}]
    if pictures.get('overview'):
        sections.append({'heading': tr('overview', lang), 'blocks': [
            {'kind': 'image', 'src': pictures['overview'], 'alt': tr('overview', lang), 'note': tr('overview_note', lang)}]})
    blocks = []
    for k, issue in enumerate(data['issues'][:8]):
        p = issue.get('params', {})
        kind = issue['kind'] if f"issue_{issue['kind']}" in STRINGS else 'gap'
        text = tr(f'issue_{kind}', lang, t=f"{issue['start'] - data['t0']:.1f}", s=f"{issue['end'] - issue['start']:.1f}",
                  m=f"{p.get('metres', 0.0):.1f}", deg=f"{p.get('degrees', 0.0):.0f}")
        image = pictures['issues'][k] if k < len(pictures.get('issues', [])) else None
        blocks.append({'kind': 'issue', 'n': k + 1, 'text': text, 'next': tr(f'issue_{kind}_next', lang),
                       'image': image, 'alt': tr('issue_image', lang, k=k + 1)})
    sections.append({'heading': tr('issues', lang), 'blocks': blocks or [{'kind': 'text', 'text': tr('issues_none', lang)}]})
    if data['origin']:
        lat, lon = f"{data['origin']['latitude']:.7f}", f"{data['origin']['longitude']:.7f}"
        sections.append({'heading': tr('location', lang), 'blocks': [{
            'kind': 'link', 'text': tr('origin', lang, lat=lat, lon=lon), 'label': 'OpenStreetMap',
            'href': f'https://www.openstreetmap.org/?mlat={lat}&mlon={lon}#map=18/{lat}/{lon}'}]})
    if data['autoware']:
        lanes = tr('autoware_lanes', lang, n=data['lanelets']) if data['lanelets'] else ''
        sections.append({'heading': tr('autoware', lang), 'blocks': [{'kind': 'text', 'text': tr('autoware_text', lang, lanes=lanes)}]})
    sections.append({'heading': tr('files', lang), 'blocks': [{'kind': 'rows', 'small': True, 'rows': [[Path(data['out']).name, ', '.join(data['files'])]]}]})
    return {'title': tr('title', lang), 'created': tr('created', lang, date=data['created']),
            'footer': tr('footer', lang), 'sections': sections}


def to_html(c: dict[str, Any], lang: str) -> str:
    """One self-contained page: inline styles, images as data URLs, no scripts."""
    e = html.escape

    def block(b: dict[str, Any]) -> str:
        if b['kind'] == 'rows':
            cls = ' class="small"' if b.get('small') else ''
            return f'<table{cls}>' + ''.join(f'<tr><th>{e(k)}</th><td>{e(v)}</td></tr>' for k, v in b['rows']) + '</table>'
        if b['kind'] == 'image':
            return f'<img class="map" src="{b["src"]}" alt="{e(b["alt"])}"><p class="note">{e(b["note"])}</p>'
        if b['kind'] == 'issue':
            img = f'<img src="{b["image"]}" alt="{e(b["alt"])}">' if b.get('image') else ''
            return f'<div class="issue"><p><b>{b["n"]}.</b> {e(b["text"])}<br><span class="note">{e(b["next"])}</span></p>{img}</div>'
        if b['kind'] == 'link':
            return f'<p>{e(b["text"])} <a href="{e(b["href"])}">{e(b["label"])}</a></p>'
        return f'<p>{e(b["text"])}</p>'

    sections = '\n'.join(f'<section><h2>{e(s["heading"])}</h2>' + ''.join(block(b) for b in s['blocks']) + '</section>'
                         for s in c['sections'])
    return f'''<!doctype html>
<html lang="{e(lang)}"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>{e(c['title'])}</title>
<style>
  body {{ font: 15px/1.55 system-ui, -apple-system, "Segoe UI", "Noto Sans JP", sans-serif; margin: 0; background: #f6f7f9; color: #1d2330; }}
  main {{ max-width: 860px; margin: 0 auto; padding: 24px 16px 48px; }}
  h1 {{ font-size: 24px; margin: 0 0 4px; }} h2 {{ font-size: 17px; margin: 0 0 10px; }}
  section {{ background: #fff; border: 1px solid #e3e6ec; border-radius: 12px; padding: 16px 18px; margin: 14px 0; }}
  table {{ border-collapse: collapse; width: 100%; }} th {{ text-align: left; font-weight: 600; width: 38%; padding: 4px 8px 4px 0; vertical-align: top; }}
  td {{ padding: 4px 0; }} th, td {{ overflow-wrap: anywhere; }} table.small {{ font-size: 12.5px; }} table.small th {{ font-weight: 500; color: #555c6b; }}
  img {{ max-width: 100%; border-radius: 8px; display: block; background: #07090e; }} img.map {{ margin-top: 4px; }}
  .note {{ color: #636b7a; font-size: 13px; }} .issue {{ border-top: 1px solid #eceef2; padding: 10px 0; }} .issue:first-child {{ border-top: 0; }}
  .issue img {{ max-width: min(420px, 100%); margin-top: 6px; }}
  footer {{ color: #8a909c; font-size: 12px; margin-top: 18px; }}
</style></head>
<body><main>
<h1>{e(c['title'])}</h1>
<p class="note">{e(c['created'])}</p>
{sections}
<footer>{e(c['footer'])}</footer>
</main></body></html>
'''


# ------------------------------------------------------------------------------- PDF ---
PAGE_W, PAGE_H = 595.28, 841.89  # A4 in points
MARGIN = 42.0
SCALE = 2.5  # pixels per point
FONT_CANDIDATES = {
    'ja': ['/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc', '/usr/share/fonts/noto-cjk/NotoSansCJK-Regular.ttc',
           '/usr/share/fonts/google-noto-cjk/NotoSansCJK-Regular.ttc', '/usr/share/fonts/truetype/noto/NotoSansJP-Regular.ttf',
           '/System/Library/Fonts/ヒラギノ角ゴシック W3.ttc', '/System/Library/Fonts/Hiragino Sans GB.ttc',
           'C:/Windows/Fonts/YuGothM.ttc', 'C:/Windows/Fonts/meiryo.ttc', 'C:/Windows/Fonts/msgothic.ttc',
           '/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc'],
    'en': ['/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', '/System/Library/Fonts/Helvetica.ttc',
           '/Library/Fonts/Arial.ttf', 'C:/Windows/Fonts/arial.ttf', 'C:/Windows/Fonts/segoeui.ttf'],
}


def find_font(lang: str) -> str | None:
    """A font file of this computer that has the language's characters, or None."""
    for path in FONT_CANDIDATES['ja' if lang == 'ja' else 'en']:
        if Path(path).is_file():
            return path
    if shutil.which('fc-match'):
        query = ':lang=ja' if lang == 'ja' else 'sans-serif'
        try:
            found = subprocess.run(['fc-match', '-f', '%{file}', query], capture_output=True, text=True, timeout=10).stdout.strip()
        except (OSError, subprocess.SubprocessError):
            found = ''
        if found and Path(found).is_file() and (lang != 'ja' or not found.lower().endswith(('dejavusans.ttf',))):
            return found
    return None


NO_LINE_START = set('、。，．,.)）」』】〕〉》！？!?：；:;ー…・％%')
TOKENS = re.compile(r'[\u3000-\u30ff\u3400-\u9fff\uf900-\ufaff\uff00-\uffef]|[^\s\u3000-\u30ff\u3400-\u9fff\uf900-\ufaff\uff00-\uffef]+|\s+')


def wrap(text: str, width: float, measure) -> list[str]:
    """Lines of at most ``width``: between words in English, characters in Japanese."""
    lines = []
    for paragraph in str(text).split('\n'):
        line = ''
        for token in TOKENS.findall(paragraph) or ['']:
            if line and measure(line + token) > width and token not in NO_LINE_START:
                lines.append(line.rstrip())
                line = '' if token.isspace() else token
            else:
                line += token
                if line and token in NO_LINE_START:
                    continue
            while measure(line) > width and len(line) > 1:
                k = len(line) - 1
                while k > 1 and measure(line[:k]) > width:
                    k -= 1
                lines.append(line[:k])
                line = line[k:]
        lines.append(line.rstrip())
    return lines


def layout(c: dict[str, Any], measure, image_size) -> list[dict[str, Any]]:
    """Pages of drawing operations in points (y down), as report_pdf.js layoutReport."""
    pages: list[dict[str, Any]] = []
    state = {'y': 0.0}
    width = PAGE_W - 2 * MARGIN

    def new_page() -> None:
        pages.append({'ops': [], 'links': []})
        state['y'] = MARGIN

    def ensure(h: float) -> None:
        if state['y'] + h > PAGE_H - MARGIN and state['y'] > MARGIN + 1:
            new_page()

    def text(s: str, size: float = 10.5, color=(29, 35, 48), x: float = MARGIN, w: float = width, lead: float = 1.45) -> None:
        for line in wrap(s, w, lambda t: measure(t, size)):
            ensure(size * lead)
            pages[-1]['ops'].append(('text', x, state['y'] + size, line, size, color))
            state['y'] += size * lead

    def image(src: str, max_w: float, max_h: float) -> None:
        iw, ih = image_size(src)
        s = min(max_w / iw, max_h / ih)
        ensure(ih * s + 4)
        pages[-1]['ops'].append(('image', MARGIN, state['y'], iw * s, ih * s, src))
        state['y'] += ih * s + 6

    note = (99, 107, 122)
    new_page()
    text(c['title'], 20, lead=1.3)
    text(c['created'], 9.5, note)
    state['y'] += 6
    for section in c['sections']:
        ensure(48)
        state['y'] += 8
        pages[-1]['ops'].append(('rect', MARGIN, state['y'], width, 0.8, (227, 230, 236)))
        state['y'] += 10
        text(section['heading'], 13.5, lead=1.35)
        state['y'] += 2
        for b in section['blocks']:
            if b['kind'] == 'rows':
                size = 8.5 if b.get('small') else 10.5
                label_w = width * (0.34 if b.get('small') else 0.36)
                for label, value in b['rows']:
                    left = wrap(label, label_w - 8, lambda t: measure(t, size))
                    right = wrap(value, width - label_w, lambda t: measure(t, size))
                    n = max(len(left), len(right))
                    ensure(n * size * 1.45)
                    for k, line in enumerate(left):
                        pages[-1]['ops'].append(('text', MARGIN, state['y'] + size + k * size * 1.45, line, size, note if b.get('small') else (29, 35, 48)))
                    for k, line in enumerate(right):
                        pages[-1]['ops'].append(('text', MARGIN + label_w, state['y'] + size + k * size * 1.45, line, size, (29, 35, 48)))
                    state['y'] += n * size * 1.45 + 1
            elif b['kind'] == 'image':
                image(b['src'], width, 380)
                text(b['note'], 9.5, note)
            elif b['kind'] == 'issue':
                ensure(120 if b.get('image') else 30)
                text(f"{b['n']}. {b['text']}")
                text(b['next'], 9.5, note, x=MARGIN + 14, w=width - 14)
                if b.get('image'):
                    image(b['image'], 300, 225)
                state['y'] += 4
            elif b['kind'] == 'link':
                text(b['text'])
                ensure(16)
                label = f"{b['label']} >"
                pages[-1]['ops'].append(('text', MARGIN, state['y'] + 10.5, label, 10.5, (29, 78, 216)))
                pages[-1]['links'].append((MARGIN, state['y'], measure(label, 10.5), 15.0, b['href']))
                state['y'] += 16
            else:
                text(b['text'])
    state['y'] += 10
    text(c['footer'], 8.5, note)
    for k, page in enumerate(pages):
        page['ops'].append(('text', PAGE_W - MARGIN - 30, PAGE_H - 22, f'{k + 1} / {len(pages)}', 8.5, note))
    return pages


def build_pdf(pages: list[dict[str, Any]]) -> bytes:
    """A PDF of one JPEG per A4 page (``jpeg``, ``width``, ``height`` in pixels) with URI links."""
    out = bytearray()
    offsets: dict[int, int] = {}

    def obj(n: int, *parts: bytes | str) -> None:
        offsets[n] = len(out)
        out.extend(f'{n} 0 obj\n'.encode())
        for p in parts:
            out.extend(p.encode('latin-1') if isinstance(p, str) else p)
        out.extend(b'\nendobj\n')

    def num(v: float) -> str:
        return f'{round(v, 2):g}'

    def pdf_string(s: str) -> str:
        s = re.sub(r'[\\()]', lambda m: '\\' + m.group(0), s)
        return '(' + ''.join(ch for ch in s if 32 <= ord(ch) < 127) + ')'

    plan = []
    nxt = 3
    for p in pages:
        plan.append({'page': nxt, 'contents': nxt + 1, 'image': nxt + 2, 'links': list(range(nxt + 3, nxt + 3 + len(p['links'])))})
        nxt += 3 + len(p['links'])
    out.extend(b'%PDF-1.4\n%\xe2\xe3\xcf\xd3\n')
    obj(1, '<< /Type /Catalog /Pages 2 0 R >>')
    kids = ' '.join('%d 0 R' % ids['page'] for ids in plan)
    obj(2, f'<< /Type /Pages /Count {len(pages)} /Kids [{kids}] >>')
    for p, ids in zip(pages, plan):
        refs = ' '.join('%d 0 R' % n for n in ids['links'])
        annots = f' /Annots [{refs}]' if ids['links'] else ''
        obj(ids['page'], f"<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {num(PAGE_W)} {num(PAGE_H)}] "
                         f"/Resources << /XObject << /Im0 {ids['image']} 0 R >> >> /Contents {ids['contents']} 0 R{annots} >>")
        draw = f'q {num(PAGE_W)} 0 0 {num(PAGE_H)} 0 0 cm /Im0 Do Q'
        obj(ids['contents'], f'<< /Length {len(draw)} >>\nstream\n{draw}\nendstream')
        obj(ids['image'], f"<< /Type /XObject /Subtype /Image /Width {p['width']} /Height {p['height']} /ColorSpace /DeviceRGB "
                          f"/BitsPerComponent 8 /Filter /DCTDecode /Length {len(p['jpeg'])} >>\nstream\n", p['jpeg'], '\nendstream')
        for (x, y, w, h, uri), n in zip(p['links'], ids['links']):
            obj(n, f'<< /Type /Annot /Subtype /Link /Border [0 0 0] /Rect [{num(x)} {num(PAGE_H - y - h)} {num(x + w)} {num(PAGE_H - y)}] '
                   f'/A << /S /URI /URI {pdf_string(uri)} >> >>')
    xref = len(out)
    out.extend(f'xref\n0 {nxt}\n0000000000 65535 f \n'.encode())
    for n in range(1, nxt):
        out.extend(f'{offsets[n]:010d} 00000 n \n'.encode())
    out.extend(f'trailer\n<< /Size {nxt} /Root 1 0 R >>\nstartxref\n{xref}\n%%EOF\n'.encode())
    return bytes(out)


def to_pdf(c: dict[str, Any], font_path: str | None) -> bytes:
    """The report as A4 pages drawn with Pillow and ``font_path`` (Pillow's own font without one)."""
    from PIL import Image, ImageDraw, ImageFont

    fonts: dict[float, Any] = {}

    def font(size: float):
        if size not in fonts:
            px = max(6, int(round(size * SCALE)))
            fonts[size] = ImageFont.truetype(font_path, px) if font_path else ImageFont.load_default(px)
        return fonts[size]

    decoded: dict[str, Any] = {}

    def picture(src: str):
        if src not in decoded:
            decoded[src] = Image.open(io.BytesIO(base64.b64decode(src.split(',', 1)[1]))).convert('RGB')
        return decoded[src]

    pages = layout(c, lambda t, size: font(size).getlength(t) / SCALE, lambda src: picture(src).size)
    rendered = []
    for page in pages:
        canvas = Image.new('RGB', (int(PAGE_W * SCALE), int(PAGE_H * SCALE)), 'white')
        draw = ImageDraw.Draw(canvas)
        for op in page['ops']:
            if op[0] == 'text':
                _, x, y, line, size, color = op
                draw.text((x * SCALE, y * SCALE), line, font=font(size), fill=color, anchor='ls')
            elif op[0] == 'rect':
                _, x, y, w, h, color = op
                draw.rectangle([x * SCALE, y * SCALE, (x + w) * SCALE, (y + h) * SCALE], fill=color)
            else:
                _, x, y, w, h, src = op
                canvas.paste(picture(src).resize((max(1, int(w * SCALE)), max(1, int(h * SCALE)))), (int(x * SCALE), int(y * SCALE)))
        buffer = io.BytesIO()
        canvas.save(buffer, 'JPEG', quality=88)
        rendered.append({'jpeg': buffer.getvalue(), 'width': canvas.width, 'height': canvas.height, 'links': page['links']})
    return build_pdf(rendered)


def write(out_dir: str | Path, lang: str = 'en', html_path: str | Path | None = None,
          pdf_path: str | Path | None = None) -> dict[str, Any]:
    """Writes report.html and report.pdf for a run's output directory; returns what was written."""
    out = Path(out_dir)
    data = collect(out, lang)
    pictures = images(data)
    html_file = Path(html_path) if html_path else out / 'report.html'
    html_file.write_text(to_html(content(data, lang, pictures), lang), encoding='utf-8')
    result: dict[str, Any] = {'html': str(html_file), 'pdf': None, 'issues': len(data['issues']),
                              'points': int(len(data['points'])), 'images': pictures['overview'] is not None}
    if pictures['overview'] is None and len(data['points']):
        result['note'] = 'images and the PDF need Pillow: pip install "lidarslam[gsplat]"'
        return result
    try:
        import PIL  # noqa: F401
    except ImportError:
        return result
    pdf_lang = lang
    font_path = find_font(lang)
    if lang == 'ja' and font_path is None:
        pdf_lang = 'en'
        font_path = find_font('en')
        result['note'] = 'no Japanese font found on this computer: the PDF is in English'
    pdf_file = Path(pdf_path) if pdf_path else out / 'report.pdf'
    pdf_file.write_bytes(to_pdf(content(data, pdf_lang, pictures), font_path))
    result['pdf'] = str(pdf_file)
    result['pdf_lang'] = pdf_lang
    return result


def main_args(args: Any) -> int:
    """python -m lidarslam share-report OUT_DIR [--lang en|ja] [--html F] [--pdf F]."""
    result = write(args.out_dir, args.lang, args.html, args.pdf)
    print(json.dumps(result, indent=2, ensure_ascii=False))
    return 0

