"""``python -m lidarslam share-report``: the browser app's shareable report from a run's output.

A synthetic output directory (map.pcd, trajectories with a gap and a jump, loop edges, a GNSS
origin) gives report.html with every section, the issues, the OpenStreetMap link and no script or
local path, and report.pdf: A4 JPEG pages with a valid xref and the link annotation.
"""

from __future__ import annotations

from pathlib import Path
import re

import numpy as np
import pytest

pytest.importorskip('lidarslam')
from lidarslam import share_report  # noqa: E402


def _write_run(out: Path) -> None:
    out.mkdir(parents=True)
    rng = np.random.default_rng(3)
    pts = rng.uniform([-20, -10, -1], [60, 10, 4], size=(5000, 3)).astype('<f4')
    header = ('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
              f'WIDTH {len(pts)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(pts)}\nDATA binary\n')
    (out / 'map.pcd').write_bytes(header.encode() + pts.tobytes())
    times = np.arange(0, 40, 0.1)
    times[200:] += 2.0  # 2 s of missing data at 20 s
    xs = times * 1.0
    xs[300:] += 6.0  # a 6 m jump at 32 s
    rows = [f'{t:.6f} {x:.4f} 0 0 0 0 0 1' for t, x in zip(times, xs)]
    (out / 'trajectory_raw.tum').write_text('\n'.join(rows) + '\n')
    (out / 'trajectory_optimized.tum').write_text('\n'.join(rows) + '\n')
    (out / 'loop_edges.csv').write_text('from,to,fitness,tx,ty,tz,qx,qy,qz,qw\n1,30,0.1,0,0,0,0,0,0,1\n')
    (out / 'map_projector_info.yaml').write_text(
        'projector_type: LocalCartesian\nvertical_datum: WGS84\nmap_origin:\n  latitude: 35.6812362\n'
        '  longitude: 139.7671252\n')


@pytest.mark.parametrize('lang', ['en', 'ja'])
def test_share_report(tmp_path: Path, lang: str) -> None:
    run = tmp_path / 'parking_lot_run'
    _write_run(run)
    result = share_report.write(run, lang)
    page = Path(result['html']).read_text(encoding='utf-8')
    for key in ('summary', 'issues', 'location', 'autoware'):
        assert share_report.tr(key, lang) in page, key
    assert result['issues'] >= 2
    assert share_report.tr('issue_gap', lang, t='19.9', s='2.1') in page
    assert 'openstreetmap.org/?mlat=35.6812362&amp;mlon=139.7671252' in page
    assert '5,000' in page and 'parking_lot_run' in page
    assert '<script' not in page.lower()
    assert str(tmp_path) not in page, 'no local path in a report to share'

    if result['pdf'] is None:  # without Pillow: the HTML only, and it says why
        assert 'Pillow' in result.get('note', '') or not result['images']
        return
    assert page.count('data:image/jpeg;base64,') >= 2  # the overview and close-ups
    pdf = Path(result['pdf']).read_bytes()
    assert pdf.startswith(b'%PDF-1.4') and pdf.rstrip().endswith(b'%%EOF')
    text = pdf.decode('latin-1')
    xref = int(re.search(r'startxref\n(\d+)', text).group(1))
    assert text[xref:].startswith('xref')
    for k, line in enumerate(l for l in text[xref:].split('\n')[3:] if l.endswith(' n ')):
        assert text[int(line[:10]):].startswith(f'{k + 1} 0 obj'), k
    pages = text.count('/Type /Page ')
    assert pages >= 1 and text.count('/Subtype /Image') == pages
    assert '/URI (https://www.openstreetmap.org/?mlat=35.6812362&mlon=139.7671252#map=18/' in text


def test_wrap_keeps_punctuation_off_line_starts() -> None:
    measure = lambda s: sum(10 if ord(c) > 0x3000 else 5.5 for c in s)  # noqa: E731
    for width in range(40, 130, 7):
        lines = share_report.wrap('戻ってループ閉じ込みで補正できるようにしてください、知っている場所。（例）です。', width, measure)
        assert all(not line[:1] in '、。）' for line in lines[1:]), lines
    assert share_report.wrap('the quick brown fox', 50, lambda s: len(s) * 5.5) == ['the quick', 'brown fox']
