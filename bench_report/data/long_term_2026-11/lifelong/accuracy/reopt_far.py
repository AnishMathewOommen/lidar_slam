"""Re-optimize far-off new sessions (preregistered, roadmap "Re-optimizing far-off new sessions").

  reopt_far.py BENCH OUT.json
"""
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import reopt_new  # noqa: E402
from reopt_loo import MIN_OBSERVATIONS  # noqa: E402

DAYS = ['2012-01-08', '2012-02-04', '2012-02-12', '2012-02-19']
FAR_M = 0.50


def main(bench, out):
    rows = []
    for arm in ('second_T', 'second_O'):
        part = Path(out).with_name(f'reopt_far_{arm}.json')
        if not part.is_file():
            reopt_new.main(bench, str(part), arm, *DAYS)
        rows += [{**r, 'arm': arm} for r in json.load(open(part))['sessions']]
    far = [r for r in rows if r['horizontal_rmse_before_m'] >= FAR_M]
    b = float(np.median([r['horizontal_rmse_before_m'] for r in far]))
    a = float(np.median([r['horizontal_rmse_after_m'] for r in far]))
    rise = max(r['horizontal_rmse_after_m'] - r['horizontal_rmse_before_m'] for r in rows)
    rule = {'far_off': len(far), 'min_kept_far': min(r['kept'] for r in far),
            'far_median_before_m': round(b, 4), 'far_median_after_m': round(a, 4),
            'change': round(a / b - 1, 4), 'max_rise_m': round(float(rise), 4),
            'holds': bool(all(r['kept'] >= MIN_OBSERVATIONS for r in far) and a <= 0.9 * b and
                          rise <= 0.10)}
    json.dump({'sessions': rows, 'rule': rule}, open(out, 'w'), indent=1)
    print(json.dumps(rule))


if __name__ == '__main__':
    main(*sys.argv[1:3])
