"""Store E and the NCLT ground truth against NCLT's RTK GPS (preregistered, roadmap "Is NCLT's
0.4 m floor the ground truth's?").

  rtk_floor.py STORE BENCH RTK_DIR OUT.json

RTK_DIR/<day>/gps_rtk.csv and gps_rtk_err.csv for each session date.
"""
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from store_ape import collect, DAYS, umeyama  # noqa: E402

MAX_ERR = 0.10
MAX_GAP_S = 1.1
MIN_SESSIONS = 10
MIN_SUBMAPS = 100
# NCLT development kit origin and earth radii (read_gps.py).
LAT0, LNG0 = 0.738167915410646, -1.46098650670922
RE, RP = 6378135.0, 6356750.0


def local_xy(lat, lng):
    if len(lat) == 0:
        return np.zeros((0, 2))
    if np.max(np.abs(lat)) > 2 * np.pi:
        lat, lng = np.radians(lat), np.radians(lng)
    r_ns = (RE * RP) ** 2 / ((RE * np.cos(LAT0)) ** 2 + (RP * np.sin(LAT0)) ** 2) ** 1.5
    r_ew = RE ** 2 / np.sqrt((RE * np.cos(LAT0)) ** 2 + (RP * np.sin(LAT0)) ** 2)
    return np.stack([np.sin(lat - LAT0) * r_ns, np.sin(lng - LNG0) * r_ew * np.cos(LAT0)], 1)


def rtk(rtk_dir, day):
    gps = np.loadtxt(Path(rtk_dir) / day / 'gps_rtk.csv', delimiter=',', ndmin=2)
    err = np.loadtxt(Path(rtk_dir) / day / 'gps_rtk_err.csv', delimiter=',', ndmin=2)
    error = dict(zip(err[:, 0].astype(np.int64), err[:, 1]))
    e = np.array([error.get(int(u), np.inf) for u in gps[:, 0]])
    good = (e <= MAX_ERR) & (gps[:, 1] != 0) & np.isfinite(gps[:, 3]) & np.isfinite(gps[:, 4])
    stats = {'samples': int(len(gps)), 'kept': int(good.sum()),
             'modes': {str(int(m)): int((gps[:, 1] == m).sum()) for m in np.unique(gps[:, 1])},
             'error_quantiles': [round(float(q), 4) for q in
                                 np.quantile(err[:, 1], [0.1, 0.5, 0.9])] if len(err) else []}
    return gps[good, 0] * 1e-6, local_xy(gps[good, 3], gps[good, 4]), stats


def interpolate(stamps, t, xy):
    i = np.searchsorted(t, stamps)
    ok = (i > 0) & (i < len(t))
    i = np.clip(i, 1, max(len(t) - 1, 1))
    ok &= (t[i] - t[i - 1]) <= MAX_GAP_S
    w = np.where(ok, (stamps - t[i - 1]) / np.maximum(t[i] - t[i - 1], 1e-9), 0)[:, None]
    return ok, (1 - w) * xy[i - 1] + w * xy[i]


def fit(positions, headings, reference, iterations=20):
    """One 2D rigid transform (a mirror allowed: NCLT's frames are north-east, the store's x-y)
    plus one body-frame offset: reference ≈ R (p + H l) + t. Returns the better of the two."""
    flip = np.diag([1.0, -1.0])
    best = None
    for mirror in (False, True):
        target = reference @ flip if mirror else reference
        placed, offset = _fit(positions, headings, target, iterations)
        if mirror:
            placed = placed @ flip
        residual = float(np.mean(np.sum((placed - reference) ** 2, 1)))
        if best is None or residual < best[0]:
            best = (residual, placed, offset)
    return best[1], best[2]


def plain(positions, reference):
    """One 2D rigid transform, a mirror allowed."""
    zero = np.zeros((len(positions), 2, 2))
    return fit(positions, zero, reference)[0]


def _fit(positions, headings, reference, iterations):
    offset = np.zeros(2)
    for _ in range(iterations):
        moved = positions + np.einsum('nij,j->ni', headings, offset)
        r3, t3 = umeyama(np.c_[moved, np.zeros(len(moved))], np.c_[reference, np.zeros(len(moved))])
        r, t = r3[:2, :2], t3[:2]
        a = np.einsum('ij,njk->nik', r, headings).reshape(-1, 2)
        b = (reference - positions @ r.T - t).reshape(-1)
        offset = np.linalg.lstsq(a, b, rcond=None)[0]
    moved = positions + np.einsum('nij,j->ni', headings, offset)
    return moved @ r.T + t, offset


def main(store_path, bench, rtk_dir, out):
    from lidarslam.store import Store
    data = collect(Store.open(store_path), Path(bench))
    rows, parts = [], {k: [] for k in ('store', 'truth', 'rtk', 'hs', 'ht', 'sid')}
    for k, (sid, v) in enumerate(data.items()):
        day = DAYS[k]
        t, xy, stats = rtk(rtk_dir, day)
        ok, ref = interpolate(v['stamps'], t, xy) if len(t) > 1 else (np.zeros(len(v['stamps']), bool), None)
        gt = np.load(Path(bench) / 'gt' / f'{day}.npy')
        gt_t = gt[:, 0] * 1e-6
        yaw = np.interp(v['stamps'], gt_t, np.unwrap(gt[:, 6]))
        rows.append({'session': sid, 'day': day, 'rtk': stats, 'submaps_with_rtk': int(ok.sum())})
        if ok.sum() < MIN_SUBMAPS:
            continue
        parts['store'].append(v['store'][ok, :2])
        parts['truth'].append(v['truth'][ok, :2])
        parts['rtk'].append(ref[ok])
        parts['hs'].append(v['rotations'][ok][:, :2, :2])
        c, s = np.cos(yaw[ok]), np.sin(yaw[ok])
        parts['ht'].append(np.stack([np.stack([c, -s], 1), np.stack([s, c], 1)], 1))
        parts['sid'].append(np.full(int(ok.sum()), k))
    report = {'sessions': rows}
    sessions = len(parts['sid'])
    if sessions:
        cat = {k: np.concatenate(v) for k, v in parts.items()}
        a, offset_a = fit(cat['store'], cat['hs'], cat['rtk'])
        b, offset_b = fit(cat['truth'], cat['ht'], cat['rtk'])
        c = plain(cat['store'], cat['truth'])
        per = {'a_store_vs_rtk': (a, cat['rtk']), 'b_truth_vs_rtk': (b, cat['rtk']),
               'c_store_vs_truth': (c, cat['truth'])}
        medians = {}
        for name, (x, y) in per.items():
            values = []
            for k in np.unique(cat['sid']):
                m = cat['sid'] == k
                rmse = float(np.sqrt(np.mean(np.sum((x[m] - y[m]) ** 2, 1))))
                rows[k][name + '_m'] = round(rmse, 4)
                values.append(rmse)
            medians[name] = round(float(np.median(values)), 4)
        a_m, b_m, c_m = medians['a_store_vs_rtk'], medians['b_truth_vs_rtk'], medians['c_store_vs_truth']
        verdict = 'undecided'
        if sessions >= MIN_SESSIONS:
            if b_m >= 0.25 and a_m <= c_m - 0.10:
                verdict = 'ground_truth'
            elif b_m <= 0.15 and a_m >= c_m - 0.05:
                verdict = 'store'
        report['rule'] = {'sessions': sessions, **medians,
                          'antenna_offset_store_m': [round(float(x), 3) for x in offset_a],
                          'antenna_offset_truth_m': [round(float(x), 3) for x in offset_b],
                          'verdict': verdict}
    else:
        report['rule'] = {'sessions': 0, 'verdict': 'undecided'}
    json.dump(report, open(out, 'w'), indent=1)
    print(json.dumps(report['rule']))


if __name__ == '__main__':
    main(*sys.argv[1:5])
