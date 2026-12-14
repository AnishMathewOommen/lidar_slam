"""Split each store session's ground-truth error into its own shape and its placement.

Reads store_ape.json and writes, per session, the 3D RMSE after the one store-to-truth
transform, after fitting the session on its own, and the difference (the part the placement in
the store adds), with medians for sessions 0001-0005 and 0015-0019.
Usage: placement_split.py STORE_APE_JSON OUT_JSON
"""
import json
import statistics
import sys


def main(src, out):
    sessions = json.load(open(src))['sessions']
    rows = [{'session': s['session'], 'day': s['day'], 'store_fit_rmse_m': s['rmse_m'],
             'own_fit_rmse_m': s['own_fit_rmse_m'],
             'placement_m': round(s['rmse_m'] - s['own_fit_rmse_m'], 4)} for s in sessions]

    def med(key, lo, hi):
        return round(statistics.median(r[key] for r in rows[lo:hi + 1]), 4)

    summary = {f'{k}_{name}': med(k, lo, hi) for k in ('store_fit_rmse_m', 'own_fit_rmse_m', 'placement_m')
               for name, lo, hi in (('0001_0005', 1, 5), ('0015_0019', 15, 19))}
    json.dump({'sessions': rows, 'summary': summary}, open(out, 'w'), indent=1)
    print(json.dumps(summary))


if __name__ == '__main__':
    main(*sys.argv[1:3])
