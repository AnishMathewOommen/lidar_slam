"""Diagnostic (after the result, not preregistered): score each Oxford Spires update of
short_overlap_chain.sh with and without its height corrections (store_from_session_uncorrected, no
store_submap_poses). Run from the bench directory with the overlay, oxford/ and
lifelong/accuracy/ on sys.path."""
import sys, json, tempfile
from pathlib import Path
import numpy as np, spires_ape
from store_ape import umeyama
from lidarslam.store import Store
from lidarslam.height_check import submap_poses
rm = lambda x: round(float(np.sqrt(np.mean(np.sum(x ** 2, 1)))), 3)
for site, seqs in [('keble', ['2024-03-12-keble-college-0%d' % i for i in (2, 3, 4, 5)]),
                   ('observatory', ['2024-03-13-observatory-quarter-01', '2024-03-13-observatory-quarter-02']),
                   ('blenheim', ['2024-03-14-blenheim-palace-01', '2024-03-14-blenheim-palace-02', '2024-03-14-blenheim-palace-05'])]:
    st = Store.open(site + '/store')
    d = spires_ape.collect(st, 'gt', seqs)
    b = d['0000']
    R, t = umeyama(b['store'], b['truth'])
    for e, seq in zip(st.sessions[1:], seqs[1:]):
        v = d[e['id']]
        cor = v['store'] @ R.T + t - v['truth']
        u = e.get('store_from_session_uncorrected')
        if u is None:
            print(site, seq, 'no uncorrected transform'); continue
        with tempfile.TemporaryDirectory() as tmp:
            for f in st.session_dir(e['id']).iterdir():
                if f.name != 'store_submap_poses.npy':
                    (Path(tmp) / f.name).symlink_to(f.resolve())
            p = submap_poses([tmp], [np.asarray(u)])[0][v['index'], :3, 3]
        unc = p @ R.T + t - v['truth']
        print(site, seq, 'corrected h/v', rm(cor[:, :2]), rm(cor[:, 2:]), '| uncorrected h/v', rm(unc[:, :2]), rm(unc[:, 2:]))
