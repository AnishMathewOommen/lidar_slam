#!/usr/bin/env python3
"""Run `python3 -m lidarslam map` on every simulated variant of a contract and judge it against the exact truth.

    python3 check_variants.py CONTRACT.json OUT_DIR [--bags BAG_ROOT] [--markdown SUMMARY.md]

A variant's data is either `packed` (a compact_variant.py file in this repository, unpacked into OUT_DIR/bags) or a
`bag` under BAG_ROOT. For each variant: the odometry ATE against its truth (ate_exact.py) must not exceed baseline x
tolerance ratio; a result that differs from the baseline at all is flagged as changed (the runs are deterministic).
Exit status 1 if any variant fails or does not run."""
import argparse
import json
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from ate_exact import ate, load_tum  # noqa: E402
from compact_variant import unpack  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('contract')
    ap.add_argument('out_dir')
    ap.add_argument('--bags', help='directory of the variant bags named by `bag`')
    ap.add_argument('--markdown')
    a = ap.parse_args()
    c = json.loads(Path(a.contract).read_text())
    repo = Path(__file__).resolve().parents[2]
    ext = c['extrinsic_lidar2base_quat_xyzw_xyz']
    ratio = c['tolerance']['ratio']
    out = Path(a.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    rows, ok_all = [], True
    for v in c['variants']:
        run = out / v['name']
        if 'packed' in v:
            bag = out / 'bags' / v['name']
            if not bag.exists():
                unpack(repo / v['packed'], bag)
        else:
            if not a.bags:
                sys.exit(f"{v['name']}: the contract names a bag; pass --bags")
            bag = Path(a.bags) / v['bag']
        cmd = [sys.executable, '-m', 'lidarslam', 'map', str(bag),
               '--odometry-params', str(repo / c['odometry_params']), '--out', str(run),
               '-p', 'extrinsic_lidar2base_quat_xyzw_xyz:=[' + ','.join(map(str, ext)) + ']']
        for b in c['backend_params']:
            cmd += ['--backend-params', str(repo / b)]
        with open(out / f"{v['name']}.log", 'w') as log:
            code = subprocess.call(cmd, stdout=log, stderr=subprocess.STDOUT)
        est = run / 'odometry_tum.txt'
        if code != 0 or not est.exists():
            rows.append((v['name'], None, v['baseline_odometry_ate_m'], 'FAIL (no trajectory)'))
            ok_all = False
            continue
        rmse, _, _ = ate(load_tum(repo / v['truth']), load_tum(est), ext)
        base = v['baseline_odometry_ate_m']
        if rmse > base * ratio:
            verdict = 'FAIL'
            ok_all = False
        elif round(rmse, 3) != base:
            verdict = 'pass (changed)'
        else:
            verdict = 'pass'
        rows.append((v['name'], rmse, base, verdict))
    md = [f"## Simulated variants: {c['name']}", '',
          f"Odometry ATE against the exact truth; fails above baseline x {ratio}.", '',
          '| variant | odometry ATE | baseline | verdict |', '|---|---:|---:|---|']
    for name, rmse, base, verdict in rows:
        md.append(f"| {name} | {'-' if rmse is None else f'{rmse:.3f} m'} | {base:.3f} m | {verdict} |")
    text = '\n'.join(md) + '\n'
    print(text)
    if a.markdown:
        Path(a.markdown).write_text(text)
    return 0 if ok_all else 1


if __name__ == '__main__':
    sys.exit(main())
