#!/usr/bin/env python3
"""Pack a simulated-variant rosbag2 into one small file, or rebuild the rosbag2 from it.

    compact_variant.py pack BAG OUT.npz.xz [--stride S]
    compact_variant.py unpack IN.npz.xz OUT_BAG

The simulated scans (RobotNativeEngine example 165, KITTI HDL-64 layout) sit on an exact grid: 64 rings at elevation
2 - k * 26.8 / 63 deg, columns at azimuth j * 0.2 deg. Each scan is stored as a 64 x (1800 / S) range image in 2 mm
units (0 = no return), keeping every S-th column; the other topics (IMU) are stored as their raw CDR bytes. Unpacking
writes x y z intensity(=0) f32 points in the scan's original order (columns by azimuth, rings top to bottom)."""
import argparse
import io
import json
import lzma
import sys
from pathlib import Path

import numpy as np

RINGS, COLS = 64, 1800
EL_TOP, EL_SPAN, AZ_STEP = 2.0, 26.8, 0.2
UNIT = 0.002


def directions(stride):
    el = np.radians(EL_TOP - np.arange(RINGS) * EL_SPAN / (RINGS - 1))
    az = np.radians(np.arange(0, COLS, stride) * AZ_STEP)
    d = np.stack([np.cos(el)[:, None] * np.cos(az)[None, :], np.cos(el)[:, None] * np.sin(az)[None, :],
                  np.broadcast_to(np.sin(el)[:, None], (RINGS, len(az)))], -1)
    return d  # (RINGS, cols, 3)


def pack(bag, out, stride):
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore
    ts = get_typestore(Stores.LATEST)
    images, scan_meta, other_raw, other_meta, topics = [], [], [], [], {}
    worst = 0.0
    with AnyReader([Path(bag)], default_typestore=ts) as r:
        for c, t, raw in r.messages(connections=list(r.connections)):
            topics[c.topic] = c.msgtype
            if c.msgtype != 'sensor_msgs/msg/PointCloud2':
                other_raw.append(np.frombuffer(bytes(raw), np.uint8))
                other_meta.append((c.topic, int(t)))
                continue
            m = r.deserialize(raw, c.msgtype)
            p = np.frombuffer(m.data, '<f4').reshape(-1, m.point_step // 4)[:, :3].astype(np.float64)
            rng = np.linalg.norm(p, axis=1)
            el = np.degrees(np.arcsin(p[:, 2] / rng))
            az = np.degrees(np.arctan2(p[:, 1], p[:, 0])) % 360.0
            k = np.rint((EL_TOP - el) / (EL_SPAN / (RINGS - 1))).astype(int)
            j = np.rint(az / AZ_STEP).astype(int) % COLS
            if k.min() < 0 or k.max() >= RINGS:
                sys.exit(f'{bag}: a point is off the 64-ring grid')
            img = np.zeros((RINGS, COLS), np.uint16)
            q = np.rint(rng / UNIT)
            if q.max() >= 65535:
                sys.exit(f'{bag}: a range beyond {65534 * UNIT} m')
            img[k, j] = q.astype(np.uint16)
            back = directions(1)[k, j] * rng[:, None]
            worst = max(worst, float(np.abs(back - p).max()))
            images.append(img[:, ::stride])
            scan_meta.append({'t': int(t), 'topic': c.topic, 'frame_id': m.header.frame_id,
                              'sec': int(m.header.stamp.sec), 'nanosec': int(m.header.stamp.nanosec)})
    if worst > 0.01:
        sys.exit(f'{bag}: the scans are not on the grid (worst direction residual {worst:.4f} m)')
    lengths = np.array([len(a) for a in other_raw], np.int64)
    meta = {'stride': stride, 'unit_m': UNIT, 'topics': topics, 'scans': scan_meta, 'other': other_meta}
    buf = io.BytesIO()
    np.savez(buf, ranges=np.stack(images), other=np.concatenate(other_raw) if other_raw else np.zeros(0, np.uint8),
             other_lengths=lengths, meta=np.frombuffer(json.dumps(meta).encode(), np.uint8))
    Path(out).write_bytes(lzma.compress(buf.getvalue(), preset=9 | lzma.PRESET_EXTREME))
    print(f'{out}: {len(images)} scans (stride {stride}), {len(other_raw)} other messages, '
          f'{Path(out).stat().st_size / 1e6:.2f} MB')


def unpack(src, out):
    from rosbags.rosbag2 import Writer
    from rosbags.typesys import Stores, get_typestore
    ts = get_typestore(Stores.LATEST)
    z = np.load(io.BytesIO(lzma.decompress(Path(src).read_bytes())), allow_pickle=False)
    meta = json.loads(z['meta'].tobytes())
    ranges, other, lengths = z['ranges'], z['other'], z['other_lengths']
    dirs = directions(meta['stride']).transpose(1, 0, 2).reshape(-1, 3)  # column-major, rings top to bottom
    Header = ts.types['std_msgs/msg/Header']
    Time = ts.types['builtin_interfaces/msg/Time']
    Field = ts.types['sensor_msgs/msg/PointField']
    Cloud = ts.types['sensor_msgs/msg/PointCloud2']
    fields = [Field(name=n, offset=4 * i, datatype=7, count=1) for i, n in enumerate(('x', 'y', 'z', 'intensity'))]
    msgs = []
    for img, s in zip(ranges, meta['scans']):
        r = img.T.reshape(-1).astype(np.float64) * meta['unit_m']
        keep = r > 0
        pts = np.zeros((int(keep.sum()), 4), '<f4')
        pts[:, :3] = dirs[keep] * r[keep, None]
        m = Cloud(header=Header(stamp=Time(sec=s['sec'], nanosec=s['nanosec']), frame_id=s['frame_id']), height=1,
                  width=len(pts), fields=fields, is_bigendian=False, point_step=16, row_step=16 * len(pts),
                  data=np.frombuffer(pts.tobytes(), np.uint8), is_dense=True)
        msgs.append((s['t'], s['topic'], ts.serialize_cdr(m, 'sensor_msgs/msg/PointCloud2')))
    offsets = np.concatenate([[0], np.cumsum(lengths)])
    for i, (topic, t) in enumerate(meta['other']):
        msgs.append((t, topic, other[offsets[i]:offsets[i + 1]]))
    msgs.sort(key=lambda m: m[0])
    conns = {}
    with Writer(Path(out), version=8) as w:
        for t, topic, raw in msgs:
            if topic not in conns:
                conns[topic] = w.add_connection(topic, meta['topics'][topic], typestore=ts)
            w.write(conns[topic], t, raw)
    print(f'{out}: {len(ranges)} scans, {len(meta["other"])} other messages')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    p = sub.add_parser('pack')
    p.add_argument('bag')
    p.add_argument('out')
    p.add_argument('--stride', type=int, default=1, choices=(1, 2, 4, 8))
    u = sub.add_parser('unpack')
    u.add_argument('src')
    u.add_argument('out')
    a = ap.parse_args()
    if a.cmd == 'pack':
        pack(a.bag, a.out, a.stride)
    else:
        unpack(a.src, a.out)


if __name__ == '__main__':
    main()
