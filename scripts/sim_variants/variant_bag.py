#!/usr/bin/env python3
"""variant_bag.py SRC_BAG SIM_DIR OUT_BAG: a rosbag2 whose LiDAR scans are SIM_DIR's simulated scans (example 165
output: NNNNNN.bin + times.txt) and whose other topics (IMU) are SRC_BAG's over the same time span.

Each source LiDAR message whose stamp is within 0.05 s of a simulated scan's time is replaced by that scan (same
header and fields, x y z intensity f32); source LiDAR messages without a simulated scan are dropped."""
import sys
from pathlib import Path
import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.rosbag2 import Writer
from rosbags.typesys import Stores, get_typestore
src, sim, out = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
times = np.loadtxt(sim / 'times.txt', ndmin=1)
lo, hi = times[0] - 0.05, times[-1] + 0.05
ts = get_typestore(Stores.LATEST); conns = {}; nscan = nother = 0
with AnyReader([src], default_typestore=ts) as r, Writer(out, version=8) as w:
    for c, t, raw in r.messages(connections=list(r.connections)):
        if c.msgtype == 'sensor_msgs/msg/PointCloud2':
            m = r.deserialize(raw, c.msgtype); stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            k = int(np.argmin(np.abs(times - stamp)))
            if abs(times[k] - stamp) > 0.05:
                continue
            pts = np.fromfile(sim / f'{k:06d}.bin', '<f4').reshape(-1, 4)
            fields = [ts.types['sensor_msgs/msg/PointField'](name=n, offset=4 * i, datatype=7, count=1)
                      for i, n in enumerate(('x', 'y', 'z', 'intensity'))]
            m = ts.types['sensor_msgs/msg/PointCloud2'](header=m.header, height=1, width=len(pts), fields=fields,
                is_bigendian=False, point_step=16, row_step=16 * len(pts),
                data=np.frombuffer(pts.astype('<f4').tobytes(), np.uint8), is_dense=True)
            raw = ts.serialize_cdr(m, c.msgtype); nscan += 1
        else:
            if not lo <= t * 1e-9 < hi:
                continue
            nother += 1
        if c.topic not in conns:
            conns[c.topic] = w.add_connection(c.topic, c.msgtype, typestore=ts)
        w.write(conns[c.topic], t, raw)
print(f'{out}: {nscan} scans of {len(times)}, {nother} other messages')
