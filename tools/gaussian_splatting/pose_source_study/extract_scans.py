"""Velodyne scans of the segment frames from the fetched bag -> exp/scans.npz (velodyne frame)."""
import numpy as np
from rosbags.highlevel import AnyReader
from pathlib import Path

from common import FRAMES, WORK

stamps = np.loadtxt(WORK / 'euroc0018/frames.csv', delimiter=',', skiprows=1)
t_of = {int(f): ts * 1e-9 for f, ts in stamps}
scans = []
with AnyReader([WORK / 'lidar_seg/bag']) as r:
    con = [c for c in r.connections if c.topic == '/kitti/velo']
    for c, t, raw in r.messages(connections=con):
        m = r.deserialize(raw, c.msgtype)
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        a = np.frombuffer(m.data, dtype=np.float32).reshape(-1, m.point_step // 4)[:, :3]
        scans.append((st, a.copy()))
st = np.array([s for s, _ in scans])
out = {}
for f in FRAMES:
    i = int(np.argmin(np.abs(st - t_of[f])))
    out[str(f)] = scans[i][1]
print(len(scans), 'scans; max dt', max(abs(st[np.argmin(np.abs(st - t_of[f]))] - t_of[f]) for f in FRAMES))
np.savez(WORK / 'exp/scans.npz', **out)
