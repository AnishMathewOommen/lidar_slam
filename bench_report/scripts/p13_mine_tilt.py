#!/usr/bin/env python3
"""Tilt error of an estimate against the accelerometer: in 20 s windows, the angle between the mean measured gravity
(IMU frame = LiDAR frame up to translation on this rig) and the estimate's world down seen in the body frame
(bench_report/data/mine_2026-12-02/plan.txt).  usage: p13_mine_tilt.py BAG EST_tum.txt"""
import sys, numpy as np
from scipy.spatial.transform import Rotation as R
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore
bag, tum = sys.argv[1:3]
st = get_typestore(Stores.ROS1_NOETIC); A = []
with Reader(bag) as r:
    c = [c for c in r.connections if c.topic == '/robot/imu/data']
    for c_, t, raw in r.messages(connections=c):
        m = st.deserialize_ros1(raw, c_.msgtype); a = m.linear_acceleration
        A.append([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, a.x, a.y, a.z])
A = np.array(A); e = np.loadtxt(tum); Rs = R.from_quat(e[:, 4:8]); out = []
for s in np.arange(e[0, 0], e[-1, 0] - 20, 20):
    k = (A[:, 0] >= s) & (A[:, 0] < s + 20); g = -A[k, 1:4].mean(0)
    j = (e[:, 0] >= s) & (e[:, 0] < s + 20); d = np.mean(Rs[j].inv().apply([0, 0, -1]), axis=0)
    out.append(np.degrees(np.arccos(np.dot(g, d) / np.linalg.norm(g) / np.linalg.norm(d))))
print('tilt err deg: mean %.2f max %.2f  [%s]' % (np.mean(out), np.max(out), ' '.join('%.1f' % x for x in out)))
