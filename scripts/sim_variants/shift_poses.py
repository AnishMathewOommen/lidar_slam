#!/usr/bin/env python3
"""Move every pose of a TUM trajectory sideways in its own frame.

    python3 shift_poses.py IN.tum OUT.tum D

D metres to the left (the sensor's +y; negative = right). The result is the exact ground truth of scans simulated
at those poses (scripts/sim_variants/README.md)."""
import sys

import numpy as np
from scipy.spatial.transform import Rotation as R

a = np.loadtxt(sys.argv[1], ndmin=2)
a[:, 1:4] += R.from_quat(a[:, 4:8]).apply([0.0, float(sys.argv[3]), 0.0])
np.savetxt(sys.argv[2], a, fmt='%.9f')
