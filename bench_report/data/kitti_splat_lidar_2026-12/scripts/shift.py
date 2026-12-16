"""shift.py IN.tum OUT.tum D: move each pose D m to the left (sensor y)."""
import sys, numpy as np
from scipy.spatial.transform import Rotation as R
a = np.loadtxt(sys.argv[1]); d = float(sys.argv[3])
a[:, 1:4] += R.from_quat(a[:, 4:8]).apply([0.0, d, 0.0])
np.savetxt(sys.argv[2], a, fmt='%.9f')
