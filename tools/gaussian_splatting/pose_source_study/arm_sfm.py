"""Camera-only SfM arm: COLMAP (pycolmap) on the 199 images, SIFT, sequential matching
(overlap 10), intrinsics fixed to the KITTI calibration. Writes poses (world-from-camera)."""
import shutil
import sys
import time

import numpy as np
import pycolmap

from common import FRAMES, WORK, cam2_calib

overlap = int(sys.argv[1]) if len(sys.argv) > 1 else 10
tag = sys.argv[2] if len(sys.argv) > 2 else 'sfm'
img = WORK / 'exp/images'
out = WORK / f'exp/{tag}'
shutil.rmtree(out, ignore_errors=True)
out.mkdir(parents=True)
db = out / 'database.db'
_, _, K, w, h = cam2_calib()
t0 = time.time()
reader = pycolmap.ImageReaderOptions()
reader.camera_model = 'PINHOLE'
reader.camera_params = f'{K[0,0]},{K[1,1]},{K[0,2]},{K[1,2]}'
pycolmap.extract_features(db, img, camera_mode=pycolmap.CameraMode.SINGLE, reader_options=reader)
pairing = pycolmap.SequentialPairingOptions()
pairing.overlap = overlap
pycolmap.match_sequential(db, pairing_options=pairing)
opts = pycolmap.IncrementalPipelineOptions()
opts.ba_refine_focal_length = False
opts.ba_refine_principal_point = False
opts.ba_refine_extra_params = False
maps = pycolmap.incremental_mapping(db, img, out / 'sparse', options=opts)
dt = time.time() - t0
best = max(maps.values(), key=lambda r: r.num_reg_images())
print('models', len(maps), 'registered', best.num_reg_images(), '/', len(FRAMES), f'{dt:.0f}s')
rows = []
for im in best.images.values():
    T = np.linalg.inv(np.vstack([im.cam_from_world().matrix(), [0, 0, 0, 1]]))
    rows.append([int(im.name.split('.')[0])] + list(T[:3].ravel()))
np.savetxt(out / 'poses.txt', np.array(sorted(rows)), header='frame T_w_c(3x4 row-major)')
best.write_text(str(out / 'sparse'))
(out / 'time.txt').write_text(f'{dt:.1f}\n{len(maps)} models, best {best.num_reg_images()} registered\n')
