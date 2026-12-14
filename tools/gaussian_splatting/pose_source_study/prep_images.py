"""Resize the 199 segment images (image_02) to SCALE into exp/images/<frame>.png."""
from pathlib import Path

from PIL import Image

from common import FRAMES, SCALE, SYNC, WORK, cam2_calib

out = WORK / 'exp/images'
out.mkdir(parents=True, exist_ok=True)
_, _, _, w, h = cam2_calib()
for f in FRAMES:
    src = SYNC / f'image_02/data/{f:010d}.png'
    if not src.exists():
        src = WORK / f'lidar_seg/image_02/{f:010d}.jpg'
    Image.open(src).convert('RGB').resize((w, h), Image.LANCZOS).save(out / f'{f:06d}.png')
print(len(FRAMES), 'images', w, h, 'from', src.parent)
