"""Animation of the surface displacement of the NCLT store over fourteen months (development).

  render_displacement.py RENDER.npz FRAME_DIR

RENDER.npz holds ``base`` (both sessions' points, 0.4 m voxels) and the result of
lidarslam.displacement.displacement for 0000 (2012-01-15) -> 0019 (2013-02-23): ``cores``,
``distance``, ``significant``. The numbers shown are passed in TEXT below, from summarize().
Writes PNG frames; encode with ffmpeg.
"""

from pathlib import Path
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

W, H, SS = 960, 540, 2
w, h = W * SS, H * SS
BG = np.array([6, 9, 16], float) / 255
FONT = '/usr/share/fonts/opentype/inter/Inter-{}.otf'
TEXT = {'lod': '9.8 cm', 'fill': '+116 m³', 'cut': '−89 m³', 'share': '13.5%'}
INTRO, SWEEP, HOLD = 24, 96, 60
CLIP = 0.6


def font(size, weight='SemiBold'):
    return ImageFont.truetype(FONT.format(weight), size)


def camera(az, el, dist, target, fov=45):
    az, el = np.radians(az), np.radians(el)
    eye = target + dist * np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
    f = target - eye
    f /= np.linalg.norm(f)
    r = np.cross(f, [0, 0, 1])
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    fpx = 0.5 * w / np.tan(np.radians(fov) / 2)

    def proj(p):
        d = np.asarray(p, float) - eye
        z = d @ f
        zz = np.maximum(z, 1e-6)
        return np.c_[w / 2 + fpx * (d @ r) / zz, h / 2 - fpx * (d @ u) / zz], z
    return proj


class Layer:
    def __init__(self):
        self.index, self.colour = [], []

    def add(self, xy, z, colour, size=1):
        colour = np.broadcast_to(np.asarray(colour, float), (len(z), 3))
        ok = (z > 1) & (xy[:, 0] >= 0) & (xy[:, 0] < w - size) & (xy[:, 1] >= 0) & (xy[:, 1] < h - size)
        xy, colour = xy[ok].astype(np.int64), colour[ok]
        for dx in range(size):
            for dy in range(size):
                if size > 3 and (dx - size / 2 + .5) ** 2 + (dy - size / 2 + .5) ** 2 > (size / 2) ** 2:
                    continue
                self.index.append((xy[:, 1] + dy) * w + xy[:, 0] + dx)
                self.colour.append(colour)

    def image(self):
        out = np.zeros((h, w, 3))
        if self.index:
            index, colour = np.concatenate(self.index), np.concatenate(self.colour)
            for c in range(3):
                out[..., c] = np.bincount(index, weights=colour[:, c], minlength=w * h).reshape(h, w)
        return out


def diverging(d):
    """Cut (negative) blue to cyan, fill (positive) orange to red."""
    t = np.clip(np.abs(d) / CLIP, 0, 1)[:, None]
    cut = (1 - t) * np.array([0.35, 0.85, 1.0]) + t * np.array([0.15, 0.35, 1.0])
    fill = (1 - t) * np.array([1.0, 0.78, 0.30]) + t * np.array([1.0, 0.22, 0.20])
    return np.where((d < 0)[:, None], cut, fill)


def main() -> int:
    data = np.load(sys.argv[1])
    out = Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    base = data['base'].astype(float)
    cores, distance, significant = data['cores'].astype(float), data['distance'], data['significant']
    centre = np.r_[np.median(base[:, :2], 0), 0.0]
    extent = np.percentile(np.linalg.norm(base[:, :2] - centre[:2], axis=1), 95)
    zlo, zhi = np.percentile(base[:, 2], [5, 95])
    t = np.clip((base[:, 2] - zlo) / (zhi - zlo), 0, 1)[:, None]
    base_colour = (0.02 + 0.04 * t) * np.array([0.6, 0.75, 1.0]) + 0.008
    sig = significant.astype(bool)
    moved, still = cores[sig], cores[~sig]
    moved_colour = diverging(distance[sig])
    size = np.where(np.abs(distance[sig]) > 0.3, 7, 5)
    sweep_axis = np.array([np.cos(np.radians(30)), np.sin(np.radians(30))])
    key = (moved[:, :2] - centre[:2]) @ sweep_axis
    k_lo, k_hi = key.min(), key.max()
    frames = INTRO + SWEEP + HOLD
    for n in range(frames):
        az = -130 + 80 * n / frames
        proj = camera(az, 48 - 10 * n / frames, extent * 3.3, centre + [0, -extent * 0.1, 0])
        img, glow = Layer(), Layer()
        xy, z = proj(base)
        img.add(xy, z, base_colour, 2)
        xy, z = proj(still)
        img.add(xy, z, np.array([0.05, 0.06, 0.08]), 2)
        front = k_lo + (k_hi - k_lo) * np.clip((n - INTRO) / SWEEP, 0, 1) if n >= INTRO else -np.inf
        shown = key <= front
        if shown.any():
            near_front = np.clip(1.0 - (front - key[shown]) / ((k_hi - k_lo) * 0.08), 0, 1)
            boost = (1.0 + 1.5 * near_front)[:, None] if n < INTRO + SWEEP else 1.0
            for s in (5, 7):
                pick = size[shown] == s
                xy, z = proj(moved[shown][pick])
                glow.add(xy, z, (moved_colour[shown][pick] * 0.28 * (boost[pick] if np.ndim(boost) else boost)), s)
        img = 1.0 - np.exp(-1.4 * img.image())
        g = np.clip(glow.image(), 0, 1)
        bloom = np.asarray(Image.fromarray((g * 255).astype(np.uint8)).filter(
            ImageFilter.GaussianBlur(7 * SS)), float) / 255
        frame = np.clip(BG + img + g + 0.7 * bloom, 0, 1)
        im = Image.fromarray((frame * 255).astype(np.uint8)).resize((W, H), Image.LANCZOS)
        a = np.asarray(im, float)
        ramp = np.ones(W)
        ramp[:340] = np.linspace(0.12, 1, 340)
        im = Image.fromarray((a * ramp[None, :, None] + (1 - ramp[None, :, None]) * BG * 255).astype(np.uint8))
        d = ImageDraw.Draw(im)
        d.text((22, 18), 'Long-term map store  ·  NCLT', font=font(14, 'Medium'), fill=(140, 155, 180))
        d.text((22, 38), 'What moved in fourteen months', font=font(25), fill=(240, 244, 250))
        d.text((22, 72), '2012-01-15  →  2013-02-23', font=font(15, 'Regular'), fill=(170, 180, 200))
        if n >= INTRO:
            p = min(1.0, (n - INTRO) / SWEEP)
            d.text((22, 116), 'surfaces that moved more than', font=font(13, 'Regular'), fill=(170, 180, 200))
            d.text((22, 133), f'the {TEXT["lod"]} level of detection', font=font(13, 'Regular'), fill=(170, 180, 200))
            d.text((22, 152), TEXT['share'] if p >= 1 else '…', font=font(34), fill=(240, 244, 250))
        if n >= INTRO + SWEEP:
            d.text((22, 214), 'fill', font=font(13, 'Regular'), fill=(170, 180, 200))
            d.text((22, 230), TEXT['fill'], font=font(28), fill=(255, 120, 90))
            d.text((150, 214), 'cut', font=font(13, 'Regular'), fill=(170, 180, 200))
            d.text((150, 230), TEXT['cut'], font=font(28), fill=(90, 170, 255))
            d.text((22, 274), 'on upward-facing surfaces', font=font(12, 'Regular'), fill=(140, 150, 170))
        ly = H - 74
        d.text((22, ly), 'displacement along the surface normal', font=font(12, 'Regular'), fill=(160, 170, 188))
        for j in range(220):
            v = (j / 219 * 2 - 1) * CLIP
            c = diverging(np.array([v]))[0] if abs(v) > 0.02 else np.array([0.3, 0.3, 0.35])
            d.line((22 + j, ly + 20, 22 + j, ly + 31), fill=tuple(int(x * 255) for x in c))
        for v, label in ((-CLIP, '−0.6 m'), (0, '0'), (CLIP, '+0.6 m')):
            x = 22 + (v / CLIP + 1) / 2 * 219
            d.text((x - 14, ly + 35), label, font=font(11, 'Regular'), fill=(160, 170, 188))
        d.text((W - 300, H - 26), 'python -m lidarslam store displacement', font=font(12, 'Regular'), fill=(150, 160, 180))
        im.save(out / f'f{n:04d}.png')
        if n % 30 == 0:
            print('frame', n, flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
