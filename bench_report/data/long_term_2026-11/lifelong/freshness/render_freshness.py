"""Animation of the freshness map (development, roadmap).

  render_freshness.py FRAMES.npz FRAME_DIR

FRAMES.npz is written by freshness_map.py --frames. Writes PNG frames: the store's map from above,
each 0.5 m cell coloured by days since a session last observed it, the sessions' paths lit as
they are added, and the share of the map observed in the last 30 days next to what the first map
alone would give. Encode with ffmpeg.
"""

from __future__ import annotations

from datetime import datetime, timezone
from pathlib import Path
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

W, H, SS = 960, 540, 2
BG = np.array([7, 10, 18], float) / 255
FONT = '/usr/share/fonts/opentype/inter/Inter-{}.otf'
# days since last observed -> colour (fresh is bright cyan-white, stale is dim deep red)
STOPS = [(0, (0.80, 1.00, 1.00)), (30, (0.20, 0.85, 0.95)), (90, (0.30, 0.55, 1.00)),
         (180, (0.75, 0.35, 0.95)), (365, (0.85, 0.20, 0.35)), (500, (0.45, 0.10, 0.18))]


def colour(age):
    xs = np.array([s[0] for s in STOPS], float)
    cs = np.array([s[1] for s in STOPS], float)
    return np.stack([np.interp(age, xs, cs[:, c]) for c in range(3)], -1)


def font(size, weight='SemiBold'):
    return ImageFont.truetype(FONT.format(weight), size)


def main() -> int:
    data = np.load(sys.argv[1], allow_pickle=True)
    out = Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    width, height, cell = int(data['width']), int(data['height']), float(data['cell'])
    origin = data['origin'] * cell
    days, stamps, last, paths = data['days'], data['stamps'], data['last'], data['paths']
    # fit the map into the left 600 x 470 px (supersampled), north up
    box_w, box_h = 600 * SS, 470 * SS
    scale = min(box_w / width, box_h / height)
    ox, oy = 24 * SS + (box_w - width * scale) / 2, 50 * SS + (box_h - height * scale) / 2
    ys, xs = np.divmod(np.arange(width * height), width)
    px = (ox + xs * scale).astype(int)
    py = (oy + (height - 1 - ys) * scale).astype(int)
    size = max(1, int(np.ceil(scale)))

    def to_px(xy):
        g = (xy - origin) / cell
        return np.c_[ox + g[:, 0] * scale, oy + (height - 1 - g[:, 1]) * scale]

    sequence = [i for i in range(len(stamps)) for _ in range(2)] + [len(stamps) - 1] * 30
    first_day = days.min()
    for n, f in enumerate(sequence):
        now = stamps[f]
        seen = np.isfinite(last[f])
        age = now - last[f][seen]
        img = np.ones((H * SS, W * SS, 3)) * BG
        c = colour(age) * np.clip(1.0 - age / 900.0, 0.45, 1.0)[:, None]
        for dx in range(size):
            for dy in range(size):
                img[np.clip(py[seen] + dy, 0, H * SS - 1), np.clip(px[seen] + dx, 0, W * SS - 1)] = c
        glow = np.zeros_like(img)
        im = Image.fromarray((np.clip(glow, 0, 1) * 255).astype(np.uint8))
        draw = ImageDraw.Draw(im)
        for i, d in enumerate(days):
            since = now - d
            if 0 <= since < 25:
                p = to_px(paths[i])
                a = 1.0 - since / 25.0
                draw.line([tuple(v) for v in p], fill=(int(255 * a), int(255 * a), int(255 * a)), width=2 * SS)
        glow = np.asarray(im, float) / 255
        bloom = np.asarray(im.filter(ImageFilter.GaussianBlur(8 * SS)), float) / 255
        fresh = seen.copy()
        fresh[seen] = age < 2
        img = np.clip(np.maximum(img, glow) + 0.7 * bloom, 0, 1)
        frame = Image.fromarray((img * 255).astype(np.uint8)).resize((W, H), Image.LANCZOS)
        d = ImageDraw.Draw(frame)
        date = datetime.fromtimestamp(now * 86400, timezone.utc).date().isoformat()
        n_sessions = int(np.sum(days <= now + 1e-6))
        d.text((24, 18), 'Long-term map store  ·  NCLT, 14 months', font=font(15, 'Medium'), fill=(150, 165, 190))
        x0 = 650
        d.text((x0, 60), date, font=font(34), fill=(240, 244, 250))
        d.text((x0, 104), f'{n_sessions} of {len(days)} sessions in the map', font=font(16, 'Regular'), fill=(190, 198, 212))
        recent = float(np.mean(age <= 30)) if len(age) else 0.0
        stale = float(np.mean(age > 180)) if len(age) else 0.0
        d.text((x0, 150), 'Seen in the last 30 days', font=font(15, 'Regular'), fill=(190, 198, 212))
        d.text((x0, 170), f'{recent * 100:.0f}%', font=font(44), fill=(120, 230, 245))
        first_only = 100.0 if now - first_day <= 30 else 0.0
        d.text((x0, 226), f'first map alone: {first_only:.0f}%', font=font(15, 'Regular'), fill=(140, 150, 170))
        d.text((x0, 262), 'Not seen for over 180 days', font=font(15, 'Regular'), fill=(190, 198, 212))
        d.text((x0, 282), f'{stale * 100:.0f}%', font=font(44), fill=(235, 90, 120))
        first_stale = 100.0 if now - first_day > 180 else 0.0
        d.text((x0, 338), f'first map alone: {first_stale:.0f}%', font=font(15, 'Regular'), fill=(140, 150, 170))
        # legend
        ly = 410
        d.text((x0, ly), 'days since last observed', font=font(13, 'Regular'), fill=(160, 170, 188))
        for j in range(260):
            col = colour(np.array([j * 500 / 259.0]))[0]
            d.line((x0 + j, ly + 22, x0 + j, ly + 34), fill=tuple(int(v * 255) for v in col))
        for v in (0, 30, 90, 180, 365):
            x = x0 + v * 259 / 500
            d.text((x - 4, ly + 38), str(v), font=font(12, 'Regular'), fill=(160, 170, 188))
        d.text((x0, 482), 'Each drive finds itself in the map,\nrefreshes what it sees and removes\nwhat has gone.',
               font=font(14, 'Regular'), fill=(200, 206, 220))
        frame.save(out / f'f{n:04d}.png')
    print('frames', len(sequence))
    return 0


if __name__ == '__main__':
    sys.exit(main())
