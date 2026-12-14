"""Animation of three robots sharing a store through the map server (development, roadmap).

  render_map_server.py RENDER.npz FRAME_DIR

RENDER.npz is written by prepare_render.py. The robots' progress follows their log time (all
start together), their commits come in the order the server logged them (server_events.log), and
the numbers shown are those of the run (robots.jsonl). Writes PNG frames; encode with ffmpeg.
"""

from pathlib import Path
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

W, H, SS = 960, 540, 2
w, h = W * SS, H * SS
BG = np.array([6, 9, 16], float) / 255
FONT = '/usr/share/fonts/opentype/inter/Inter-{}.otf'
# session -> (name, day, colour, log seconds, anchor seconds, committed id, concurrent with)
ROBOTS = {
    16: ('Robot A', '2012-11-04', (0.30, 0.90, 1.00), 499.8, 3.6, '0016', '0015'),
    17: ('Robot B', '2012-11-16', (1.00, 0.38, 0.85), 569.8, 25.4, '0017', '0015, 0016'),
    15: ('Robot C', '2012-11-17', (1.00, 0.76, 0.28), 439.8, 3.5, '0015', None),
}
INTRO, MAIN, OUTRO = 14, 150, 46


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
    """Additive point splats collected for one frame and summed once (np.bincount)."""

    def __init__(self):
        self.index, self.colour = [], []

    def add(self, xy, z, colour, size=1):
        colour = np.broadcast_to(np.asarray(colour, float), (len(z), 3))
        ok = (z > 1) & (xy[:, 0] >= 0) & (xy[:, 0] < w - size) & (xy[:, 1] >= 0) & (xy[:, 1] < h - size)
        xy, colour = xy[ok].astype(np.int64), colour[ok]
        offsets = [(dx, dy) for dx in range(size) for dy in range(size)
                   if size <= 3 or (dx - size / 2 + .5) ** 2 + (dy - size / 2 + .5) ** 2 <= (size / 2) ** 2]
        for dx, dy in offsets:
            self.index.append((xy[:, 1] + dy) * w + xy[:, 0] + dx)
            self.colour.append(colour)

    def image(self):
        out = np.zeros((h, w, 3))
        if self.index:
            index, colour = np.concatenate(self.index), np.concatenate(self.colour)
            for c in range(3):
                out[..., c] = np.bincount(index, weights=colour[:, c], minlength=w * h).reshape(h, w)
        return out


def main() -> int:
    data = np.load(sys.argv[1])
    out = Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    base = data['base'].astype(float)
    centre = np.r_[np.median(base[:, :2], 0), 0.0]
    extent = np.percentile(np.linalg.norm(base[:, :2] - centre[:2], axis=1), 95)
    zlo, zhi = np.percentile(base[:, 2], [5, 95])
    t = np.clip((base[:, 2] - zlo) / (zhi - zlo), 0, 1)[:, None]
    base_colour = (0.025 + 0.05 * t) * np.array([0.55, 0.75, 1.0]) + 0.01
    server = centre + [0, 0, extent * 0.35]
    robots = {}
    for k in ROBOTS:
        robots[k] = (data[f'points_{k}'].astype(float), data[f'submap_{k}'], data[f'path_{k}'].astype(float))
    longest = max(v[3] for v in ROBOTS.values())
    finish_order = sorted(ROBOTS, key=lambda k: ROBOTS[k][3])
    frames = INTRO + MAIN + OUTRO
    for n in range(frames):
        main_t = np.clip((n - INTRO) / (MAIN - 1), 0, 1) * longest
        az = -120 + 50 * n / frames
        proj = camera(az, 50 - 8 * n / frames, extent * 3.6, centre + [0, -extent * 0.12, 0])
        img = Layer()
        xy, z = proj(base)
        img.add(xy, z, base_colour, 2)
        glow = Layer()
        lines = []
        for k, (points, submap, path) in robots.items():
            name, day, colour, log_s, anchor_s, committed, concurrent = ROBOTS[k]
            colour = np.array(colour)
            progress = min(1.0, main_t / log_s)
            upto = int(progress * (len(path) - 1))
            if n >= INTRO and upto > 0:
                seen = submap <= upto
                xy, z = proj(points[seen])
                img.add(xy, z, colour * 0.07, 2)
                trail = np.concatenate([np.linspace(path[i], path[i + 1], 6) for i in range(upto)])
                xy, z = proj(trail + [0, 0, 1.0])
                glow.add(xy, z, colour * 0.5, 3)
            head = path[upto] + [0, 0, 1.0]
            if n >= INTRO and progress < 1.0:
                xy, z = proj(head[None])
                glow.add(xy, z, colour * 1.6, 12)
            # pull beams in the intro, push beam when the robot finishes
            beam = None
            if n < INTRO:
                beam = (server, path[0], (n + 1) / INTRO)
            elif progress >= 1.0:
                since = main_t - log_s if n < INTRO + MAIN else longest - log_s + (n - INTRO - MAIN) * 12
                if since < 60:
                    beam = (path[-1], server, min(1.0, since / 30 + 0.05))
            if beam is not None:
                a, b, f = beam
                pts = np.linspace(a, a + (b - a) * f, 160)
                xy, z = proj(pts)
                glow.add(xy, z, colour * 0.9, 3)
            lines.append((k, progress, main_t >= anchor_s))
        xy, z = proj(server[None])
        glow.add(xy, z, np.array([1.0, 1.0, 1.0]) * 1.4, 16)
        img = 1.0 - np.exp(-1.4 * img.image())  # tone-map the additive splats
        g = np.clip(glow.image(), 0, 1)
        bloom = np.asarray(Image.fromarray((g * 255).astype(np.uint8)).filter(
            ImageFilter.GaussianBlur(9 * SS)), float) / 255
        frame = np.clip(BG + img + g + 1.3 * bloom, 0, 1)
        im = Image.fromarray((frame * 255).astype(np.uint8)).resize((W, H), Image.LANCZOS)
        # dark band behind the text
        a = np.asarray(im, float)
        ramp = np.ones(W)
        ramp[:360] = np.linspace(0.12, 1, 360)
        a = a * ramp[None, :, None] + (1 - ramp[None, :, None]) * BG * 255
        im = Image.fromarray(a.astype(np.uint8))
        d = ImageDraw.Draw(im)
        sx, sy = proj(server[None])[0][0] / SS
        d.text((sx + 14, sy - 10), 'map server', font=font(14, 'Medium'), fill=(235, 240, 250))
        d.text((22, 18), 'Long-term map store  ·  NCLT', font=font(14, 'Medium'), fill=(140, 155, 180))
        d.text((22, 38), 'One map server, three robots', font=font(25), fill=(240, 244, 250))
        d.text((22, 72), 'All start at once with no initial pose', font=font(14, 'Regular'), fill=(170, 180, 200))
        y = 110
        events = []
        if n < INTRO:
            events.append(((200, 210, 230), 'each robot pulls 15 sessions'))
        for k, progress, anchored in lines:
            name, day, colour, log_s, anchor_s, committed, concurrent = ROBOTS[k]
            c255 = tuple(int(v * 255) for v in colour)
            status = 'pulling' if n < INTRO else ('done' if progress >= 1 else
                                                  ('mapping' if anchored else 'searching the map'))
            d.ellipse((22, y + 5, 32, y + 15), fill=c255)
            d.text((40, y), f'{name}  {day}', font=font(15), fill=(235, 240, 250))
            d.text((40, y + 19), status + (f'  ·  anchored in {anchor_s:.1f} s' if anchored and n >= INTRO else ''),
                   font=font(12, 'Regular'), fill=(170, 180, 200))
            y += 46
        y += 8
        d.text((22, y), 'server log', font=font(12, 'Medium'), fill=(140, 155, 180))
        y += 20
        for k in finish_order:
            name, day, colour, log_s, anchor_s, committed, concurrent = ROBOTS[k]
            if main_t >= log_s or n >= INTRO + MAIN:
                c255 = tuple(int(v * 255) for v in colour)
                text = f'{name} pushed  →  committed {committed}'
                d.text((22, y), text, font=font(13, 'Regular'), fill=c255)
                if concurrent:
                    d.text((40, y + 17), f'concurrent with {concurrent}', font=font(12, 'Regular'), fill=(160, 170, 190))
                    y += 17
                y += 22
        if n >= INTRO + MAIN + 6:
            d.text((22, y + 4), 'bundle rebuilt  ·  18 sessions  ·  171 cells', font=font(14), fill=(140, 235, 170))
        if n >= INTRO + MAIN + 16:
            d.text((22, H - 44), 'Sessions through the server are byte-identical to the same robots',
                   font=font(12, 'Regular'), fill=(170, 180, 200))
            d.text((22, H - 27), 'sharing one store directory.  python -m lidarslam serve STORE',
                   font=font(12, 'Regular'), fill=(170, 180, 200))
        im.save(out / f'f{n:04d}.png')
        if n % 25 == 0:
            print('frame', n, flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
