"""3D animation of why Christ Church 03 was refused (development, roadmap).

  render_height_levels_3d.py STORE CLOUD.bin FRAME_DIR

STORE is the Christ Church store of oxford_chain.sh with the refused session 0002 still in it;
CLOUD.bin is its exported map (STORE/export/map.pcd) as float32 x, y, z, intensity rows (any PCD
reader, e.g. a few lines of PCL). Writes PNG frames; encode with ffmpeg, as for
docs/assets/images/long_term_two_levels_christ_church.gif:

  ffmpeg -framerate 12 -i FRAME_DIR/f%04d.png -vf "tpad=stop_mode=clone:stop_duration=2,fps=8,\
scale=480:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=128[p];[b][p]paletteuse=dither=none" OUT.gif

Data: Oxford Spires (CC BY-NC-SA 4.0). No ground truth is read.
"""
import sys, numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont
from scipy.spatial import cKDTree
import matplotlib
from lidarslam.height_check import submap_poses
from lidarslam.store import Store

store_dir, cloud_bin, out_dir = sys.argv[1:4]
st = Store.open(store_dir); ses = st.sessions
P = submap_poses([st.session_dir(e['id']) for e in ses], [np.asarray(e.get('store_from_session', np.eye(4))) for e in ses])
ref = np.concatenate([p[:, :3, 3] for p in P]); tree = cKDTree(ref[:, :2])
upd = submap_poses([st.session_dir('0002')], [np.eye(4)])[0][:, :3, 3]
med = np.full(len(upd), np.nan); near = np.full(len(upd), np.nan)
for i, q in enumerate(upd):
    n = tree.query_ball_point(q[:2], 1.5)
    if len(n) >= 3:
        z = ref[n, 2]; med[i] = np.median(z); near[i] = z[np.argmin(abs(z - q[2]))]
bad = np.abs(upd[:, 2] - med) > 1.5
focus = upd[bad].mean(0)

pts = np.fromfile(cloud_bin, dtype=np.float32).reshape(-1, 4)[:, :3].astype(np.float64)
R = 42.0
keep = np.linalg.norm(pts[:, :2] - focus[:2], axis=1) < R
pts = pts[keep]
rng = np.random.default_rng(0)
if len(pts) > 900000: pts = pts[rng.choice(len(pts), 900000, replace=False)]
pts = pts[pts[:, 2] < 9.0]
zlo, zhi = -1.0, 6.0
col = matplotlib.colormaps['cool'](np.clip((pts[:, 2] - zlo) / (zhi - zlo), 0, 1))[:, :3]
col = 0.25 + 0.75 * col  # lift darks
print('points', len(pts))
zone = np.linalg.norm(ref[:, :2] - focus[:2], axis=1) < 6
uu = np.linalg.svd(ref[zone, :2] - ref[zone, :2].mean(0))[2][0]
nn = np.array([-uu[1], uu[0]])
slab_d = np.abs((pts[:, :2] - focus[:2]) @ nn)
view_az = np.degrees(np.arctan2(nn[1], nn[0]))

W, H, SS = 960, 540, 2
w, h = W * SS, H * SS
BG = np.array([7, 10, 18], float) / 255
font = lambda s, b='SemiBold': ImageFont.truetype(f'/usr/share/fonts/opentype/inter/Inter-{b}.otf', s)

def camera(az, el, dist, target, fov=50):
    az, el = np.radians(az), np.radians(el)
    eye = target + dist * np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
    f = target - eye; f /= np.linalg.norm(f)
    r = np.cross(f, [0, 0, 1]); r /= np.linalg.norm(r); u = np.cross(r, f)
    fpx = 0.5 * w / np.tan(np.radians(fov) / 2)
    def proj(p):
        d = p - eye
        x, y, z = d @ r, d @ u, d @ f
        return np.c_[w / 2 + fpx * x / np.maximum(z, 1e-6), h / 2 - fpx * y / np.maximum(z, 1e-6)], z
    return proj

def splat(img, depth, xy, z, c, size=1, alpha=1.0):
    ok = (z > 0.5) & (xy[:, 0] >= 0) & (xy[:, 0] < w - size) & (xy[:, 1] >= 0) & (xy[:, 1] < h - size)
    xy, z, c = xy[ok].astype(int), z[ok], c[ok]
    fade = np.clip(1.3 - z / 90.0, 0.25, 1.0)[:, None]
    o = np.argsort(-z)
    xy, z, c, fade = xy[o], z[o], c[o], fade[o]
    r2 = (size / 2.0) ** 2
    for dx in range(size):
        for dy in range(size):
            if size > 4 and (dx - size / 2 + 0.5) ** 2 + (dy - size / 2 + 0.5) ** 2 > r2:
                continue
            img[xy[:, 1] + dy, xy[:, 0] + dx] = img[xy[:, 1] + dy, xy[:, 0] + dx] * (1 - alpha) + c * fade * alpha

def ease(t): return t * t * (3 - 2 * t)
def lerp(a, b, t): return a + (b - a) * t

# timeline
F_ORBIT, F_TRAIL, F_FOCUS, F_HOLD = 48, 60, 36, 40
frames = F_ORBIT + F_TRAIL + F_FOCUS + F_HOLD
order = np.arange(len(upd))
centre_wide = np.array([focus[0], focus[1], 0.0])
centre_zoom = focus.copy(); centre_zoom[2] = 1.6
GREEN, RED, WHITE = np.array([0.35, 1.0, 0.55]), np.array([1.0, 0.25, 0.3]), np.array([1, 1, 1.0])

def line3d(a, b, n=80): return np.linspace(a, b, n)

out = []
for k in range(frames):
    if k < F_ORBIT:
        t = k / F_ORBIT; az, el, dist, tgt = lerp(-150, -95, t), 32, 70, centre_wide
        n_trail = 0; stage = 0
    elif k < F_ORBIT + F_TRAIL:
        t = (k - F_ORBIT) / F_TRAIL; az, el, dist, tgt = lerp(-95, -60, t), 32, 70, centre_wide
        n_trail = int(ease(t) * len(upd)); stage = 1
    elif k < F_ORBIT + F_TRAIL + F_FOCUS:
        t = ease((k - F_ORBIT - F_TRAIL) / F_FOCUS)
        az, el, dist, tgt = lerp(-60, view_az, t), lerp(32, 6, t), lerp(70, 24, t), lerp(centre_wide, centre_zoom, t)
        n_trail = len(upd); stage = 2
    else:
        t = (k - F_ORBIT - F_TRAIL - F_FOCUS) / F_HOLD
        az, el, dist, tgt = view_az + lerp(0, 12, t), lerp(6, 10, t), 24, centre_zoom
        n_trail = len(upd); stage = 3
    proj = camera(az, el, dist, tgt)
    img = np.ones((h, w, 3)) * BG
    if stage >= 2:
        width = 60.0 if stage == 2 and t < 0.05 else lerp(60.0, 2.5, min(1.0, t * 1.6)) if stage == 2 else 2.5
        vis = slab_d < width
        xy, z = proj(pts[vis]); splat(img, None, xy, z, col[vis], size=2, alpha=0.9)
    else:
        xy, z = proj(pts); splat(img, None, xy, z, col, size=2, alpha=0.85)
    glow = np.zeros((h, w, 3))
    if n_trail > 1:
        # trail: densify the submap path
        seg = np.concatenate([line3d(upd[i], upd[i + 1], 12) for i in range(n_trail - 1)])
        xy, z = proj(seg); splat(glow, None, xy, z, np.tile(WHITE * 0.9, (len(seg), 1)), size=4)
        shown = np.arange(n_trail)
        cmp_ = shown[~np.isnan(med[shown])]
        cc = np.array([RED if bad[i] else GREEN for i in cmp_])
        if stage >= 2:
            pulse = 0.5 + 0.5 * np.sin(k * 0.5)
        for i, c in zip(cmp_, cc):
            sz = 22 if bad[i] else 14
            if bad[i] and stage >= 2: sz = int(22 + 10 * pulse)
            xy, z = proj(upd[i][None]); splat(glow, None, xy, z, c[None], size=sz)
        if stage >= 2:
            a = min(1.0, (k - F_ORBIT - F_TRAIL) / 12)
            for i in np.where(bad)[0]:
                p0 = upd[i].copy(); p1 = upd[i].copy(); p1[2] = med[i]
                seg = line3d(p0, p1, 90)[::3]
                xy, z = proj(seg); splat(glow, None, xy, z, np.tile(RED * a, (len(seg), 1)), size=6)
                xy, z = proj(p1[None]); splat(glow, None, xy, z, (np.array([1.0, 0.85, 0.3]) * a)[None], size=16)
    g = Image.fromarray((np.clip(glow, 0, 1) * 255).astype(np.uint8))
    bloom = np.asarray(g.filter(ImageFilter.GaussianBlur(10 * SS)), float) / 255
    img = np.clip(img * (glow.sum(2, keepdims=True) == 0) + glow + 1.6 * bloom, 0, 1)
    im = Image.fromarray((img * 255).astype(np.uint8)).resize((W, H), Image.LANCZOS)
    band = np.asarray(im, float)
    ramp = np.ones(H); ramp[:110] = np.linspace(0.15, 1, 110); ramp[-110:] = np.linspace(1, 0.15, 110)
    im = Image.fromarray((band * ramp[:, None, None] + (1 - ramp[:, None, None]) * BG * 255).astype(np.uint8))
    d = ImageDraw.Draw(im)
    d.text((28, 22), 'Long-term map store  ·  Oxford Spires, Christ Church', font=font(15, 'Medium'), fill=(150, 165, 190))
    caps = ['The store: sessions 01 and 02 — a courtyard with an upper level',
            'Session 03 joins the store …',
            '… and is refused: 4 submaps look 2–4 m off. Slice through them:',
            'They sit on the upper level. The check compared them with the one below.']
    d.text((28, 44), caps[stage], font=font(24, 'SemiBold'), fill=(240, 244, 250))
    if stage >= 2:
        d.ellipse((30, H - 66, 42, H - 54), fill=(255, 64, 77)); d.text((50, H - 70), 'flagged by the median', font=font(15, 'Regular'), fill=(220, 225, 235))
        d.ellipse((230, H - 66, 242, H - 54), fill=(90, 255, 140)); d.text((250, H - 70), 'passes', font=font(15, 'Regular'), fill=(220, 225, 235))
        d.ellipse((330, H - 66, 342, H - 54), fill=(255, 217, 77)); d.text((350, H - 70), 'the median height it was compared with', font=font(15, 'Regular'), fill=(220, 225, 235))
    if stage == 3:
        d.text((28, H - 42), 'vs median: p95 3.48 m → refused      vs nearest stored height: p95 0.40 m → would pass',
               font=font(17, 'SemiBold'), fill=(255, 214, 102))
    out.append(im)
    if k % 20 == 0: print('frame', k, flush=True)
for i, im in enumerate(out): im.save(f'{out_dir}/f{i:04d}.png')
print('done', len(out))
