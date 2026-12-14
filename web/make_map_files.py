#!/usr/bin/env python3
"""Write map files in the formats the page opens (docs/demo/map_import.js), for web/map_import_check.mjs.

From one random cloud (points.f32, the reference: float32 x y z) it writes PCD ascii, binary and
binary_compressed (LZF, compressed here by a small liblzf-format compressor), with extra fields;
PLY ascii, binary little- and big-endian (double x y z among other properties); LAS 1.2 point
format 1 and LAS 1.4 point format 6 (laspy, 1 mm scale); a TUM trajectory; and an Autoware map
zip (deflated) with two pointcloud_map tiles, a LocalCartesian map_projector_info.yaml and a
lanelet2 map.

  python3 web/make_map_files.py OUT_DIR
"""

import struct
import sys
import zipfile
from pathlib import Path

import laspy
import numpy as np


def lzf_compress(data: bytes) -> bytes:
    """Compress in liblzf's format: literal runs (ctrl < 32) and back references (offset < 8192)."""
    out = bytearray()
    lit = bytearray()
    table = {}
    i = 0

    def flush():
        for k in range(0, len(lit), 32):
            chunk = lit[k:k + 32]
            out.append(len(chunk) - 1)
            out.extend(chunk)
        lit.clear()

    n = len(data)
    while i < n:
        key = data[i:i + 3]
        ref = table.get(key) if len(key) == 3 else None
        table[key] = i
        if ref is not None and 0 < i - ref <= 8192:
            length = 0
            while i + length < n and length < 264 and data[ref + length] == data[i + length]:
                length += 1
            if length >= 3:
                flush()
                off = i - ref - 1
                l2 = length - 2
                if l2 < 7:
                    out.append((l2 << 5) | (off >> 8))
                else:
                    out.append((7 << 5) | (off >> 8))
                    out.append(l2 - 7)
                out.append(off & 0xFF)
                i += length
                continue
        lit.append(data[i])
        i += 1
    flush()
    return bytes(out)


def main() -> int:
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(5)
    n = 5000
    # A structured cloud (repeating rows compress well) with float32 coordinates.
    xyz = np.stack([np.repeat(np.arange(50), 100) * 0.5, np.tile(np.arange(100), 50) * 0.25,
                    rng.normal(0, 0.05, n)], 1).astype(np.float32)
    xyz[:, :2] += 1000.0
    xyz.tofile(out / 'points.f32')
    intensity = rng.uniform(0, 255, n).astype(np.float32)

    # PCD: x y z intensity, plus a 2-count field.
    head = ('# .PCD v0.7\nVERSION 0.7\nFIELDS intensity x y z rgb\nSIZE 4 4 4 4 4\nTYPE F F F F U\nCOUNT 1 1 1 1 2\n'
            f'WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\n')
    rgb = np.zeros((n, 2), np.uint32)
    rec = np.zeros(n, [('i', '<f4'), ('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgb', '<u4', 2)])
    rec['i'], rec['x'], rec['y'], rec['z'], rec['rgb'] = intensity, xyz[:, 0], xyz[:, 1], xyz[:, 2], rgb
    (out / 'map_binary.pcd').write_bytes((head + 'DATA binary\n').encode() + rec.tobytes())
    soa = b''.join(np.ascontiguousarray(rec[f]).tobytes() for f in ('i', 'x', 'y', 'z', 'rgb'))
    comp = lzf_compress(soa)
    (out / 'map_compressed.pcd').write_bytes((head + 'DATA binary_compressed\n').encode()
                                             + struct.pack('<II', len(comp), len(soa)) + comp)
    lines = [f'{a!r} {float(x)!r} {float(y)!r} {float(z)!r} 0 0' for a, (x, y, z) in zip(intensity.tolist(), xyz)]
    (out / 'map_ascii.pcd').write_text(head + 'DATA ascii\n' + '\n'.join(lines) + '\n')

    # PLY: double x y z after another property.
    ply_head = ('ply\nformat {fmt} 1.0\ncomment test\nelement vertex %d\nproperty float intensity\n'
                'property double x\nproperty double y\nproperty double z\nproperty uchar label\nend_header\n') % n
    for fmt, order in (('binary_little_endian', '<'), ('binary_big_endian', '>')):
        dtype = [('i', order + 'f4'), ('x', order + 'f8'), ('y', order + 'f8'), ('z', order + 'f8'), ('l', 'u1')]
        r = np.zeros(n, dtype)
        r['i'], r['x'], r['y'], r['z'] = intensity, xyz[:, 0], xyz[:, 1], xyz[:, 2]
        (out / f'map_{fmt}.ply').write_bytes(ply_head.format(fmt=fmt).encode() + r.tobytes())
    (out / 'map_ascii.ply').write_text(ply_head.format(fmt='ascii') + '\n'.join(
        f'{a!r} {float(x)!r} {float(y)!r} {float(z)!r} 3' for a, (x, y, z) in zip(intensity.tolist(), xyz)) + '\n')

    # LAS 1.2 format 1 and 1.4 format 6, 1 mm.
    for version, fmt in (('1.2', 1), ('1.4', 6)):
        header = laspy.LasHeader(point_format=fmt, version=version)
        header.scales = np.array([0.001, 0.001, 0.001])
        header.offsets = np.array([1000.0, 1000.0, 0.0])
        las = laspy.LasData(header)
        las.x, las.y, las.z = xyz[:, 0].astype(np.float64), xyz[:, 1].astype(np.float64), xyz[:, 2].astype(np.float64)
        las.write(out / f'map_{version.replace(".", "")}.las')

    (out / 'trajectory.tum').write_text(''.join(f'{t:.3f} {t} {2 * t} 0 0 0 0 1\n' for t in np.arange(0, 10, 0.5)))

    # An Autoware map zip: two tiles, map.pcd (the whole map, which the page must not add again).
    plain = ('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {n}\nHEIGHT 1\n'
             'VIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n')
    half = n // 2
    with zipfile.ZipFile(out / 'autoware_map.zip', 'w', zipfile.ZIP_DEFLATED) as z:
        for name, part in (('pointcloud_map/1000_1000.pcd', xyz[:half]), ('pointcloud_map/1020_1000.pcd', xyz[half:])):
            z.writestr(f'my_map/{name}', plain.format(n=len(part)).encode() + part.tobytes())
        z.writestr('my_map/map.pcd', plain.format(n=n).encode() + xyz.tobytes())
        z.writestr('my_map/pointcloud_map/pointcloud_map_metadata.yaml', 'x_resolution: 20.0\ny_resolution: 20.0\n')
        z.writestr('my_map/map_projector_info.yaml',
                   'projector_type: LocalCartesian\nvertical_datum: WGS84\nmap_origin:\n  latitude: 35.6812360000\n'
                   '  longitude: 139.7671250000\n')
        z.writestr('my_map/lanelet2_map.osm', '<?xml version="1.0"?>\n<osm version="0.6"></osm>\n')
    print(f'wrote {out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
