"""What the mesh and BIM checks share: reading point clouds and meshes, the distance from points to
triangles, points spread over a surface, and the gate a report is held to.

numpy and scipy only. BSD-2-Clause.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any, Iterable

import numpy as np

# ------------------------------------------------------------------------------ inputs ---
POINT_SUFFIXES = ('.pcd', '.ply', '.xyz', '.txt', '.csv', '.npy')


def read_points(path: str | Path) -> np.ndarray:
    """A point cloud's x, y, z as float64 (N, 3).

    A PCD (ascii, binary or binary_compressed; a directory of them, as Autoware's tiled
    pointcloud_map, is read whole), the vertices of a PLY, whitespace or comma separated text (the
    first three columns) or a .npy array.
    """
    path = Path(path)
    if path.is_dir():
        tiles = sorted(path.glob('*.pcd'))
        if not tiles:
            raise ValueError(f'{path}: a directory without .pcd files')
        return np.concatenate([read_points(t) for t in tiles])
    suffix = path.suffix.lower()
    if suffix == '.pcd':
        from lidarslam.gsplat_export import read_pcd_xyz
        return read_pcd_xyz(path)
    if suffix == '.ply':
        return read_ply(path)[0]
    if suffix == '.npy':
        points = np.load(path)
        return np.asarray(points, float).reshape(len(points), -1)[:, :3]
    if suffix in ('.xyz', '.txt', '.csv'):
        rows = np.loadtxt(path, delimiter=',' if suffix == '.csv' else None, ndmin=2,
                          comments='#', usecols=(0, 1, 2))
        return rows.astype(float)
    raise ValueError(f'{path}: not a point cloud this reads ({", ".join(POINT_SUFFIXES)})')


_PLY_TYPES = {
    'char': 'i1', 'int8': 'i1', 'uchar': 'u1', 'uint8': 'u1', 'short': 'i2', 'int16': 'i2',
    'ushort': 'u2', 'uint16': 'u2', 'int': 'i4', 'int32': 'i4', 'uint': 'u4', 'uint32': 'u4',
    'float': 'f4', 'float32': 'f4', 'double': 'f8', 'float64': 'f8'}


def read_ply(path: str | Path) -> tuple[np.ndarray, np.ndarray]:
    """A PLY's vertices (N, 3) and faces (F, 3), polygons split into fans (ascii or binary)."""
    raw = Path(path).read_bytes()
    end = raw.find(b'end_header')
    if not raw.startswith(b'ply') or end < 0:
        raise ValueError(f'{path}: not a PLY file')
    body_start = raw.index(b'\n', end) + 1
    header = raw[:end].decode('ascii', errors='replace').splitlines()
    fmt = 'ascii'
    elements: list[dict[str, Any]] = []
    for line in header:
        words = line.split()
        if not words:
            continue
        if words[0] == 'format':
            fmt = words[1]
        elif words[0] == 'element':
            elements.append({'name': words[1], 'count': int(words[2]), 'props': []})
        elif words[0] == 'property' and elements:
            if words[1] == 'list':
                elements[-1]['props'].append((words[4], 'list', _PLY_TYPES[words[2]],
                                              _PLY_TYPES[words[3]]))
            else:
                elements[-1]['props'].append((words[2], _PLY_TYPES[words[1]]))
    vertices = np.zeros((0, 3))
    faces = np.zeros((0, 3), np.int64)
    if fmt == 'ascii':
        tokens = raw[body_start:].split()
        at = 0
        for element in elements:
            rows, at = _ply_ascii_element(element, tokens, at)
            if element['name'] == 'vertex':
                vertices = rows
            elif element['name'] == 'face':
                faces = rows
        return vertices, faces
    order = '<' if fmt == 'binary_little_endian' else '>'
    at = body_start
    for element in elements:
        rows, at = _ply_binary_element(element, raw, at, order)
        if element['name'] == 'vertex':
            vertices = rows
        elif element['name'] == 'face':
            faces = rows
    return vertices, faces


def _fan(polygons: Iterable[list[int]]) -> np.ndarray:
    out = [(p[0], p[k], p[k + 1]) for p in polygons for k in range(1, len(p) - 1)]
    return np.asarray(out, np.int64).reshape(-1, 3)


def _ply_ascii_element(element: dict, tokens: list[bytes], at: int) -> tuple[np.ndarray, int]:
    props = element['props']
    if element['name'] == 'vertex':
        width = len(props)
        if any(p[1] == 'list' for p in props):
            raise ValueError('PLY vertices with list properties')
        n = element['count']
        values = np.asarray(tokens[at:at + n * width], float).reshape(n, width)
        names = [p[0] for p in props]
        return values[:, [names.index(a) for a in 'xyz']], at + n * width
    polygons = []
    for _ in range(element['count']):
        for prop in props:
            if prop[1] == 'list':
                count = int(tokens[at])
                values = [int(t) for t in tokens[at + 1:at + 1 + count]]
                at += 1 + count
                if prop[0] in ('vertex_indices', 'vertex_index'):
                    polygons.append(values)
            else:
                at += 1
    return (_fan(polygons) if element['name'] == 'face' else np.zeros((0, 3), np.int64)), at


def _ply_binary_element(element: dict, raw: bytes, at: int, order: str) -> tuple[np.ndarray, int]:
    props = element['props']
    n = element['count']
    if not any(p[1] == 'list' for p in props):
        dtype = np.dtype([(p[0], order + p[1]) for p in props])
        rows = np.frombuffer(raw, dtype=dtype, count=n, offset=at)
        at += n * dtype.itemsize
        if element['name'] == 'vertex':
            return np.column_stack([rows[a].astype(float) for a in 'xyz']), at
        return np.zeros((0, 3), np.int64), at
    # A face element: try the usual layout (only the index list, every face a triangle) at once.
    if len(props) == 1 and props[0][1] == 'list':
        count_t, index_t = np.dtype(order + props[0][2]), np.dtype(order + props[0][3])
        first = int(np.frombuffer(raw, dtype=count_t, count=1, offset=at)[0]) if n else 3
        dtype = np.dtype([('n', count_t), ('v', index_t, (first,))])
        if first >= 3 and at + n * dtype.itemsize <= len(raw):
            rows = np.frombuffer(raw, dtype=dtype, count=n, offset=at)
            if np.all(rows['n'] == first):
                v = rows['v'].astype(np.int64)
                tris = np.concatenate([v[:, [0, k, k + 1]] for k in range(1, first - 1)])
                return tris, at + n * dtype.itemsize
    polygons = []
    for _ in range(n):
        for prop in props:
            if prop[1] == 'list':
                count_t, index_t = np.dtype(order + prop[2]), np.dtype(order + prop[3])
                count = int(np.frombuffer(raw, dtype=count_t, count=1, offset=at)[0])
                at += count_t.itemsize
                values = np.frombuffer(raw, dtype=index_t, count=count, offset=at)
                at += count * index_t.itemsize
                if prop[0] in ('vertex_indices', 'vertex_index'):
                    polygons.append(values.astype(np.int64).tolist())
            else:
                at += np.dtype(prop[1]).itemsize
    return _fan(polygons), at


def read_obj(path: str | Path) -> tuple[np.ndarray, np.ndarray]:
    """A Wavefront OBJ's vertices (N, 3) and faces (F, 3), polygons split into fans."""
    vertices: list[list[float]] = []
    polygons: list[list[int]] = []
    for line in Path(path).read_text(errors='replace').splitlines():
        words = line.split()
        if not words:
            continue
        if words[0] == 'v':
            vertices.append([float(w) for w in words[1:4]])
        elif words[0] == 'f':
            face = []
            for w in words[1:]:
                k = int(w.split('/')[0])
                face.append(k - 1 if k > 0 else len(vertices) + k)
            polygons.append(face)
    return np.asarray(vertices, float).reshape(-1, 3), _fan(polygons)


def read_mesh(path: str | Path) -> tuple[np.ndarray, np.ndarray]:
    """A mesh's vertices (N, 3) and triangles (F, 3): PLY or OBJ."""
    suffix = Path(path).suffix.lower()
    if suffix == '.ply':
        return read_ply(path)
    if suffix == '.obj':
        return read_obj(path)
    raise ValueError(f'{path}: not a mesh this reads (.ply, .obj)')


def read_transform(path: str | Path | None) -> np.ndarray | None:
    """A 4 x 4 transform from a text file (16 numbers, row by row) or JSON ({"T": [[...], ...]})."""
    if path is None:
        return None
    text = Path(path).read_text()
    try:
        data = json.loads(text)
        values = data.get('T', data.get('transform')) if isinstance(data, dict) else data
    except json.JSONDecodeError:
        values = [float(w) for w in text.replace(',', ' ').split()]
    m = np.asarray(values, float).reshape(4, 4)
    return m


def transform_points(m: np.ndarray | None, points: np.ndarray) -> np.ndarray:
    return points if m is None else points @ m[:3, :3].T + m[:3, 3]


# --------------------------------------------------------------------------- triangles ---
def triangle_areas(tris: np.ndarray) -> np.ndarray:
    """Each triangle's area, (T, 3, 3) -> (T,)."""
    return 0.5 * np.linalg.norm(np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]), axis=1)


def sample_surface(tris: np.ndarray, spacing: float, max_points: int = 2_000_000
                   ) -> tuple[np.ndarray, np.ndarray, float]:
    """Points spread over triangles about every ``spacing`` m (fewer when there would be more than
    ``max_points``), at fixed spots so a run is repeatable.

    (points (S, 3), owner triangle (S,), the area each point stands for in m²). As many points as
    each triangle's area holds, the fraction carried over to the next (as design_diff.js does).
    """
    areas = triangle_areas(tris)
    total = float(areas.sum())
    if not len(tris) or total <= 0:
        return np.zeros((0, 3)), np.zeros(0, np.int64), 0.0
    step = max(spacing, math.sqrt(total / max_points))
    cumulative = np.floor(np.cumsum(areas / (step * step)) + 1e-9).astype(np.int64)
    counts = np.diff(np.concatenate([[0], cumulative]))
    owner = np.repeat(np.arange(len(tris)), counts)
    if not len(owner):
        return np.zeros((0, 3)), owner, 0.0
    first = np.repeat(np.cumsum(counts) - counts, counts)
    s = np.arange(len(owner)) - first
    u = ((s + 0.5) * 0.7548776662) % 1.0
    v = ((s + 0.5) * 0.5698402910) % 1.0
    flip = u + v > 1
    u[flip], v[flip] = 1 - u[flip], 1 - v[flip]
    t = tris[owner]
    points = t[:, 0] + u[:, None] * (t[:, 1] - t[:, 0]) + v[:, None] * (t[:, 2] - t[:, 0])
    return points, owner, total / len(owner)


def point_triangle_distance(p: np.ndarray, a: np.ndarray, b: np.ndarray, c: np.ndarray
                            ) -> np.ndarray:
    """The distance from each point to its triangle, all (..., 3) broadcast together."""
    ab, ac = b - a, c - a
    n = np.cross(ab, ac)
    nn = np.einsum('...i,...i->...', n, n)
    ok = nn > 1e-24
    n_hat = n / np.sqrt(np.where(ok, nn, 1.0))[..., None]
    h = np.einsum('...i,...i->...', p - a, n_hat)
    q = p - h[..., None] * n_hat
    # Inside when q is on the inner side of each edge.
    s0 = np.einsum('...i,...i->...', np.cross(b - a, q - a), n)
    s1 = np.einsum('...i,...i->...', np.cross(c - b, q - b), n)
    s2 = np.einsum('...i,...i->...', np.cross(a - c, q - c), n)
    inside = ok & (s0 >= 0) & (s1 >= 0) & (s2 >= 0)

    def segment(p0, p1):
        d = p1 - p0
        dd = np.einsum('...i,...i->...', d, d)
        t = np.clip(np.einsum('...i,...i->...', p - p0, d) / np.where(dd > 0, dd, 1.0), 0, 1)
        return np.linalg.norm(p - (p0 + t[..., None] * d), axis=-1)

    edges = np.minimum(np.minimum(segment(a, b), segment(b, c)), segment(c, a))
    return np.where(inside, np.abs(h), edges)


class SurfaceIndex:
    """Triangles to measure distances to: each query point's distance to the nearest of the
    triangles whose points (spread every ``spacing``, and their corners and centres) are its
    ``candidates`` nearest. With the spread finer than the distances that matter this is the exact
    distance to the surface; ``owner`` says which triangle (and with ``groups``, which element)."""

    def __init__(self, tris: np.ndarray, *, spacing: float = 0.05, candidates: int = 8,
                 max_points: int = 3_000_000, groups: np.ndarray | None = None) -> None:
        from scipy.spatial import cKDTree

        self.tris = np.asarray(tris, float).reshape(-1, 3, 3)
        self.groups = groups
        spread, owner, _ = sample_surface(self.tris, spacing, max_points)
        # Each triangle's centre (and, unless there are very many, its corners): a triangle smaller
        # than the spread still has a point of its own.
        idx = np.arange(len(self.tris))
        extra = [self.tris.mean(axis=1)]
        owners = [owner, idx]
        if len(self.tris) <= 500_000:
            extra.append(self.tris.reshape(-1, 3))
            owners.append(np.repeat(idx, 3))
        self.points = np.concatenate([spread, *extra]) if len(self.tris) else np.zeros((0, 3))
        self.owner = np.concatenate(owners).astype(np.int64)
        self.tree = cKDTree(self.points) if len(self.points) else None
        self.candidates = max(1, min(candidates, len(self.points)))

    def query(self, points: np.ndarray, reach: float = math.inf, chunk: int = 100_000
              ) -> tuple[np.ndarray, np.ndarray]:
        """(distance (N,), nearest triangle (N,)); inf and -1 farther than ``reach``."""
        points = np.asarray(points, float).reshape(-1, 3)
        distance = np.full(len(points), np.inf)
        triangle = np.full(len(points), -1, np.int64)
        if self.tree is None or not len(points):
            return distance, triangle
        bound = reach * 2 + 1.0 if math.isfinite(reach) else np.inf
        for start in range(0, len(points), chunk):
            p = points[start:start + chunk]
            d, k = self.tree.query(p, k=self.candidates, distance_upper_bound=bound)
            d, k = np.asarray(d).reshape(len(p), -1), np.asarray(k).reshape(len(p), -1)
            found = np.isfinite(d)
            owners = np.where(found, self.owner[np.where(found, k, 0)], -1)
            t = self.tris[np.maximum(owners, 0)]
            exact = point_triangle_distance(p[:, None, :], t[..., 0, :], t[..., 1, :], t[..., 2, :])
            exact = np.where(owners >= 0, exact, np.inf)
            best = np.argmin(exact, axis=1)
            rows = np.arange(len(p))
            dist = exact[rows, best]
            hit = dist <= reach
            distance[start:start + chunk] = np.where(hit, dist, np.inf)
            triangle[start:start + chunk] = np.where(hit, owners[rows, best], -1)
        return distance, triangle


def nearest_point_distance(query: np.ndarray, points: np.ndarray, reach: float = math.inf
                           ) -> np.ndarray:
    """Each query point's distance to the nearest of ``points`` (inf farther than ``reach``)."""
    from scipy.spatial import cKDTree

    query = np.asarray(query, float).reshape(-1, 3)
    if not len(points) or not len(query):
        return np.full(len(query), np.inf)
    d, _ = cKDTree(np.asarray(points, float)).query(query, distance_upper_bound=reach)
    return np.asarray(d, float)


def voxel_downsample(points: np.ndarray, voxel: float) -> np.ndarray:
    """One point per ``voxel`` cube (the first in each), keeping the order; voxel <= 0 keeps all."""
    if voxel <= 0 or not len(points):
        return points
    keys = np.floor(points / voxel).astype(np.int64)
    _, first = np.unique(keys, axis=0, return_index=True)
    return points[np.sort(first)]


# ----------------------------------------------------------------------------- numbers ---
def stats(values: np.ndarray) -> dict[str, float | None]:
    """mean, median, p90, p95, rmse and max of finite values (None when there are none)."""
    v = np.asarray(values, float)
    v = v[np.isfinite(v)]
    if not len(v):
        return {'count': 0, 'mean': None, 'median': None, 'p90': None, 'p95': None, 'rmse': None,
                'max': None}
    return {'count': int(len(v)), 'mean': float(v.mean()), 'median': float(np.median(v)),
            'p90': float(np.percentile(v, 90)), 'p95': float(np.percentile(v, 95)),
            'rmse': float(np.sqrt(np.mean(v * v))), 'max': float(v.max())}


def ratio(part: float, whole: float) -> float | None:
    return float(part) / float(whole) if whole else None


def fscore(precision: float | None, recall: float | None) -> float | None:
    if precision is None or recall is None:
        return None
    return 0.0 if precision + recall == 0 else 2 * precision * recall / (precision + recall)


def tau_key(tau: float) -> str:
    """A threshold as a report key: 0.05 -> '5cm'."""
    cm = tau * 100
    return f'{cm:g}cm'


def parse_taus(text: str | Iterable[float]) -> list[float]:
    if isinstance(text, str):
        values = [float(v) for v in text.split(',') if v.strip()]
    else:
        values = [float(v) for v in text]
    if not values or any(v <= 0 for v in values):
        raise ValueError('thresholds must be positive metres, e.g. 0.02,0.05,0.10')
    return sorted(values)


# -------------------------------------------------------------------------------- gate ---
def lookup(data: dict, dotted_key: str) -> Any:
    value: Any = data
    for key in dotted_key.split('.'):
        if not isinstance(value, dict) or key not in value:
            raise KeyError(dotted_key)
        value = value[key]
    return value


def evaluate_rules(metrics: dict, rules: dict[str, dict]) -> list[str]:
    """Human-readable rule violations, as scripts/evaluate_bim_regression_gate.py words them: each
    rule is a dotted key into the report and its ``exact``, ``min`` and ``max``."""
    violations = []
    for key, limits in rules.items():
        try:
            value = lookup(metrics, key)
        except KeyError:
            violations.append(f'{key}: metric is missing')
            continue
        if value is None:
            violations.append(f'{key}: metric is null')
            continue
        if 'exact' in limits and value != limits['exact']:
            violations.append(f'{key}: {value} != {limits["exact"]}')
        if 'min' in limits and value < limits['min']:
            violations.append(f'{key}: {value} < {limits["min"]}')
        if 'max' in limits and value > limits['max']:
            violations.append(f'{key}: {value} > {limits["max"]}')
    return violations


def gate(report: dict, profile_path: str | Path, case: str | None = None) -> dict:
    """The report held to a profile: its top-level ``rules``, or a case's (``cases.NAME.rules``;
    the only case when none is named). {profile, case, passed, violations}."""
    profile = json.loads(Path(profile_path).read_text(encoding='utf-8'))
    rules = profile.get('rules')
    chosen = None
    if rules is None:
        cases = profile.get('cases', {})
        if case is None and len(cases) == 1:
            case = next(iter(cases))
        if case not in cases:
            raise ValueError(f'{profile_path}: name a case with --case ({", ".join(cases)})')
        chosen = case
        rules = cases[case].get('rules', {})
    violations = evaluate_rules(report, rules)
    return {'profile': profile.get('name', str(profile_path)), 'case': chosen,
            'passed': not violations, 'rules': len(rules), 'violations': violations}


def write_json(report: dict, path: str | Path) -> None:
    Path(path).write_text(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False,
                                     default=_jsonable) + '\n', encoding='utf-8')


def _jsonable(value: Any) -> Any:
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, np.ndarray):
        return value.tolist()
    raise TypeError(f'not JSON: {type(value)}')


def finite(value: Any) -> Any:
    """inf and NaN as None, all the way down (JSON has neither)."""
    if isinstance(value, dict):
        return {k: finite(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [finite(v) for v in value]
    if isinstance(value, (float, np.floating)):
        return float(value) if math.isfinite(value) else None
    if isinstance(value, np.integer):
        return int(value)
    if isinstance(value, np.bool_):
        return bool(value)
    return value


def fmt(value: Any, unit: str = '', scale: float = 1.0, digits: int = 1) -> str:
    """A number for the Markdown report ('—' when missing)."""
    if value is None:
        return '—'
    if isinstance(value, bool):
        return 'yes' if value else 'no'
    if isinstance(value, int):
        return f'{value}{unit}'
    return f'{value * scale:.{digits}f}{unit}'


def pct(value: float | None) -> str:
    return fmt(value, ' %', 100.0, 1)


def cm(value: float | None) -> str:
    return fmt(value, ' cm', 100.0, 1)
