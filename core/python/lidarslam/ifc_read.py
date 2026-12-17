"""An IFC file (STEP, IFC2X3 or IFC4) read for its geometry, without IfcOpenShell.

The Python twin of the browser app's ``docs/demo/ifc_read.js``: each building element's body as
triangles in metres, in the file's world frame (its placements followed down from the site), and
the same rules for what is read. Extruded profiles (rectangles, circles, polylines and composite
curves of line segments, with voids), faceted breps (faces with holes), triangulated and polygonal
face sets, face-based surface models, mapped items, and booleans: a difference with a half space
cuts the first operand by its plane (a bounded one only within its bound); any other boolean is
read as its first operand. Openings, spaces, the site, the building and its storeys are not
elements; anything else with a body is. Geometry this does not read is counted in ``skipped`` by
type.

Beyond the browser reader, :func:`read_ifc` also gives what a model check needs: the storeys with
their elevations, the spaces and openings with their bodies, and which opening voids which element
and which element fills which opening.

numpy only. BSD-2-Clause.
"""

from __future__ import annotations

import math
import re
from pathlib import Path
from typing import Any, Callable

import numpy as np

NOT_ELEMENTS = frozenset({
    'IFCOPENINGELEMENT', 'IFCSPACE', 'IFCSITE', 'IFCBUILDING', 'IFCBUILDINGSTOREY', 'IFCPROJECT',
    'IFCANNOTATION', 'IFCGRID', 'IFCVIRTUALELEMENT', 'IFCOPENINGSTANDARDCASE', 'IFCSPATIALZONE',
    'IFCEXTERNALSPATIALELEMENT'})
CIRCLE_SIDES = 24
_PREFIX = {'MILLI': 1e-3, 'CENTI': 1e-2, 'DECI': 1e-1, 'KILO': 1e3}


# ----------------------------------------------------------------------------------- STEP ---
class Ref:
    """A reference to another entity (#id)."""

    __slots__ = ('ref',)

    def __init__(self, ref: int) -> None:
        self.ref = ref

    def __repr__(self) -> str:
        return f'#{self.ref}'


class Enum:
    """An enumeration value (.X.), or a bare word."""

    __slots__ = ('enum',)

    def __init__(self, enum: str) -> None:
        self.enum = enum

    def __repr__(self) -> str:
        return f'.{self.enum}.'


class Typed:
    """A typed value: TYPE(args)."""

    __slots__ = ('type', 'args')

    def __init__(self, type_: str, args: list) -> None:
        self.type = type_
        self.args = args


class Entity:
    """A DATA section record: its type and arguments."""

    __slots__ = ('type', 'args')

    def __init__(self, type_: str, args: list) -> None:
        self.type = type_
        self.args = args


_RECORD = re.compile(r'#(\d+)\s*=\s*([A-Za-z0-9_]+)\s*\(')
_NUMBER = re.compile(r'[-+]?(\d+\.?\d*|\.\d+)([eE][-+]?\d+)?')
_WORD = re.compile(r'[A-Za-z_][A-Za-z0-9_]*')
_REF = re.compile(r'#(\d+)')
_SPACE = re.compile(r'\s*')


class _Unterminated(ValueError):
    pass


def parse_step(text: str) -> dict[int, Entity]:
    """The DATA section's entities: id -> Entity. A record this cannot read is left out."""
    entities: dict[int, Entity] = {}
    start = text.find('DATA;')
    body = text[start + 5:] if start >= 0 else text
    pos = 0
    while True:
        m = _RECORD.search(body, pos)
        if not m:
            break
        at = [m.end()]
        try:
            args = _read_list(body, at)
            entities[int(m.group(1))] = Entity(m.group(2).upper(), args)
        except (ValueError, IndexError):
            pass
        pos = max(at[0], m.end())
    return entities


def _skip_space(s: str, at: list[int]) -> None:
    while True:
        at[0] = _SPACE.match(s, at[0]).end()
        if s.startswith('/*', at[0]):
            end = s.find('*/', at[0] + 2)
            at[0] = len(s) if end < 0 else end + 2
        else:
            return


def _read_list(s: str, at: list[int]) -> list:
    out: list = []
    while True:
        _skip_space(s, at)
        if at[0] >= len(s):
            raise _Unterminated('unterminated')
        c = s[at[0]]
        if c == ')':
            at[0] += 1
            return out
        if c == ',':
            at[0] += 1
            continue
        out.append(_read_value(s, at))


def _read_value(s: str, at: list[int]) -> Any:
    i = at[0]
    c = s[i]
    if c == '(':
        at[0] = i + 1
        return _read_list(s, at)
    if c == '#':
        m = _REF.match(s, i)
        at[0] = m.end()
        return Ref(int(m.group(1)))
    if c == "'":
        j, raw = i + 1, []
        while True:
            q = s.find("'", j)
            if q < 0:
                raise _Unterminated('unterminated string')
            raw.append(s[j:q])
            if q + 1 < len(s) and s[q + 1] == "'":
                raw.append("'")
                j = q + 2
            else:
                at[0] = q + 1
                break
        return decode_string(''.join(raw))
    if c == '.':
        end = s.find('.', i + 1)
        at[0] = end + 1
        return Enum(s[i + 1:end].upper())
    if c in '$*':
        at[0] = i + 1
        return None
    if c == '"':  # binary
        end = s.find('"', i + 1)
        at[0] = end + 1
        return None
    m = _WORD.match(s, i)
    if m:
        at[0] = m.end()
        _skip_space(s, at)
        if at[0] < len(s) and s[at[0]] == '(':
            at[0] += 1
            return Typed(m.group(0).upper(), _read_list(s, at))
        return Enum(m.group(0).upper())
    m = _NUMBER.match(s, i)
    if not m:
        raise ValueError(f'unexpected {c!r}')
    at[0] = m.end()
    return float(m.group(0))


def decode_string(raw: str) -> str:
    r"""ISO 10303-21 escapes: \X2\hhhh..\X0\, \X4\hhhhhhhh..\X0\, \X\hh, \S\c, \\ ('' already)."""
    raw = re.sub(r'\\X2\\([0-9A-Fa-f]*)\\X0\\',
                 lambda m: ''.join(chr(int(m.group(1)[k:k + 4], 16))
                                   for k in range(0, len(m.group(1)) - 3, 4)), raw)
    raw = re.sub(r'\\X4\\([0-9A-Fa-f]*)\\X0\\',
                 lambda m: ''.join(chr(int(m.group(1)[k:k + 8], 16))
                                   for k in range(0, len(m.group(1)) - 7, 8)), raw)
    raw = re.sub(r'\\X\\([0-9A-Fa-f]{2})', lambda m: chr(int(m.group(1), 16)), raw)
    raw = re.sub(r'\\S\\(.)', lambda m: chr(ord(m.group(1)) + 128), raw)
    return raw.replace('\\\\', '\\')


# ------------------------------------------------------------------------------- matrices ---
# 4 x 4 as numpy arrays (row-major, acting on column vectors).
_IDENTITY = np.eye(4)


def _norm(v) -> np.ndarray:
    v = np.asarray(v, float)
    length = float(np.linalg.norm(v)) or 1.0
    return v / length


def _frame(origin, z, x) -> np.ndarray:
    z_axis = _norm(z)
    x = np.asarray(x, float)
    x_axis = x - float(np.dot(x, z_axis)) * z_axis
    if np.linalg.norm(x_axis) < 1e-9:
        x_axis = np.cross([0, 1, 0], z_axis) if abs(z_axis[0]) < 0.9 else np.cross(z_axis, [0, 0, 1])
    x_axis = _norm(x_axis)
    y_axis = np.cross(z_axis, x_axis)
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = x_axis, y_axis, z_axis, origin
    return m


def _apply(m: np.ndarray, p) -> list[float]:
    x, y, z = p[0], p[1], p[2]
    return [m[0, 0] * x + m[0, 1] * y + m[0, 2] * z + m[0, 3],
            m[1, 0] * x + m[1, 1] * y + m[1, 2] * z + m[1, 3],
            m[2, 0] * x + m[2, 1] * y + m[2, 2] * z + m[2, 3]]


# ------------------------------------------------------------------------------- polygons ---
def triangulate(outer: list, holes: list | None = None) -> list[tuple[int, int, int]]:
    """Ear clipping of a simple polygon ([[x, y], ...], either winding) with holes.

    Triangles as index triples into [*outer, *holes[0], ...] (as ``triangulate`` of ifc_read.js).
    """
    holes = holes or []
    if len(outer) < 3:
        return []
    P = [list(p) for p in outer] + [list(p) for h in holes for p in h]

    def signed(ring):
        a = 0.0
        j = len(ring) - 1
        for i in range(len(ring)):
            a += P[ring[j]][0] * P[ring[i]][1] - P[ring[i]][0] * P[ring[j]][1]
            j = i
        return a

    seq = list(range(len(outer)))
    if signed(seq) < 0:
        seq.reverse()
    start = len(outer)
    rings = []
    for h in holes:
        r = list(range(start, start + len(h)))
        start += len(h)
        if len(r) >= 3:
            rings.append(r)
    for r in rings:
        if signed(r) > 0:
            r.reverse()
    rings.sort(key=lambda r: -max(P[i][0] for i in r))

    def orient(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])

    def crosses(a, b, c, d):
        return orient(a, b, c) * orient(a, b, d) < 0 and orient(c, d, a) * orient(c, d, b) < 0

    for h, ring in enumerate(rings):
        mk = 0
        for k in range(1, len(ring)):
            if P[ring[k]][0] > P[ring[mk]][0]:
                mk = k
        m = P[ring[mk]]
        order = sorted(range(len(seq)),
                       key=lambda u: math.hypot(P[seq[u]][0] - m[0], P[seq[u]][1] - m[1]))
        edges = [seq] + rings[h:]
        at = order[0]
        for u in order:
            v = P[seq[u]]
            blocked = any(crosses(m, v, P[i], P[r[(k + 1) % len(r)]])
                          for r in edges for k, i in enumerate(r))
            if not blocked:
                at = u
                break
        loop = ring[mk:] + ring[:mk] + [ring[mk]]
        seq = seq[:at + 1] + loop + [seq[at]] + seq[at + 1:]

    out: list[tuple[int, int, int]] = []

    def cross_z(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    def same(p, q):
        return p[0] == q[0] and p[1] == q[1]

    def inside(p, a, b, c):
        return (not same(p, a) and not same(p, b) and not same(p, c) and cross_z(a, b, p) >= 0
                and cross_z(b, c, p) >= 0 and cross_z(c, a, p) >= 0)

    guard = 0
    n = len(seq)
    while len(seq) > 3 and guard < 10 * n:
        guard += 1
        clipped = False
        for k in range(len(seq)):
            i0, i1, i2 = seq[(k + len(seq) - 1) % len(seq)], seq[k], seq[(k + 1) % len(seq)]
            a, b, c = P[i0], P[i1], P[i2]
            if cross_z(a, b, c) <= 1e-12:
                continue
            if any(inside(P[j], a, b, c) for j in seq if j not in (i0, i1, i2)):
                continue
            out.append((i0, i1, i2))
            del seq[k]
            clipped = True
            break
        if not clipped:
            break  # not simple: what is left as a fan
    for k in range(1, len(seq) - 1):
        out.append((seq[0], seq[k], seq[k + 1]))
    return out


def _triangulate3(points: list, holes: list | None = None) -> list[tuple[int, int, int]]:
    """A 3-D polygon's triangles (in its own plane): index triples into [*points, *holes]."""
    holes = holes or []
    if len(points) < 3:
        return []
    nrm = [0.0, 0.0, 0.0]
    for i in range(len(points)):
        a, b = points[i], points[(i + 1) % len(points)]
        nrm[0] += (a[1] - b[1]) * (a[2] + b[2])
        nrm[1] += (a[2] - b[2]) * (a[0] + b[0])
        nrm[2] += (a[0] - b[0]) * (a[1] + b[1])
    ax, ay, az = abs(nrm[0]), abs(nrm[1]), abs(nrm[2])
    drop = 2 if az >= ax and az >= ay else 1 if ay >= ax else 0

    def flat(p):
        return [p[0], p[1]] if drop == 2 else [p[2], p[0]] if drop == 1 else [p[1], p[2]]

    return triangulate([flat(p) for p in points], [[flat(p) for p in h] for h in holes])


def _clip_triangles(tris: list[float], o, n, keep: int, out: list[float]) -> None:
    """Triangles (flat xyz) cut by a plane (through o, normal n): the side ``keep`` to ``out``."""
    def side(p):
        return keep * ((p[0] - o[0]) * n[0] + (p[1] - o[1]) * n[1] + (p[2] - o[2]) * n[2])

    for t in range(0, len(tris) - 8, 9):
        poly = []
        for v in range(3):
            a = tris[t + 3 * v:t + 3 * v + 3]
            bi = t + 3 * ((v + 1) % 3)
            b = tris[bi:bi + 3]
            da, db = side(a), side(b)
            if da >= 0:
                poly.append(a)
            if (da >= 0) != (db >= 0):
                u = da / (da - db)
                poly.append([a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1]),
                             a[2] + u * (b[2] - a[2])])
        for k in range(1, len(poly) - 1):
            out.extend([*poly[0], *poly[k], *poly[k + 1]])


# ----------------------------------------------------------------------------------- read ---
def _text(v: Any) -> str:
    return v if isinstance(v, str) else ''


def _is_enum(v: Any, name: str) -> bool:
    return isinstance(v, Enum) and v.enum == name


class _Reader:
    def __init__(self, entities: dict[int, Entity]) -> None:
        self.E = entities
        self.skipped: dict[str, int] = {}
        self.unit = self._length_unit()
        self.placements: dict[int, np.ndarray] = {}

    def get(self, v: Any) -> Entity | None:
        return self.E.get(v.ref) if isinstance(v, Ref) else None

    def skip(self, type_: str) -> None:
        self.skipped[type_] = self.skipped.get(type_, 0) + 1

    def _length_unit(self) -> float:
        unit = 1.0
        for e in self.E.values():
            if e.type == 'IFCSIUNIT' and len(e.args) > 2 and _is_enum(e.args[1], 'LENGTHUNIT'):
                prefix = e.args[2].enum if isinstance(e.args[2], Enum) else None
                unit = _PREFIX.get(prefix, 1.0)
            if (e.type == 'IFCCONVERSIONBASEDUNIT' and len(e.args) > 2
                    and _is_enum(e.args[1], 'LENGTHUNIT')):
                name = str(e.args[2] or '').upper()
                if 'FOOT' in name or name == 'FT':
                    unit = 0.3048
                elif 'INCH' in name:
                    unit = 0.0254
        # Which assignment wins when both appear: the project's (IfcUnitAssignment in IfcProject).
        for e in self.E.values():
            if e.type != 'IFCPROJECT' or len(e.args) < 9:
                continue
            ua = self.get(e.args[8])
            for u in (ua.args[0] if ua else None) or []:
                ue = self.get(u)
                if (ue and ue.type == 'IFCSIUNIT' and len(ue.args) > 2
                        and _is_enum(ue.args[1], 'LENGTHUNIT')):
                    prefix = ue.args[2].enum if isinstance(ue.args[2], Enum) else None
                    unit = _PREFIX.get(prefix, 1.0)
        return unit

    def pt(self, v: Any) -> list[float]:
        e = self.get(v)
        if not e:
            return [0.0, 0.0, 0.0]
        c = e.args[0]
        return [float(c[k]) if k < len(c) and c[k] is not None else 0.0 for k in range(3)]

    def dir(self, v: Any, fallback: list[float]) -> list[float]:
        e = self.get(v)
        if not e:
            return fallback
        c = e.args[0]
        return [float(c[k]) if k < len(c) and c[k] is not None else 0.0 for k in range(3)]

    def axis3(self, v: Any) -> np.ndarray:
        e = self.get(v)
        if not e:
            return _IDENTITY
        a = e.args + [None] * 3
        return _frame(self.pt(a[0]), self.dir(a[1], [0, 0, 1]), self.dir(a[2], [1, 0, 0]))

    def axis2(self, v: Any) -> np.ndarray:
        e = self.get(v)
        if not e:
            return _IDENTITY
        a = e.args + [None] * 2
        o, x = self.pt(a[0]), self.dir(a[1], [1, 0, 0])
        return _frame([o[0], o[1], 0], [0, 0, 1], [x[0], x[1], 0])

    def placement(self, v: Any, depth: int = 0) -> np.ndarray:
        e = self.get(v)
        if not e or depth > 64:
            return _IDENTITY
        if v.ref in self.placements:
            return self.placements[v.ref]
        m = _IDENTITY
        if e.type == 'IFCLOCALPLACEMENT':
            parent = self.placement(e.args[0], depth + 1) if e.args[0] else _IDENTITY
            m = parent @ self.axis3(e.args[1])
        self.placements[v.ref] = m
        return m

    def curve2(self, v: Any) -> list | None:
        e = self.get(v)
        if not e:
            return None
        if e.type == 'IFCPOLYLINE':
            return [self.pt(p)[:2] for p in e.args[0]]
        if e.type == 'IFCINDEXEDPOLYCURVE':
            lst = self.get(e.args[0])
            return [[float(p[0]), float(p[1])] for p in lst.args[0]] if lst else None
        if e.type == 'IFCCOMPOSITECURVE':
            out: list = []
            for seg in e.args[0]:
                s = self.get(seg)
                c = self.curve2(s.args[2]) if s else None
                if not c:
                    return None
                pts = list(reversed(c)) if _is_enum(s.args[1], 'F') else c
                for p in pts:
                    if not out or math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) > 1e-9:
                        out.append(p)
            return out
        self.skip(e.type)
        return None

    @staticmethod
    def closed(c: list | None) -> list | None:
        if c and len(c) > 1 and math.hypot(c[0][0] - c[-1][0], c[0][1] - c[-1][1]) < 1e-9:
            return c[:-1]
        return c

    def profile(self, v: Any) -> dict | None:
        e = self.get(v)
        if not e:
            return None

        def place(pts, pos):
            if not pos:
                return pts
            m = self.axis2(pos)
            return [_apply(m, [x, y, 0])[:2] for x, y in pts]

        a = e.args
        if e.type == 'IFCRECTANGLEPROFILEDEF':
            hx, hy = a[3] / 2, a[4] / 2
            return {'outer': place([[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]], a[2]), 'inner': []}
        if e.type in ('IFCCIRCLEPROFILEDEF', 'IFCCIRCLEHOLLOWPROFILEDEF'):
            def ring(rr):
                return [[rr * math.cos(2 * math.pi * k / CIRCLE_SIDES),
                         rr * math.sin(2 * math.pi * k / CIRCLE_SIDES)] for k in range(CIRCLE_SIDES)]
            inner = ([place(ring(a[3] - a[4]), a[2])] if e.type == 'IFCCIRCLEHOLLOWPROFILEDEF'
                     else [])
            return {'outer': place(ring(a[3]), a[2]), 'inner': inner}
        if e.type == 'IFCARBITRARYCLOSEDPROFILEDEF':
            c = self.closed(self.curve2(a[2]))
            return {'outer': c, 'inner': []} if c and len(c) >= 3 else None
        if e.type == 'IFCARBITRARYPROFILEDEFWITHVOIDS':
            c = self.closed(self.curve2(a[2]))
            if not c or len(c) < 3:
                return None
            inner = [self.closed(self.curve2(iv)) for iv in (a[3] or [])]
            return {'outer': c, 'inner': [x for x in inner if x and len(x) >= 3]}
        self.skip(e.type)
        return None

    def item(self, v: Any, m: np.ndarray, out: list[float], depth: int = 0) -> None:
        e = self.get(v)
        if not e or depth > 16:
            return
        a = e.args

        def push(p, q, r, mm=m):
            out.extend(_apply(mm, p) + _apply(mm, q) + _apply(mm, r))

        def polygon(pts, holes=()):
            holes = list(holes)
            every = list(pts) + [p for h in holes for p in h]
            for i, j, k in _triangulate3(list(pts), holes):
                push(every[i], every[j], every[k])

        if e.type == 'IFCEXTRUDEDAREASOLID':
            p = self.profile(a[0])
            if not p:
                return
            mm = m @ self.axis3(a[1])
            d = self.dir(a[2], [0, 0, 1])
            length = math.hypot(*d) or 1.0
            off = [c / length * a[3] for c in d]

            def top(q):
                return [q[0] + off[0], q[1] + off[1], off[2]]

            every = p['outer'] + [q for h in p['inner'] for q in h]
            for i, j, k in triangulate(p['outer'], p['inner']):
                push([*every[i], 0], [*every[k], 0], [*every[j], 0], mm)
                push(top(every[i]), top(every[j]), top(every[k]), mm)
            for ring in [p['outer'], *p['inner']]:
                for i in range(len(ring)):
                    q0, q1 = ring[i], ring[(i + 1) % len(ring)]
                    push([*q0, 0], [*q1, 0], top(q1), mm)
                    push([*q0, 0], top(q1), top(q0), mm)
            return
        if e.type in ('IFCFACETEDBREP', 'IFCFACETEDBREPWITHVOIDS'):
            shell = self.get(a[0])
            for f in (shell.args[0] if shell else None) or []:
                self.face(f, polygon)
            return
        if e.type in ('IFCFACEBASEDSURFACEMODEL', 'IFCSHELLBASEDSURFACEMODEL'):
            for s in a[0] or []:
                shell = self.get(s)
                for f in (shell.args[0] if shell else None) or []:
                    self.face(f, polygon)
            return
        if e.type == 'IFCTRIANGULATEDFACESET':
            lst = self.get(a[0])
            if not lst:
                return
            xyz = lst.args[0]
            n = len(xyz)
            for t in a[3] or []:
                i, j, k = int(t[0]) - 1, int(t[1]) - 1, int(t[2]) - 1
                if 0 <= i < n and 0 <= j < n and 0 <= k < n:
                    push(xyz[i], xyz[j], xyz[k])
            return
        if e.type == 'IFCPOLYGONALFACESET':
            lst = self.get(a[0])
            if not lst:
                return
            xyz = lst.args[0]
            for fv in a[2] or []:
                f = self.get(fv)
                if not f:
                    continue
                pts = [xyz[int(k) - 1] for k in (f.args[0] or []) if 0 < int(k) <= len(xyz)]
                polygon(pts)
            return
        if e.type == 'IFCMAPPEDITEM':
            mapping, target = self.get(a[0]), self.get(a[1])
            if not mapping:
                return
            t = _IDENTITY
            if target:
                # IfcCartesianTransformationOperator3D(Axis1, Axis2, LocalOrigin, Scale, Axis3)
                ta = target.args + [None] * 5
                x, z = self.dir(ta[0], [1, 0, 0]), self.dir(ta[4], [0, 0, 1])
                t = _frame(self.pt(ta[2]), z, x)
                s = ta[3] if isinstance(ta[3], float) and math.isfinite(ta[3]) else 1.0
                if s != 1:
                    t = t.copy()
                    t[:3, :3] *= s
            rep = self.get(mapping.args[1])
            mm = m @ (t @ self.axis3(mapping.args[0]))
            for it in (rep.args[3] if rep else None) or []:
                self.item(it, mm, out, depth + 1)
            return
        if e.type in ('IFCBOOLEANCLIPPINGRESULT', 'IFCBOOLEANRESULT'):
            self.boolean(e, m, out, depth)
            return
        self.skip(e.type)

    def boolean(self, e: Entity, m: np.ndarray, out: list[float], depth: int) -> None:
        # A difference with a half space (a wall cut under a roof): the first operand cut by its
        # plane (of a bounded one, only within its bound); any other boolean: the first operand.
        a = e.args
        cut = self.get(a[2])
        plane = (self.get(cut.args[0]) if cut and cut.type in (
            'IFCHALFSPACESOLID', 'IFCPOLYGONALBOUNDEDHALFSPACE') else None)
        if not (_is_enum(a[0], 'DIFFERENCE') and plane and plane.type == 'IFCPLANE'):
            self.item(a[1], m, out, depth + 1)
            return
        first: list[float] = []
        self.item(a[1], m, first, depth + 1)
        pm = m @ self.axis3(plane.args[0])
        o, n = pm[:3, 3].tolist(), pm[:3, 2].tolist()
        # The agreement flag true: the normal points away from the half space, which is taken away.
        keep = -1 if _is_enum(cut.args[1], 'F') else 1
        if cut.type != 'IFCPOLYGONALBOUNDEDHALFSPACE':
            _clip_triangles(first, o, n, keep, out)
            return
        bound = self.closed(self.curve2(cut.args[3]))
        _clip_triangles(first, o, n, keep, out)
        if not bound or len(bound) < 3:
            return
        away: list[float] = []
        _clip_triangles(first, o, n, -keep, away)
        bm = m @ self.axis3(cut.args[2])
        rot, origin = bm[:3, :3], bm[:3, 3]

        def in_bound(p) -> bool:
            q = rot.T @ (np.asarray(p) - origin)
            inside = False
            j = len(bound) - 1
            for i in range(len(bound)):
                (xi, yi), (xj, yj) = bound[i], bound[j]
                if (yi > q[1]) != (yj > q[1]) and q[0] < xi + (q[1] - yi) * (xj - xi) / (yj - yi):
                    inside = not inside
                j = i
            return inside

        small = 0.1 / self.unit

        def split(p, q, r, level):
            ab, bc, ca = math.dist(p, q), math.dist(q, r), math.dist(r, p)
            if max(ab, bc, ca) > small and level < 12:
                def mid(u, w):
                    return [(u[0] + w[0]) / 2, (u[1] + w[1]) / 2, (u[2] + w[2]) / 2]
                if ab >= bc and ab >= ca:
                    d = mid(p, q)
                    split(p, d, r, level + 1)
                    split(d, q, r, level + 1)
                elif bc >= ca:
                    d = mid(q, r)
                    split(p, q, d, level + 1)
                    split(p, d, r, level + 1)
                else:
                    d = mid(r, p)
                    split(p, q, d, level + 1)
                    split(d, q, r, level + 1)
                return
            centre = [(p[k] + q[k] + r[k]) / 3 for k in range(3)]
            if not in_bound(centre):
                out.extend([*p, *q, *r])

        for t in range(0, len(away) - 8, 9):
            split(away[t:t + 3], away[t + 3:t + 6], away[t + 6:t + 9], 0)

    def face(self, fv: Any, polygon: Callable) -> None:
        f = self.get(fv)
        if not f:
            return
        bounds = [b for b in (self.get(x) for x in (f.args[0] or [])) if b]
        outer = next((b for b in bounds if b.type == 'IFCFACEOUTERBOUND'), bounds[0] if bounds else None)
        loop = self.get(outer.args[0]) if outer else None
        if not loop or loop.type != 'IFCPOLYLOOP':
            return
        holes = []
        for b in bounds:
            if b is outer:
                continue
            hl = self.get(b.args[0])
            if hl and hl.type == 'IFCPOLYLOOP':
                holes.append([self.pt(p) for p in hl.args[0]])
        polygon([self.pt(p) for p in loop.args[0]], holes)

    def body(self, e: Entity) -> np.ndarray | None:
        """A product's body as (T, 3, 3) triangles in metres, or None without one."""
        a = e.args + [None] * 7
        place, shape = self.get(a[5]), self.get(a[6])
        # No placement (it is optional) places the body in the world frame.
        if ((place and place.type != 'IFCLOCALPLACEMENT') or not shape
                or shape.type != 'IFCPRODUCTDEFINITIONSHAPE'):
            return None
        reps = [r for r in (self.get(x) for x in (shape.args[2] or [])) if r]
        body = next((r for r in reps if str(r.args[1] or '').upper() == 'BODY'), None) or next(
            (r for r in reps if str(r.args[1] or '').upper() not in (
                'AXIS', 'BOX', 'FOOTPRINT', 'ANNOTATION', 'PROFILE')), None)
        if not body:
            return None
        m = self.placement(a[5])
        out: list[float] = []
        for it in body.args[3] or []:
            self.item(it, m, out)
        if not out:
            return None
        return (np.asarray(out, float) * self.unit).reshape(-1, 3, 3)


def read_ifc(text: str, *, types: set[str] | None = None) -> dict[str, Any]:
    """The IFC file's text read for its geometry and what a model check needs.

    ``elements``: [{id, guid, type, name, storey, triangles: (T, 3, 3) in m}] as ifc_read.js gives;
    ``spaces`` and ``openings``: the same for IfcSpace and IfcOpeningElement; ``storeys``: [{id,
    guid, name, elevation (m)}]; ``voids``: {opening id: element id}; ``fills``: {element id:
    opening id}; ``guids``: every rooted entity's GlobalId as (id, type, guid); ``unit`` (m per file
    unit); ``skipped``: {type: count}; ``count``: entities; ``schema``: FILE_SCHEMA's first name.
    """
    entities = parse_step(text)
    reader = _Reader(entities)
    schema_match = re.search(r"FILE_SCHEMA\s*\(\s*\(\s*'([^']*)'", text)
    storey_of: dict[int, str] = {}
    voids: dict[int, int] = {}
    fills: dict[int, int] = {}
    for e in entities.values():
        if e.type == 'IFCRELCONTAINEDINSPATIALSTRUCTURE' and len(e.args) > 5:
            s = reader.get(e.args[5])
            if s:
                for r in e.args[4] or []:
                    if isinstance(r, Ref):
                        storey_of[r.ref] = _text(s.args[2])
        elif e.type == 'IFCRELVOIDSELEMENT' and len(e.args) > 5:
            if isinstance(e.args[4], Ref) and isinstance(e.args[5], Ref):
                voids[e.args[5].ref] = e.args[4].ref
        elif e.type == 'IFCRELFILLSELEMENT' and len(e.args) > 5:
            if isinstance(e.args[4], Ref) and isinstance(e.args[5], Ref):
                fills[e.args[5].ref] = e.args[4].ref
    # Spaces sit in their storey by aggregation, not containment.
    for e in entities.values():
        if e.type == 'IFCRELAGGREGATES' and len(e.args) > 5:
            parent = reader.get(e.args[4])
            if parent and parent.type == 'IFCBUILDINGSTOREY':
                for r in e.args[5] or []:
                    if isinstance(r, Ref):
                        storey_of.setdefault(r.ref, _text(parent.args[2]))

    elements, spaces, openings, storeys, guids = [], [], [], [], []
    for id_, e in entities.items():
        a = e.args
        if a and isinstance(a[0], str) and _is_rooted(reader, e):
            guids.append((id_, e.type, a[0]))
        if e.type == 'IFCBUILDINGSTOREY':
            elevation = a[9] if len(a) > 9 and isinstance(a[9], float) else None
            storeys.append({'id': id_, 'guid': _text(a[0]), 'name': _text(a[2]),
                            'elevation': None if elevation is None else elevation * reader.unit})
            continue
        if e.type == 'IFCSPACE':
            target = spaces
        elif e.type in ('IFCOPENINGELEMENT', 'IFCOPENINGSTANDARDCASE'):
            target = openings
        elif e.type in NOT_ELEMENTS or (types is not None and e.type not in types):
            continue
        else:
            target = elements
        tris = reader.body(e)
        if tris is None:
            continue
        target.append({'id': id_, 'guid': _text(a[0]), 'type': e.type, 'name': _text(a[2]),
                       'storey': storey_of.get(id_, ''), 'triangles': tris})
    return {'elements': elements, 'spaces': spaces, 'openings': openings, 'storeys': storeys,
            'voids': voids, 'fills': fills, 'guids': guids, 'unit': reader.unit,
            'skipped': dict(reader.skipped), 'count': len(entities),
            'schema': schema_match.group(1).upper() if schema_match else ''}


# Entity types that are IfcRoot whatever their second argument (IFC4 makes the owner history
# optional): their first argument is the GlobalId.
_ROOTED = frozenset({'IFCPROJECT', 'IFCPROPERTYSET', 'IFCELEMENTQUANTITY'})


def _is_rooted(reader: _Reader, e: Entity) -> bool:
    """Whether an entity is an IfcRoot (has a GlobalId): a relationship, a product (it has a
    placement and a shape), one of a few known types, or one whose owner history is given."""
    a = e.args
    if e.type in _ROOTED or e.type.startswith('IFCREL'):
        return True
    if len(a) > 1 and isinstance(a[1], Ref):
        owner = reader.get(a[1])
        if owner is not None and owner.type == 'IFCOWNERHISTORY':
            return True
    if len(a) > 6:
        place, shape = reader.get(a[5]), reader.get(a[6])
        return ((place is not None and place.type == 'IFCLOCALPLACEMENT')
                or (shape is not None and shape.type == 'IFCPRODUCTDEFINITIONSHAPE'))
    return False


def read_ifc_file(path: str | Path, **kwargs: Any) -> dict[str, Any]:
    """:func:`read_ifc` of a file (UTF-8, or Latin-1 when it is not)."""
    raw = Path(path).read_bytes()
    try:
        text = raw.decode('utf-8')
    except UnicodeDecodeError:
        text = raw.decode('latin-1')
    return read_ifc(text, **kwargs)
