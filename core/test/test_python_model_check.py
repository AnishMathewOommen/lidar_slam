"""The model checks: python -m lidarslam check-mesh | check-bim.

* ``lidarslam.ifc_read`` reads an IFC as the browser app's ``docs/demo/ifc_read.js`` does (the
  same elements, triangles and areas; compared with it when Node.js is there), units, mapped items,
  breps with holes and half-space cuts included.
* ``lidarslam.mesh_check``: a closed cube is watertight with its volume, an open one has a hole,
  a flipped triangle is found; a room's surface against points that never saw its ceiling has the
  ceiling unsupported; a mesh against itself scores 1.
* ``lidarslam.bim_check``: an L-shaped building written by the browser app's IFC writer is clean;
  the same building measured badly (a wall missing, one 15 cm in, one twice, a door on no wall)
  shows each fault on its own, against points and against the good model.
* The command line writes JSON (no NaN) and Markdown and exits 1 when a gate profile fails.

Fixtures (core/test/data): l_building.ifc and l_building_faulty.ifc were written by wallsIfc
(docs/demo/ifc.js); hand_written_mm.ifc is the millimetre file of web/design_check.mjs.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import shutil
import subprocess

import pytest

lidarslam = pytest.importorskip('lidarslam')
import numpy as np  # noqa: E402

from lidarslam import bim_check, ifc_read, mesh_check, quality_common as qc  # noqa: E402
from lidarslam.__main__ import main  # noqa: E402

DATA = Path(__file__).resolve().parent / 'data'
REPO = Path(__file__).resolve().parents[2]
GOOD = DATA / 'l_building.ifc'
FAULTY = DATA / 'l_building_faulty.ifc'
MM = DATA / 'hand_written_mm.ifc'
UNPLACED = DATA / 'unplaced_face_set.ifc'


def _area(tris: np.ndarray) -> float:
    return float(qc.triangle_areas(tris).sum())


def _box(tris: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    v = tris.reshape(-1, 3)
    return v.min(axis=0), v.max(axis=0)


def _wall_points(path: Path, spacing: float = 0.05, noise: float = 0.01) -> np.ndarray:
    """Points over a model's walls (both faces, not their tops and bottoms), with noise."""
    model = ifc_read.read_ifc_file(path)
    tris = np.concatenate([e['triangles'] for e in model['elements'] if e['type'] == 'IFCWALL'])
    points, _, _ = qc.sample_surface(tris, spacing)
    points = points[(points[:, 2] > 0.05) & (points[:, 2] < 2.65)]
    return points + np.random.default_rng(1).normal(0, noise, points.shape)


# ------------------------------------------------------------------------------ IFC read ---
def test_step_values_and_escapes() -> None:
    assert ifc_read.decode_string("It's \\X2\\53F06240\\X0\\ \\X4\\0001F3E0\\X0\\ a\\\\b") == \
        "It's 台所 🏠 a\\b"
    e = ifc_read.parse_step("ISO-10303-21;\nDATA;\n#1= IFCWALL('g''1',$,'A',/* note */"
                            "(1.5,-2.E-1,.T.),IFCLABEL('x'),(#2,#3),*);\n#2=IFCX(());\nENDSEC;")
    w = e[1]
    assert w.type == 'IFCWALL' and w.args[0] == "g'1"
    assert w.args[3][:2] == [1.5, -0.2] and w.args[3][2].enum == 'T'
    assert w.args[4].type == 'IFCLABEL' and w.args[4].args == ['x']
    assert [r.ref for r in w.args[5]] == [2, 3] and w.args[6] is None
    assert e[2].args == [[]]


def test_triangulate_leaves_the_hole_out() -> None:
    P = [[0, 0], [4, 0], [4, 4], [0, 4], [1, 1], [1, 3], [3, 3], [3, 1]]
    tris = ifc_read.triangulate(P[:4], [P[4:]])
    area = sum(abs((P[j][0] - P[i][0]) * (P[k][1] - P[i][1])
                   - (P[j][1] - P[i][1]) * (P[k][0] - P[i][0])) / 2 for i, j, k in tris)
    assert math.isclose(area, 12, abs_tol=1e-9)


def test_hand_written_millimetre_file() -> None:
    r = ifc_read.read_ifc_file(MM)
    assert r['unit'] == 0.001
    by = {e['guid']: e for e in r['elements']}
    assert sorted(by) == ['bounded', 'cube', 'cut', 'plate']  # not the opening, not the space
    assert by['cube']['name'] == 'Cube 箱'
    lo, hi = _box(by['cube']['triangles'])  # turned 90 degrees about the target, at (10, 2)
    assert np.allclose([lo[0], hi[0], lo[1], hi[1], hi[2]], [9, 10, 2, 3, 1], atol=1e-9)
    assert math.isclose(_area(by['cube']['triangles']), 6, abs_tol=1e-9)
    assert math.isclose(_area(by['plate']['triangles']), 3, abs_tol=1e-9)  # its hole left out
    lo, hi = _box(by['cut']['triangles'])
    assert math.isclose(hi[2], 2.5, abs_tol=1e-9) and math.isclose(lo[1], 4.9, abs_tol=1e-9)
    assert math.isclose(_area(by['cut']['triangles']), 20 + 1 + 0.8, abs_tol=1e-9)
    bt = by['bounded']['triangles'].reshape(-1, 3)
    assert math.isclose(bt[:, 2].max(), 3, abs_tol=1e-9)  # the bounded cut leaves the rest whole
    assert not np.any((bt[:, 0] < 0.9) & (bt[:, 2] > 2.51))  # nothing above 2.5 m near its start
    assert len(r['openings']) == 1 and len(r['spaces']) == 1


def test_own_ifc_storeys_spaces_openings() -> None:
    r = ifc_read.read_ifc_file(GOOD)
    types = sorted(e['type'] for e in r['elements'])
    assert types == ['IFCDOOR'] + ['IFCWALL'] * 7 + ['IFCWINDOW']
    assert r['schema'] == 'IFC4'
    assert [(s['name'], s['elevation']) for s in r['storeys']] == [('Ground floor', 0.0)]
    assert len(r['openings']) == 2 and len(r['voids']) == 2 and len(r['fills']) == 2
    assert r['spaces'][0]['name'] == 'Kitchen 台所'
    assert all(e['storey'] == 'Ground floor' for e in r['elements'] + r['spaces'])
    lo, hi = _box(r['elements'][0]['triangles'])  # the first wall: 12 m along x, 0.2 m thick
    assert np.allclose([lo[0], hi[0], lo[1], hi[1], hi[2]], [0, 12, -0.1, 0.1, 2.7], atol=1e-6)
    assert math.isclose(_area(r['elements'][0]['triangles']), 2 * 2.4 + 2 * 32.4 + 2 * 0.54,
                        abs_tol=1e-6)


def test_an_element_without_a_placement_is_in_the_world_frame() -> None:
    # bim_export.py writes its elements so: the placement is optional in IFC.
    r = ifc_read.read_ifc_file(UNPLACED)
    (wall,) = r['elements']
    assert (wall['type'], wall['name'], wall['storey']) == ('IFCWALL', 'Wall 1', 'Storey')
    lo, hi = _box(wall['triangles'])
    assert np.allclose([*lo, *hi], [1, 2, 0, 5, 2.2, 2.5])
    assert math.isclose(_area(wall['triangles']), 2 * 10 + 2 * 0.8 + 2 * 0.5, abs_tol=1e-9)
    m = bim_check.model_check(r)
    assert m['elements'] == 1 and m['open_bodies'] == 0 and m['malformed_guids'] == 0


@pytest.mark.skipif(shutil.which('node') is None or not (REPO / 'docs/demo/ifc_read.js').is_file(),
                    reason='needs Node.js and the browser app sources')
def test_same_geometry_as_the_browser_reader(tmp_path: Path) -> None:
    script = tmp_path / 'read.mjs'
    script.write_text(
        "import { readFileSync } from 'node:fs';\n"
        f"import {{ readIfc }} from '{(REPO / 'docs/demo/ifc_read.js').as_uri()}';\n"
        'const out = {};\n'
        'for (const path of process.argv.slice(2)) {\n'
        "  const r = readIfc(readFileSync(path, 'utf8'));\n"
        '  out[path] = r.elements.map((e) => ({ guid: e.guid, type: e.type, name: e.name,\n'
        '    storey: e.storey, triangles: Array.from(e.triangles) }));\n'
        '}\n'
        'console.log(JSON.stringify(out));\n')
    paths = [str(p) for p in (GOOD, FAULTY, MM, UNPLACED)]
    result = subprocess.run(['node', str(script), *paths], capture_output=True, text=True,
                            check=True)
    js = json.loads(result.stdout)
    for path in paths:
        ours = ifc_read.read_ifc_file(path)['elements']
        theirs = js[path]
        assert [(e['guid'], e['type'], e['name'], e['storey']) for e in ours] == \
            [(e['guid'], e['type'], e['name'], e['storey']) for e in theirs]
        for e, t in zip(ours, theirs):
            assert np.allclose(e['triangles'].ravel(), t['triangles'], atol=1e-9)


# ---------------------------------------------------------------------------------- mesh ---
CUBE_V = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0],
                   [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]], float)
CUBE_F = np.array([(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4),
                   (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)])


def test_mesh_topology_of_a_cube() -> None:
    closed = mesh_check.mesh_topology(CUBE_V, CUBE_F)
    assert closed['watertight'] and closed['volume_m3'] == pytest.approx(1.0)
    assert closed['boundary_edges'] == 0 and closed['pieces'] == 1
    assert closed['surface_area_m2'] == pytest.approx(6.0)
    opened = mesh_check.mesh_topology(CUBE_V, CUBE_F[2:])  # the bottom taken away
    assert not opened['watertight'] and opened['boundary_loops'] == 1
    assert opened['boundary_edges'] == 4 and opened['boundary_length_m'] == pytest.approx(4.0)
    flipped = CUBE_F.copy()
    flipped[0] = flipped[0][::-1]
    t = mesh_check.mesh_topology(CUBE_V, flipped)
    assert t['inconsistently_oriented_edges'] == 3 and t['volume_m3'] is None
    extra = np.vstack([CUBE_V, [[5, 5, 5]]])
    t = mesh_check.mesh_topology(extra, np.vstack([CUBE_F, CUBE_F[:1], [[0, 0, 1]]]))
    assert t['unused_vertices'] == 1 and t['duplicate_triangles'] == 1
    assert t['degenerate_triangles'] == 1 and t['non_manifold_edges'] == 3


def _room() -> tuple[np.ndarray, np.ndarray]:
    """A room 6 x 4 x 2.7 m: four walls, a floor and a ceiling, each a grid of triangles."""
    def grid(o, u, v, nu, nv):
        ii, jj = np.meshgrid(np.arange(nu + 1), np.arange(nv + 1), indexing='ij')
        verts = o + ii.reshape(-1, 1) * u / nu + jj.reshape(-1, 1) * v / nv
        idx = (np.arange(nu)[:, None] * (nv + 1) + np.arange(nv)[None]).ravel()
        f = np.concatenate([np.stack([idx, idx + nv + 1, idx + nv + 2], 1),
                            np.stack([idx, idx + nv + 2, idx + 1], 1)])
        return verts, f
    o, x, y, z = np.zeros(3), np.array([6., 0, 0]), np.array([0, 4., 0]), np.array([0, 0, 2.7])
    parts = [grid(o, x, z, 30, 10), grid(o + y, x, z, 30, 10), grid(o, y, z, 20, 10),
             grid(o + x, y, z, 20, 10), grid(o, x, y, 30, 20), grid(o + z, x, y, 30, 20)]
    vertices, faces, n = [], [], 0
    for v, f in parts:
        vertices.append(v)
        faces.append(f + n)
        n += len(v)
    return np.concatenate(vertices), np.concatenate(faces)


def _write_ply(path: Path, vertices: np.ndarray, faces: np.ndarray, binary: bool = True) -> None:
    head = (f'ply\nformat {"binary_little_endian" if binary else "ascii"} 1.0\n'
            f'element vertex {len(vertices)}\nproperty float x\nproperty float y\nproperty float z\n'
            f'element face {len(faces)}\nproperty list uchar int vertex_indices\nend_header\n')
    if binary:
        f = np.zeros(len(faces), dtype=[('n', 'u1'), ('v', '<i4', (3,))])
        f['n'], f['v'] = 3, faces
        path.write_bytes(head.encode() + vertices.astype('<f4').tobytes() + f.tobytes())
    else:
        rows = [' '.join(f'{c:g}' for c in v) for v in vertices]
        rows += ['3 ' + ' '.join(str(int(i)) for i in t) for t in faces]
        path.write_text(head + '\n'.join(rows) + '\n')


def test_mesh_readers_agree(tmp_path: Path) -> None:
    vertices, faces = _room()
    _write_ply(tmp_path / 'b.ply', vertices, faces)
    _write_ply(tmp_path / 'a.ply', vertices, faces, binary=False)
    (tmp_path / 'm.obj').write_text(''.join(f'v {x} {y} {z}\n' for x, y, z in vertices)
                                    + ''.join(f'f {a + 1} {b + 1}/1 {c + 1}//2\n'
                                              for a, b, c in faces))
    for name in ('b.ply', 'a.ply', 'm.obj'):
        v, f = qc.read_mesh(tmp_path / name)
        assert np.allclose(v, vertices, atol=1e-5) and np.array_equal(f, faces), name
    quad = tmp_path / 'q.ply'
    quad.write_text('ply\nformat ascii 1.0\nelement vertex 4\nproperty float x\nproperty float y\n'
                    'property float z\nelement face 1\nproperty list uchar int vertex_indices\n'
                    'end_header\n0 0 0\n1 0 0\n1 1 0\n0 1 0\n4 0 1 2 3\n')
    assert qc.read_mesh(quad)[1].tolist() == [[0, 1, 2], [0, 2, 3]]


def test_point_triangle_distance_is_exact() -> None:
    rng = np.random.default_rng(0)
    tris = rng.uniform(-3, 3, (40, 3, 3))
    points = rng.uniform(-4, 4, (2000, 3))
    brute = qc.point_triangle_distance(points[:, None], tris[None, :, 0], tris[None, :, 1],
                                       tris[None, :, 2]).min(axis=1)
    d, t = qc.SurfaceIndex(tris).query(points)
    assert np.allclose(d, brute, atol=1e-12) and np.all(t >= 0)
    near, _ = qc.SurfaceIndex(tris).query(points, reach=0.1)
    assert np.all(np.isinf(near[brute > 0.1])) and np.allclose(near[brute <= 0.1], brute[brute <= 0.1])


def test_mesh_against_points_finds_the_unseen_ceiling(tmp_path: Path) -> None:
    vertices, faces = _room()
    _write_ply(tmp_path / 'room.ply', vertices, faces)
    points, _, _ = qc.sample_surface(vertices[faces], 0.03)
    points = points[points[:, 2] < 2.6]  # the ceiling never seen
    points += np.random.default_rng(0).normal(0, 0.005, points.shape)
    np.save(tmp_path / 'points.npy', points)
    r = mesh_check.check(tmp_path / 'room.ply', points_path=tmp_path / 'points.npy',
                         reference_path=tmp_path / 'room.ply')
    p = r['against_points']
    assert p['unsupported_area_m2'] == pytest.approx(24.0, rel=0.05)  # the 6 x 4 ceiling
    assert p['at']['5cm']['recall'] == pytest.approx(1.0)
    assert p['at']['5cm']['precision'] == pytest.approx(0.765, abs=0.03)  # all but the ceiling
    assert p['completeness_m']['median'] < 0.01
    ref = r['against_reference']
    assert ref['reference_kind'] == 'mesh' and ref['at']['2cm']['fscore'] == pytest.approx(1.0)
    assert r['mesh']['pieces'] == 6 and not r['mesh']['watertight']  # its sides are not welded
    json.dumps(r, allow_nan=False)


# ----------------------------------------------------------------------------------- BIM ---
def test_good_model_on_its_own() -> None:
    m = bim_check.model_check(ifc_read.read_ifc_file(GOOD))
    assert m['walls'] == 7 and m['elements'] == 9 and m['spaces'] == 1 and m['openings'] == 2
    assert m['malformed_guids'] == 0 and m['duplicate_guids'] == 0
    assert m['openings_voiding_nothing'] == 0 and m['fillings_without_opening'] == 0
    assert m['elements_without_storey'] == 0 and m['open_bodies'] == 0
    assert m['clashes'] == 0 and m['joins'] == 7  # walls meet at corners: no clash
    assert m['space_list'][0]['area_m2'] == pytest.approx(5.8 * 9.8)
    assert m['space_list'][0]['height_m'] == pytest.approx(2.7)


def test_faulty_model_on_its_own() -> None:
    m = bim_check.model_check(ifc_read.read_ifc_file(FAULTY))
    assert m['clashes'] == 1  # wall 1 twice
    c = m['clash_list'][0]
    assert {c['a'], c['b']} == {'Wall 1', 'Wall 7'} and c['overlap_share'] == pytest.approx(1.0)
    assert m['fillings_without_opening'] == 1  # the door on no wall


def _prism(polygon: list, z0: float, z1: float) -> np.ndarray:
    """A closed prism over a simple polygon (its caps by ear clipping), as triangles."""
    caps = ifc_read.triangulate(polygon)
    tris = []
    for i, j, k in caps:
        tris.append([[*polygon[i], z0], [*polygon[k], z0], [*polygon[j], z0]])
        tris.append([[*polygon[i], z1], [*polygon[j], z1], [*polygon[k], z1]])
    for i, a in enumerate(polygon):
        b = polygon[(i + 1) % len(polygon)]
        tris.append([[*a, z0], [*b, z0], [*b, z1]])
        tris.append([[*a, z0], [*b, z1], [*a, z1]])
    return np.asarray(tris, float)


def _model(*elements: tuple[str, np.ndarray]) -> dict:
    return {'schema': 'IFC4', 'count': 0, 'unit': 1.0, 'storeys': [], 'spaces': [],
            'openings': [], 'voids': {}, 'fills': {}, 'skipped': {}, 'guids': [],
            'elements': [{'id': i, 'guid': f'g{i}', 'type': kind, 'name': f'{kind} {i}',
                          'storey': 1, 'triangles': tris}
                         for i, (kind, tris) in enumerate(elements)]}


def test_clashes_follow_closed_bodies_not_their_hulls() -> None:
    # An L-shaped slab and a column standing in its notch: the slab's hull holds the notch, its
    # body does not. A second column inside the slab does clash.
    slab = _prism([[0, 0], [6, 0], [6, 2], [2, 2], [2, 6], [0, 6]], 0.0, 0.3)
    in_notch = _prism([[3, 3], [4, 3], [4, 4], [3, 4]], -0.5, 1.0)
    inside = _prism([[0.5, 0.5], [1.0, 0.5], [1.0, 1.0], [0.5, 1.0]], 0.0, 0.3)
    m = bim_check.model_check(_model(('IFCSLAB', slab), ('IFCCOLUMN', in_notch)))
    assert m['clashes'] == 0 and m['joins'] == 0 and m['open_bodies'] == 0
    m = bim_check.model_check(_model(('IFCSLAB', slab), ('IFCCOLUMN', inside)))
    assert m['clashes'] == 1
    assert m['clash_list'][0]['overlap_share'] == pytest.approx(1.0, abs=0.02)
    assert m['clash_list'][0]['overlap_m3'] == pytest.approx(0.5 * 0.5 * 0.3, rel=0.02)


def test_solids_touching_along_an_edge_are_closed() -> None:
    # A window as a frame and a pane, two closed solids sharing edges (four triangles each),
    # is closed; the pane alone as one open face is not.
    frame = _prism([[0, 0], [1, 0], [1, 0.1], [0, 0.1]], 0.0, 1.0)
    pane = _prism([[1, 0], [2, 0], [2, 0.1], [1, 0.1]], 0.0, 1.0)
    assert bim_check.closed_body(np.concatenate([frame, pane]))
    sheet = np.asarray([[[0, 0, 0], [1, 0, 0], [1, 0, 1]],
                        [[0, 0, 0], [1, 0, 1], [0, 0, 1]]], float)
    assert not bim_check.closed_body(np.concatenate([frame, sheet]))
    m = bim_check.model_check(_model(('IFCWINDOW', np.concatenate([frame, sheet]))))
    assert m['open_bodies'] == 1 and m['open_bodies_by_type'] == {'IFCWINDOW': 1}


def test_body_volume_whichever_way_its_triangles_wind() -> None:
    # bim_export.py winds a box's top as its bottom: the plain divergence sum then depends on
    # where the origin is. An L slab and a box touching it along an edge: 0.75 + 0.2 m3.
    slab = _prism([[0, 0], [1, 0], [1, 0.5], [0.5, 0.5], [0.5, 1], [0, 1]], 0.0, 1.0)
    box = _prism([[1, 0.5], [1.5, 0.5], [1.5, 0.9], [1, 0.9]], 1.0, 2.0)
    body = np.concatenate([slab, box])
    flipped = body.copy()
    flipped[::3] = flipped[::3][:, [0, 2, 1]]
    for tris in (body, flipped, flipped + [40.0, -7.0, 3.0]):
        assert bim_check.body_volume(tris) == pytest.approx(0.95)
    a, b, c = flipped[:, 0], flipped[:, 1], flipped[:, 2]
    assert abs(np.einsum('ij,ij->i', a, np.cross(b, c)).sum() / 6) != pytest.approx(0.95)


def test_overlap_grid_stays_small_for_a_touching_contact() -> None:
    # Two faces touching (an overlap a micrometre thick) once asked for tens of millions of cells.
    n = bim_check._grid_shape(np.array([10.0, 10.0, 1e-6]), 40_000)
    assert n[2] == 1 and 30_000 <= int(np.prod(n)) <= 50_000


def test_guid_checks() -> None:
    text = GOOD.read_text(encoding='utf-8')
    first = ifc_read.read_ifc(text)['elements'][0]['guid']
    second = ifc_read.read_ifc(text)['elements'][1]['guid']
    broken = text.replace(second, first).replace("'Site'", "'Site'", 1)
    m = bim_check.model_check(ifc_read.read_ifc(broken))
    assert m['duplicate_guids'] == 1
    bad = text.replace(first, 'not-a-guid', 1)
    assert bim_check.model_check(ifc_read.read_ifc(bad))['malformed_guids'] == 1


def test_model_against_points(tmp_path: Path) -> None:
    np.save(tmp_path / 'p.npy', _wall_points(GOOD))
    good = bim_check.check(GOOD, points_path=tmp_path / 'p.npy')['against_points']
    assert good['explained_ratio'] == pytest.approx(1.0)
    assert good['within_tolerance_ratio'] > 0.99 and good['distance_m']['median'] < 0.015
    assert good['unsupported_walls'] == 0 and good['walls']['coverage_mean'] > 0.95
    # The faulty model against the good building's points: wall 6 lies 15 cm in.
    bad = bim_check.check(FAULTY, points_path=tmp_path / 'p.npy')['against_points']
    walls = sorted((r for r in bad['element_list'] if r['type'] == 'IFCWALL'), key=lambda r: r['coverage'])
    worst = walls[0]
    assert worst['name'] == 'Wall 6' and 0.04 < worst['median_m'] < 0.1 and worst['coverage'] < 0.5
    assert all(r['coverage'] > 0.9 for r in walls[1:])
    # Off the map, but there: within the presence radius it is all seen, so it is not made up.
    assert worst['presence'] > 0.9 and bad['unsupported_walls'] == 0
    assert bad['explained_ratio'] < 0.99  # the points of the missing wall 7 (beyond its neighbours)
    # The door on no wall: nothing supports it.
    assert bad['by_type']['IFCDOOR']['unsupported'] == 1
    # A presence radius no wider than the support one asks no more than the coverage does.
    tight = bim_check.check(FAULTY, points_path=tmp_path / 'p.npy', presence=0.05)['against_points']
    assert all(r['presence'] == r['coverage'] for r in tight['element_list'])


def test_model_against_reference() -> None:
    r = bim_check.check(FAULTY, reference_path=GOOD)['against_reference']
    w = r['walls']
    assert (w['ours'], w['reference']) == (7, 7)
    assert w['missed_reference_walls'] == ['Wall 7'] and w['recall'] == pytest.approx(6 / 7)
    assert w['precision'] == pytest.approx(1.0)  # every wall of ours lies on a reference wall
    assert w['within']['10cm'] == pytest.approx(1.0)  # 15 cm in: 5 cm outside the 0.2 m body
    assert w['covered_ratio'] < 1.0
    assert r['storeys']['max_abs_difference_m'] == 0.0
    assert r['spaces'] == {'ours': 0, 'reference': 1, 'area_ours_m2': 0.0,
                           'area_reference_m2': pytest.approx(56.84), 'area_ratio': 0.0}
    assert r['surfaces']['at']['5cm']['recall'] < 0.9
    same = bim_check.check(GOOD, reference_path=GOOD)['against_reference']
    assert same['walls']['fscore'] == pytest.approx(1.0)
    assert same['walls']['distance_m']['max'] == pytest.approx(0.0)
    assert same['surfaces']['at']['5cm']['fscore'] == pytest.approx(1.0)


def test_reference_transform_moves_the_reference(tmp_path: Path) -> None:
    shift = np.eye(4)
    shift[0, 3] = 0.5
    (tmp_path / 't.txt').write_text(' '.join(str(v) for v in shift.ravel()))
    moved = bim_check.check(GOOD, reference_path=GOOD,
                            reference_transform=qc.read_transform(tmp_path / 't.txt'))
    assert moved['against_reference']['walls']['fscore'] < 1.0


# ---------------------------------------------------------------------------- command line ---
def test_command_line_reports_and_gate(tmp_path: Path, capsys) -> None:
    np.save(tmp_path / 'p.npy', _wall_points(GOOD))
    out, md = tmp_path / 'r.json', tmp_path / 'r.md'
    profile = tmp_path / 'profile.json'
    profile.write_text(json.dumps({'name': 'walls', 'cases': {'own': {'rules': {
        'model.clashes': {'exact': 0}, 'against_points.unsupported_walls': {'max': 0},
        'against_reference.walls.recall': {'min': 0.95}}}}}))
    args = ['check-bim', str(GOOD), '--points', str(tmp_path / 'p.npy'), '--reference', str(GOOD),
            '--out', str(out), '--markdown', str(md), '--profile', str(profile), '--quiet']
    assert main(args) == 0
    report = json.loads(out.read_text())
    assert report['gate']['passed'] and report['gate']['case'] == 'own'
    assert md.read_text().startswith('# BIM check: l_building.ifc')
    args[1] = str(FAULTY)
    assert main(args) == 1
    report = json.loads(out.read_text())
    assert sorted(v.split(':')[0] for v in report['gate']['violations']) == \
        ['against_reference.walls.recall', 'model.clashes']
    assert 'FAILED' in md.read_text()
    vertices, faces = _room()
    _write_ply(tmp_path / 'room.ply', vertices, faces)
    assert main(['check-mesh', str(tmp_path / 'room.ply')]) == 0
    assert '| Closed (watertight) | no |' in capsys.readouterr().out
