"""A surface mesh made from a map, checked: on its own, against the map's points, and against a
reference (a mesh or a point cloud measured another way).

* On its own (``mesh``): degenerate, duplicate and sliver triangles, unused vertices, boundary edges
  (holes) and their loops, non-manifold edges, edges whose two triangles disagree on which side is
  out, connected pieces, whether it is closed (watertight), its area and (closed) its volume.
* Against the map's points (``against_points``): how far the surface lies from the points
  (accuracy: points spread over the surface, each one's distance to the nearest map point) and how
  far the points lie from the surface (completeness), the precision, recall and F-score within each
  threshold, and the surface no point is near (``unsupported_area``): what a reconstruction such as
  Screened Poisson made up where nothing was measured.
* Against a reference (``against_reference``): the same precision, recall and F-score with the
  reference as the truth (the Tanks and Temples measure).

numpy and scipy only. BSD-2-Clause.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import numpy as np

from lidarslam import quality_common as qc

DEFAULTS = {
    'taus': (0.02, 0.05, 0.10),  # m, the thresholds precision, recall and F-score are given at
    'support': 0.10,  # m, surface farther than this from every map point is unsupported
    'spacing': 0.02,  # m, points spread over the surface this far apart (fewer on a large one)
    'max_samples': 2_000_000,
    'voxel': 0.0,  # m, the map's points thinned to one per cube this size first (0: all)
    'sliver': 0.1,  # a triangle whose quality (1 equilateral, 0 flat) is below this is a sliver
    'small_piece': 0.01,  # a piece with fewer than this share of the triangles is a small piece
}


# ------------------------------------------------------------------------------ alone ---
def mesh_topology(vertices: np.ndarray, faces: np.ndarray, *, sliver: float = DEFAULTS['sliver'],
                  small_piece: float = DEFAULTS['small_piece']) -> dict[str, Any]:
    """The mesh on its own: counts, defects, pieces, closed or not, area and volume."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components

    vertices = np.asarray(vertices, float).reshape(-1, 3)
    faces = np.asarray(faces, np.int64).reshape(-1, 3)
    out: dict[str, Any] = {'vertices': int(len(vertices)), 'triangles': int(len(faces))}
    bad_index = (faces < 0) | (faces >= len(vertices))
    out['out_of_range_triangles'] = int(np.any(bad_index, axis=1).sum())
    faces = faces[~np.any(bad_index, axis=1)]
    if not len(faces):
        out.update({'watertight': False, 'surface_area_m2': 0.0})
        return out
    tris = vertices[faces]
    areas = qc.triangle_areas(tris)
    repeated = (faces[:, 0] == faces[:, 1]) | (faces[:, 1] == faces[:, 2]) | (faces[:, 2] == faces[:, 0])
    degenerate = repeated | (areas <= 1e-12)
    out['degenerate_triangles'] = int(degenerate.sum())
    _, first = np.unique(np.sort(faces, axis=1), axis=0, return_index=True)
    out['duplicate_triangles'] = int(len(faces) - len(first))
    used = np.zeros(len(vertices), bool)
    used[faces.ravel()] = True
    out['unused_vertices'] = int((~used).sum())
    # Quality: 4 sqrt(3) area / (sum of squared edges): 1 for an equilateral triangle, 0 flat.
    e2 = (np.sum((tris[:, 1] - tris[:, 0]) ** 2, axis=1) + np.sum((tris[:, 2] - tris[:, 1]) ** 2, axis=1)
          + np.sum((tris[:, 0] - tris[:, 2]) ** 2, axis=1))
    quality = np.where(e2 > 0, 4 * math.sqrt(3) * areas / np.where(e2 > 0, e2, 1), 0.0)
    out['sliver_triangles'] = int(((quality < sliver) & ~degenerate).sum())
    out['sliver_threshold'] = sliver
    edge_lengths = np.sqrt(np.concatenate([np.sum((tris[:, a] - tris[:, b]) ** 2, axis=1)
                                           for a, b in ((0, 1), (1, 2), (2, 0))]))
    out['edge_length_m'] = qc.stats(edge_lengths)

    good = faces[~degenerate]
    # Edges: each triangle's three, directed; undirected keys count the triangles on each.
    directed = np.concatenate([good[:, [0, 1]], good[:, [1, 2]], good[:, [2, 0]]])
    undirected = np.sort(directed, axis=1)
    keys, inverse, uses = np.unique(undirected, axis=0, return_inverse=True, return_counts=True)
    inverse = inverse.ravel()
    out['edges'] = int(len(keys))
    boundary = uses == 1
    out['boundary_edges'] = int(boundary.sum())
    out['non_manifold_edges'] = int((uses > 2).sum())
    # Orientation: an edge shared by two triangles is walked once each way when they agree.
    forward = (directed[:, 0] < directed[:, 1]).astype(np.int64)
    forward_count = np.bincount(inverse, weights=forward, minlength=len(keys))
    two = uses == 2
    out['inconsistently_oriented_edges'] = int((two & (forward_count != 1)).sum())
    # Holes: the boundary edges' loops (pieces of the graph they make).
    if boundary.any():
        b = keys[boundary]
        nodes, local = np.unique(b.ravel(), return_inverse=True)
        local = local.reshape(-1, 2)
        graph = coo_matrix((np.ones(len(local)), (local[:, 0], local[:, 1])),
                           shape=(len(nodes), len(nodes)))
        out['boundary_loops'] = int(connected_components(graph, directed=False)[0])
        loop_length = np.linalg.norm(vertices[b[:, 0]] - vertices[b[:, 1]], axis=1).sum()
        out['boundary_length_m'] = float(loop_length)
    else:
        out['boundary_loops'] = 0
        out['boundary_length_m'] = 0.0
    # Pieces: triangles joined by shared vertices.
    if len(good):
        rows = np.repeat(np.arange(len(good)), 3)
        graph = coo_matrix((np.ones(len(rows)), (rows, good.ravel())),
                           shape=(len(good), len(vertices))).tocsr()
        adjacency = graph @ graph.T
        count, labels = connected_components(adjacency, directed=False)
        sizes = np.bincount(labels)
        out['pieces'] = int(count)
        out['largest_piece_share'] = float(sizes.max() / len(good))
        out['small_pieces'] = int((sizes < small_piece * len(good)).sum())
    else:
        out['pieces'] = 0
        out['largest_piece_share'] = None
        out['small_pieces'] = 0
    out['small_piece_threshold'] = small_piece
    out['watertight'] = bool(out['boundary_edges'] == 0 and out['non_manifold_edges'] == 0)
    out['surface_area_m2'] = float(areas.sum())
    lo, hi = vertices[used].min(axis=0), vertices[used].max(axis=0)
    out['bounds_m'] = {'min': lo.tolist(), 'max': hi.tolist()}
    if out['watertight'] and out['inconsistently_oriented_edges'] == 0:
        t = vertices[good]
        out['volume_m3'] = float(abs(np.einsum('ij,ij->i', t[:, 0], np.cross(t[:, 1], t[:, 2])).sum()) / 6)
    else:
        out['volume_m3'] = None
    return out


# ------------------------------------------------------------------- against points ---
def precision_recall(accuracy: np.ndarray, completeness: np.ndarray, taus: list[float],
                     weights: np.ndarray | None = None) -> dict[str, dict[str, float | None]]:
    """Precision (share of the model within tau of the truth), recall (share of the truth within
    tau of the model) and F-score at each threshold. ``weights``: the area each model point holds."""
    out = {}
    for tau in taus:
        if len(accuracy):
            w = np.ones(len(accuracy)) if weights is None else weights
            precision = float(w[accuracy <= tau].sum() / w.sum())
        else:
            precision = None
        recall = float(np.mean(completeness <= tau)) if len(completeness) else None
        out[qc.tau_key(tau)] = {'tau_m': tau, 'precision': precision, 'recall': recall,
                                'fscore': qc.fscore(precision, recall)}
    return out


def against_points(tris: np.ndarray, points: np.ndarray, *, taus: list[float],
                   support: float = DEFAULTS['support'], spacing: float = DEFAULTS['spacing'],
                   max_samples: int = DEFAULTS['max_samples']) -> dict[str, Any]:
    """The surface against the map's points: accuracy, completeness, precision, recall, F-score,
    and the area no point supports."""
    samples, _, each = qc.sample_surface(tris, spacing, max_samples)
    accuracy = qc.nearest_point_distance(samples, points)
    index = qc.SurfaceIndex(tris, spacing=max(spacing, 0.02))
    completeness, _ = index.query(points)
    unsupported = accuracy > support
    area = qc.triangle_areas(tris).sum()
    return {
        'points': int(len(points)),
        'surface_samples': int(len(samples)),
        'sample_spacing_m': float(math.sqrt(each)) if each else None,
        'accuracy_m': qc.stats(accuracy),
        'completeness_m': qc.stats(completeness),
        'at': precision_recall(accuracy, completeness, taus),
        'support_tau_m': support,
        'unsupported_area_m2': float(unsupported.sum() * each) if len(samples) else None,
        'unsupported_area_ratio': float(unsupported.mean()) if len(samples) else None,
        'surface_area_m2': float(area),
    }


def against_reference(tris: np.ndarray, reference: dict[str, np.ndarray], *, taus: list[float],
                      spacing: float = DEFAULTS['spacing'],
                      max_samples: int = DEFAULTS['max_samples']) -> dict[str, Any]:
    """The surface against a reference mesh ({'triangles'}) or point cloud ({'points'})."""
    samples, _, each = qc.sample_surface(tris, spacing, max_samples)
    ours = qc.SurfaceIndex(tris, spacing=max(spacing, 0.02))
    if 'triangles' in reference:
        ref_tris = reference['triangles']
        truth, _, _ = qc.sample_surface(ref_tris, spacing, max_samples)
        accuracy, _ = qc.SurfaceIndex(ref_tris, spacing=max(spacing, 0.02)).query(samples)
        kind = 'mesh'
    else:
        truth = reference['points']
        accuracy = qc.nearest_point_distance(samples, truth)
        kind = 'points'
    completeness, _ = ours.query(truth)
    return {
        'reference_kind': kind,
        'reference_points': int(len(truth)),
        'surface_samples': int(len(samples)),
        'accuracy_m': qc.stats(accuracy),
        'completeness_m': qc.stats(completeness),
        'at': precision_recall(accuracy, completeness, taus),
        'chamfer_m': (None if not len(samples) or not len(truth) else
                      float((np.mean(accuracy[np.isfinite(accuracy)])
                             + np.mean(completeness[np.isfinite(completeness)])) / 2)),
    }


# --------------------------------------------------------------------------- report ---
def check(mesh_path: str | Path, *, points_path: str | Path | None = None,
          reference_path: str | Path | None = None, points_transform: np.ndarray | None = None,
          reference_transform: np.ndarray | None = None, taus=DEFAULTS['taus'],
          support: float = DEFAULTS['support'], spacing: float = DEFAULTS['spacing'],
          voxel: float = DEFAULTS['voxel'], max_samples: int = DEFAULTS['max_samples'],
          sliver: float = DEFAULTS['sliver'], small_piece: float = DEFAULTS['small_piece']
          ) -> dict[str, Any]:
    """The mesh at ``mesh_path`` checked: the report (JSON-ready)."""
    taus = qc.parse_taus(taus)
    vertices, faces = qc.read_mesh(mesh_path)
    report: dict[str, Any] = {
        'schema_version': 1, 'kind': 'mesh',
        'inputs': {'mesh': str(mesh_path), 'points': str(points_path) if points_path else None,
                   'reference': str(reference_path) if reference_path else None},
        'settings': {'taus_m': taus, 'support_m': support, 'spacing_m': spacing, 'voxel_m': voxel,
                     'max_samples': max_samples},
        'mesh': mesh_topology(vertices, faces, sliver=sliver, small_piece=small_piece),
        'warnings': [],
    }
    valid = faces[np.all((faces >= 0) & (faces < len(vertices)), axis=1)]
    tris = vertices[valid]
    tris = tris[qc.triangle_areas(tris) > 1e-12]
    if points_path:
        points = qc.read_points(points_path)
        points = qc.voxel_downsample(qc.transform_points(points_transform, points), voxel)
        report['against_points'] = against_points(tris, points, taus=taus, support=support,
                                                  spacing=spacing, max_samples=max_samples)
        median = report['against_points']['accuracy_m']['median']
        if median is not None and median > 10 * max(taus):
            report['warnings'].append(
                f'the surface lies {median:.2f} m (median) from the points: are they in the same '
                'frame? (--points-transform)')
    if reference_path:
        reference = _read_reference(reference_path, reference_transform)
        report['against_reference'] = against_reference(tris, reference, taus=taus,
                                                        spacing=spacing, max_samples=max_samples)
    m = report['mesh']
    if m.get('non_manifold_edges'):
        report['warnings'].append(f"{m['non_manifold_edges']} edges are shared by more than two "
                                  'triangles (non-manifold)')
    if m.get('inconsistently_oriented_edges'):
        report['warnings'].append(f"{m['inconsistently_oriented_edges']} edges join triangles "
                                  'facing opposite ways')
    return qc.finite(report)


def _read_reference(path: str | Path, transform: np.ndarray | None) -> dict[str, np.ndarray]:
    suffix = Path(path).suffix.lower()
    if suffix in ('.obj', '.ply'):
        vertices, faces = qc.read_mesh(path)
        if len(faces):
            vertices = qc.transform_points(transform, vertices)
            return {'triangles': vertices[faces]}
        return {'points': qc.transform_points(transform, vertices)}
    return {'points': qc.transform_points(transform, qc.read_points(path))}


def markdown(report: dict[str, Any]) -> str:
    """The report as Markdown, to read or to paste in a pull request."""
    m = report['mesh']
    lines = [f"# Mesh check: {Path(report['inputs']['mesh']).name}", '']
    if report.get('gate'):
        g = report['gate']
        lines += [f"**Gate {g['profile']}{' / ' + g['case'] if g['case'] else ''}: "
                  f"{'passed' if g['passed'] else 'FAILED'}** ({g['rules']} rules)", '']
        lines += [f'- {v}' for v in g['violations']] + ([''] if g['violations'] else [])
    lines += ['## The mesh on its own', '', '| | |', '|---|---|',
              f"| Vertices / triangles | {m['vertices']} / {m['triangles']} |",
              f"| Closed (watertight) | {qc.fmt(m.get('watertight'))} |",
              f"| Holes (boundary loops) | {m.get('boundary_loops', 0)} "
              f"({qc.fmt(m.get('boundary_length_m'), ' m', 1, 2)} of edge) |",
              f"| Non-manifold edges | {m.get('non_manifold_edges', 0)} |",
              f"| Edges joining triangles facing opposite ways | "
              f"{m.get('inconsistently_oriented_edges', 0)} |",
              f"| Pieces (largest's share) | {m.get('pieces', 0)} "
              f"({qc.pct(m.get('largest_piece_share'))}); small: {m.get('small_pieces', 0)} |",
              f"| Degenerate / duplicate / sliver triangles | {m.get('degenerate_triangles', 0)} / "
              f"{m.get('duplicate_triangles', 0)} / {m.get('sliver_triangles', 0)} |",
              f"| Unused vertices | {m.get('unused_vertices', 0)} |",
              f"| Area | {qc.fmt(m.get('surface_area_m2'), ' m²', 1, 2)} |",
              f"| Volume | {qc.fmt(m.get('volume_m3'), ' m³', 1, 3)} |", '']
    for key, title in (('against_points', "Against the map's points"),
                       ('against_reference', 'Against the reference')):
        part = report.get(key)
        if not part:
            continue
        lines += [f'## {title}', '',
                  f"Accuracy (surface → {'points' if key == 'against_points' else 'reference'}): "
                  f"median {qc.cm(part['accuracy_m']['median'])}, p95 {qc.cm(part['accuracy_m']['p95'])}. "
                  f"Completeness: median {qc.cm(part['completeness_m']['median'])}, "
                  f"p95 {qc.cm(part['completeness_m']['p95'])}.", '',
                  '| Threshold | Precision | Recall | F-score |', '|---|---|---|---|']
        for row in part['at'].values():
            lines.append(f"| {qc.cm(row['tau_m'])} | {qc.pct(row['precision'])} | "
                         f"{qc.pct(row['recall'])} | {qc.pct(row['fscore'])} |")
        lines.append('')
        if key == 'against_points':
            lines += [f"Surface no point lies within {qc.cm(part['support_tau_m'])} of (made up): "
                      f"{qc.fmt(part['unsupported_area_m2'], ' m²', 1, 2)} "
                      f"({qc.pct(part['unsupported_area_ratio'])}).", '']
    if report.get('warnings'):
        lines += ['## Warnings', ''] + [f'- {w}' for w in report['warnings']] + ['']
    return '\n'.join(lines)
