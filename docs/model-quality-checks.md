# Checking Meshes and BIM Models

A map becomes other things: a surface mesh (`tools/colored_map/mesh_export.py`), a building model
as IFC (the browser app's **Drawings** tab, or `tools/colored_map/bim_export.py`). The pip package
checks both, on their own, against the map they were made from, and against a reference, and
writes the result as JSON and Markdown. A profile turns the report into a gate (exit status 1),
for a pull request or a delivery.

```bash
pip install ./core
python -m lidarslam check-mesh mesh.ply --points map.pcd [--reference truth.ply] \
    --out mesh_check.json --markdown mesh_check.md [--profile profile.json]
python -m lidarslam check-bim walls.ifc --points pointcloud_map/ [--reference design.ifc] \
    --out bim_check.json --markdown bim_check.md [--profile profile.json]
```

`--points` reads a PCD (ascii, binary or binary_compressed; a directory of PCD tiles, as
Autoware's `pointcloud_map/`, is read whole), the vertices of a PLY, XYZ/TXT/CSV text or a
`.npy` array. The model, the points and the reference are taken to be in the same frame;
`--points-transform` and `--reference-transform` (a 4 × 4 matrix, 16 numbers row by row, or JSON
`{"T": [[...], ...]}`) bring one into the model's. `--voxel 0.02` thins a large map first.

Neither needs IfcOpenShell or Open3D: the IFC is read by `lidarslam.ifc_read`, the Python twin of
the browser app's `docs/demo/ifc_read.js` (the tests compare the two on the same files), and the
geometry is numpy and scipy.

## A mesh

| Part | What it says |
|---|---|
| `mesh` | Vertices and triangles; degenerate, duplicate and sliver triangles; unused vertices; boundary edges, the loops they make (holes) and their length; non-manifold edges; edges whose two triangles face opposite ways; connected pieces (and how many are small); closed (watertight) or not; area; volume when closed. |
| `against_points` | Accuracy: points spread over the surface (every `--spacing`, 2 cm), each one's distance to the nearest map point. Completeness: each map point's distance to the surface (exact, to the nearest triangle). Precision, recall and F-score at each of `--taus` (2, 5 and 10 cm). The surface no point lies within `--support` (10 cm) of: what a reconstruction made up where nothing was measured (Screened Poisson fills holes and closes rooms). |
| `against_reference` | The same precision, recall and F-score with a reference mesh or point cloud as the truth (the Tanks and Temples measure), and the Chamfer distance. |

## A building model (IFC)

| Part | What it says |
|---|---|
| `model` | Elements by type, storeys and their elevations, spaces with their floor area and height, geometry the reader does not handle; GlobalIds malformed or used twice; elements in no storey; openings voiding nothing, openings without a door or window, doors and windows in no opening; bodies that are not closed (an edge some solid leaves open; an element made of several solids touching along edges, such as a window's frame and pane, is closed); clashes: elements whose bodies share at least `--clash` (5 %) of the smaller one's volume (a door or window in its own wall's opening does not count; walls meeting at a corner share about 1 % and are counted as joins; a closed body counts by its shape, an open one by its convex hull); overlapping spaces. |
| `against_points` | Each map point's distance to the nearest element (as the browser app's design check): the share within `--reach` (0.5 m; the rest is clutter, or a part the model misses), the share of those within `--tolerance` (5 cm), median, p95 and RMSE. Per element: its points' distances, its **coverage**, the share of its largest faces with a point within `--support` (5 cm: is it where the map has it), and its **presence**, the same within `--presence` (20 cm: is it there at all). A wall's is that of its better side. An element whose presence is under 10 % was not measured (made up, or a door that stood open); one present but with a coverage under 10 % is there but drawn off the map (`misplaced_elements`), as in an as-built model a few centimetres off. |
| `against_reference` | The ISPRS indoor modelling benchmark's wall measures: how far our walls' axes lie from the reference walls' bodies (sampled every 10 cm; within 10 and 20 cm), how much of the reference walls' axes ours cover (within half its thickness plus 20 cm), walls found and missed (half of the axis), storey elevations, spaces and their area, and the surfaces' precision, recall and F-score at 5, 10 and 20 cm. |

On the browser app's own L-shaped test building measured badly (one wall missing, one 15 cm in,
one written twice, a door on no wall) the check finds each fault on its own: the doubled wall as a
clash covering all of it, the door as a door in no opening and with no point near it, the shifted
wall with a 7 cm median and 38 % coverage, the missing wall as a reference wall not found
(recall 6/7). These are the cases of `core/test/test_python_model_check.py`.

## Gates

A profile holds the report to rules: a dotted key into the report and its `exact`, `min` or
`max`, the format `scripts/evaluate_bim_regression_gate.py` reads (whose cases can be these
reports). The rules sit at the top (`"rules"`) or in named cases (`"cases": {"NAME": {"rules":
...}}`, chosen with `--case`). For example:

```json
{
  "name": "office-scan-v1",
  "rules": {
    "model.clashes": {"exact": 0},
    "model.duplicate_guids": {"exact": 0},
    "against_points.within_tolerance_ratio": {"min": 0.8},
    "against_points.unsupported_walls": {"max": 0},
    "against_reference.walls.recall": {"min": 0.9}
  }
}
```

Each broken rule is listed in the report (`gate.violations`) and at the top of the Markdown.

## Limits

- The reader reads the geometry the browser app reads (extrusions of polylines, rectangles and
  circles, faceted breps, face sets, mapped items, half-space cuts); swept disks, NURBS and
  other booleans are listed under `geometry_not_read`.
- Openings are not cut out of their walls' bodies, so a wall's surface includes its doors.
- An element whose body is not closed is measured by its convex hull in the clash check: an open
  L-shaped slab overlaps more than it does. A closed body's volume does not depend on how its
  triangles wind, but an element made of solids that overlap one another (a stair's steps on its
  flight, a door's leaf in its frame) has no single volume: the clash check counts as inside it
  what an odd number of its solids hold.
- `against_points` takes minutes for millions of points against a large model (13 min for 5.1 M
  points against 368 k triangles); thin the points to 2 to 5 cm first.
- The mesh check does not look for self-intersecting triangles.
- Nothing is aligned: a model and points in different frames show as a warning (few points near
  the model), not as an error. Align on the walls, not on all points: floor and ceiling points
  dominate a fit to all of them and leave the walls turned (see the
  [CRAS evidence](evidence/bim-check-cras-2026-12-17.md)).
- An as-built model is often drawn a few centimetres off its walls: read `misplaced_elements` and
  the walls' coverage as how far off it is, and gate on `unsupported_walls` (presence).
