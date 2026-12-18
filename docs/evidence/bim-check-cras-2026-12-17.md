# BIM check on a real building (CRAS) — 2026-12-17

## Scope

`python -m lidarslam check-bim` was run on a real building, the
[CRAS dataset](https://zenodo.org/records/7948116) (University of Porto, CC BY 4.0; described in
[*Data* 8(6), 101](https://www.mdpi.com/2306-5729/8/6/101)): a laser scan of a laboratory floor,
584,701,977 points labelled ceiling, floor, wall, door, window and furniture, with the as-built
Revit model of the same floor as IFC2X3 (202 elements, 1,328,372 entities). Three things were
checked:

1. the as-built model on its own;
2. the as-built model against the scan;
3. models that `tools/colored_map/bim_export.py` made from the scan, against the as-built model,
   before and after fixing what the check found in them.

No dataset file is in the repository. The checks found and fixed four faults in the checker
(below); the numbers are those after the fixes.

## Preparing the data

- The scan (`CRASLAB_annotated.asc`, 26.7 GB) was thinned to one point per 2 cm voxel:
  5,143,452 points.
- The scan and the model are in different frames. A fit to all points is dominated by the floor
  and ceiling and leaves the walls turned (yaw off by 0.73°, a 40 cm gradient along the walls).
  The final alignment fits the wall points point-to-plane, then walls, floor and ceiling together:
  yaw 0.907°, tilt 0.029°, translation (−9.817, −0.425, 1.258) m, as the `--points-transform`

  ```text
   0.99987461 -0.01583140  0.00036457 -9.81734529
   0.01583127  0.99987461  0.00036126 -0.42481329
  -0.00037025 -0.00035544  0.99999987  1.25757736
   0           0           0           1
  ```

- Labelled points against the model after it, median distance: ceiling 0.5 cm, floor 0.5 cm,
  wall 1.3 cm (78 % within 5 cm, 94 % within 10 cm), door 1.5 cm, window 2.4 cm.

## 1. The model on its own

```bash
python -m lidarslam check-bim craslabbim.ifc --out model.json --markdown model.md
```

| | |
|---|---|
| Elements | 202 (wall 61, window 44, furnishing 66, column 10, covering 7, door 6, slab 5, stair 2, proxy 1) |
| Storeys | Terreno (0.00 m), TÉRREO (0.10 m) |
| Openings without filling | 4 |
| Elements in no storey | 3 |
| Bodies not closed | 30, all windows of one family (an open strip of about 0.13 m² each) |
| Clashes (≥ 5 % of the smaller) | 10, and 26 joins under 5 % |
| Geometry not read | 43 `IfcTrimmedCurve` |

The clashes are real modelling faults: a table placed twice (95.6 %), a floor finish modelled
through two structural slabs (25–26 %) and under four walls (7.5 %), a wall through a table
(10.4 %) and two walls through a stair landing (6.9 %, 5.4 %). Run time 3 to 4 min.

## 2. The model against the scan

```bash
python -m lidarslam check-bim craslabbim.ifc --points cras_2cm.npy \
  --points-transform points_to_ifc.txt --out points.json --markdown points.md
```

| | |
|---|---|
| Points within 0.5 m of the model | 95.4 % |
| Of those within 5 cm | 65.2 % |
| Distance median / p95 / RMSE | 1.4 cm / 33.0 cm / 12.8 cm |
| Walls: coverage within 5 cm (mean) | 39.8 % |
| Elements no point supports (presence within 20 cm under 10 %) | 5 (walls: 0) |
| Elements there but off the map (coverage under 10 %) | 42 |

The walls' coverage against the radius it is measured within:

| Within | Mean coverage of the 61 walls | Walls under 10 % |
|---|---|---|
| 5 cm | 40 % | 20 |
| 10 cm | 58 % | 9 |
| 20 cm | 74 % | 0 |

Every wall is there, and the as-built model draws many of them 5 to 20 cm off the scanned wall.
A single 5 cm radius called 20 real walls unsupported. The five elements still unsupported have
no surface a scanner sees: three columns inside walls, a floor finish under another floor, and
a stair run. Run time 13 to 15 min (5.1 M points against 368 k triangles).

## 3. Models made from the scan, against the as-built model

```bash
python tools/colored_map/bim_export.py cras_ifcframe_2cm.ply indoor.ifc --indoor --max-planes 20 --corner-snap 0.5
python -m lidarslam check-bim indoor.ifc --reference craslabbim.ifc
```

| `bim_export.py` options | Elements | Clashes | Walls (ours / ref.) | Wall P / R / F | Wall distance median | Surface F at 5 / 10 / 20 cm |
|---|---|---|---|---|---|---|
| `--indoor --max-planes 20 --corner-snap 0.5` | 31 | 154 | 20 / 61 | 65 / 66 / 65 % | 14.7 cm | 20 / 47 / 69 % |
| `+ --building`, 60 planes | 32 | 160 | 21 / 61 | 62 / 67 / 64 % | 16.1 cm | 20 / 47 / 69 % |
| `+ --thin-voxel 0.05 --threshold 0.05` | 90 | 844 | 60 / 61 | 33 / 59 / 43 % | 27.3 cm | 27 / 64 / 77 % |

Each run took 11 to 32 s. The models' own faults explain the scores:

- the walls are 0.5 to 6.2 m thick (median about 1 m; the as-built walls are 10 to 40 cm), so
  walls lie wholly inside other walls (Wall 7 inside Walls 18 and 21) and a door inside a wall;
- besides the floor, four slabs span the whole floor plan (24 × 17.6 m) at heights from 0.1 to
  3.1 m, tilted up to 5°, and the ceiling is a single 7 m strip;
- no rooms were found.

More planes find all the walls but not their thickness.

### After the fix to `bim_export.py`

The walls were RANSAC slices through furniture, leaning 7 to 20° (the wall pass allowed 20°) and
filling a quarter to two fifths of their rectangle. Regularization stood them upright on the
Manhattan grid, and their inliers' spread became the wall's thickness. The slabs were desk tops
and slices leaning up to 5° (the slab pass allowed 32°). `--indoor` now:

- hypothesizes only level slabs and plumb walls (`--max-tilt 5`): a slab through one point, a
  wall through two neighbouring points; free triples almost never give a normal within 5°;
- drops a patch that fills less than 40 % of its rectangle in 0.25 m cells (`--min-fill 0.4`):
  real walls filled 46 to 76 %, slices 20 to 42 %; the floor 74 % and the ceiling 88 %, desk
  slices 24 to 35 %;
- leaves a wall more than 15° off the grid unsnapped (a real 22° wall had become 2.65 m thick).

| `bim_export.py` options | Elements | Clashes | Walls (ours / ref.) | Wall P / R / F | Wall distance median | Surface F at 5 / 10 / 20 cm |
|---|---|---|---|---|---|---|
| before: `--indoor --max-planes 20 --corner-snap 0.5` | 31 | 154 | 20 / 61 | 65 / 66 / 65 % | 14.7 cm | 20 / 47 / 69 % |
| after: the same | 43 | 22 | 20 / 61 | 65 / 53 / 58 % | 4.9 cm | 15 / 50 / 84 % |
| after: 60 planes | 48 | 29 | 25 / 61 | 56 / 57 / 57 % | 6.8 cm | 16 / 50 / 84 % |
| and the scanned faces on the solids (`--faces`) | 43 | 12 | 20 / 61 | 75 / 66 / 70 % | 3.1 cm | 55 / 65 / 84 % |

The walls are now 0.21 to 0.52 m thick, the slabs are the floor and two ceiling heights, and
10 doors, 10 windows and 4 rooms are found (before: 3, 2, 0). Against the scan no element is
unsupported.

Each solid was then still centred on its scanned face, so the scan lay half a wall (10 to 15 cm)
inside it: points median 10 cm from the model, surface F at 5 cm 15 %. `--faces` (on in
`--indoor`) puts the scanned surface on a face of the solid: extruded 15 cm away from the room
(the side with twice the points 0.3 to 1.5 m off it), or, for two parallel faces 6 to 60 cm
apart with almost no point between them, each to their middle; a wall with points on both sides
(both faces in one RANSAC band) stays centred. On CRAS 12 walls and the 3 slabs got a side, 2
walls paired, 8 stayed centred. Against the scan: points median 10.0 → 2.4 cm, within 5 cm
17.7 → 61.2 %, wall coverage 24 → 46 %. A thickness from the inliers' spread instead of 15 cm
lost 5 points of F at 20 cm.

What is left:

- a wall's second stretch on the same plane, beyond a gap, comes back as a second wall inside
  the first (one clash at 99.7 %); walls overlap at T junctions (up to 40 %);
- walls under about 6 m² (600 points at 10 cm) are not found: 20 to 25 of the 61.

These are not verified on the HILTI maps the regression profile names (`exp01`, `exp07`), which
were not available here; `--max-tilt 0 --min-fill 0 --no-faces` turns the new steps off.

## Faults the run found in the checker, and fixed

| Fault | Seen as | Fix |
|---|---|---|
| The clash grid took 55 M points × hull faces | out of memory | bounded grid, thin axes get one cell |
| Clashes measured on convex hulls | 5 of 13 clashes false (an L slab's corner) | closed bodies decide what is inside |
| "Closed" needed every edge on two triangles | 100 of 202 bodies not closed (solids touching along an edge) | an even count per edge is closed |
| Coverage at 5 cm read as existence | 20 real walls unsupported | presence within 20 cm decides; coverage is accuracy |
| An element with no `ObjectPlacement` dropped (also in the browser app's reader) | a `bim_export.py` model read as 0 elements | no placement is the world frame |
| A closed body's volume taken from its triangles' winding | clash shares over 600 % (a model from `bim_export.py`) | a body not wound consistently is wound patch by patch, each patch turned out by the inside test |

## Thresholds

- Gate on `against_points.unsupported_walls` (presence within 20 cm): it reads 0 on this
  as-built model, as it should.
- Read `walls.coverage_mean` and `misplaced_elements` as how far off the model is drawn, not as a
  pass/fail: 40 % at 5 cm is a usual as-built model.
- A clash share is at most about 100 % (the overlap is counted on a grid); many clashes between
  walls of a model made from points mean walls too thick.

## Data that was not used

- [DeKH](https://huggingface.co/datasets/RPTU-FGMB/DeKH) (RPTU, CC BY-NC-SA) needs access granted
  on Hugging Face.
- The [ISPRS indoor modelling benchmark](https://www.isprs.org/resources/datasets/benchmarks/)
  (listed among the ISPRS benchmarks) has no direct download.
