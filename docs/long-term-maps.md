# Keep One Map Over Time

A long-term map store keeps the mapping sessions of one place. Each new session finds itself in
the stored map without an initial pose, is added to it, and can remove what has gone. The store
exports one Autoware map bundle (`pointcloud_map/`, `map_projector_info.yaml`) from all its
sessions. It runs without ROS 2 (`pip install lidarslam`).

The store is experimental. The results below are from NCLT (one campus, 20 sessions over
fourteen months); the [long-term mapping plan](roadmap/long-term-mapping-2026-11.md) has every
check and its preregistered rule.

## Start a store

The first session creates the store:

```bash
python -m lidarslam live first.bag --out run1 --store STORE \
  --odometry-params ODOMETRY.yaml --backend-params BACKEND.yaml
```

`live` plays the log as a live session and adds the session to `STORE` when it finishes.

## Add a session

```bash
python -m lidarslam live later.bag --out run2 --store STORE \
  --odometry-params ODOMETRY.yaml --backend-params BACKEND.yaml \
  --relocalize-anywhere --detect-changes
```

- `--relocalize-anywhere` searches the whole store for where the session is, for as long as it
  runs, so the session can start anywhere. `--start-near-first-submap` (search within 5 m of the
  first stored submap) and `--initial-pose` are the alternatives when the start is known.
- `--detect-changes` traces the session's scans through the stored map and removes old points
  it sees through. `--refine-visibility` also holds back new points seen only briefly and is the
  recommended change mode ([Review Map Updates](map-review.md)).

A session that never anchors is still written, in its own frame, but the export of a store needs
one common frame.

## Heights are fitted to the store

Odometry drifts in height, and an anchor transform fitted at the start can leave a session tilted
or offset by a metre or more further on. Before an anchored session is committed, `live`
compares its heights with the stored sessions in two ways: its submap positions where the paths
overlap (within 1.5 m), and the ground each submap saw with the stored ground under it (the
lowest points of each 1 m column, against the stored ground point, taken the same way, nearest
in height within 0.3 m across; a submap needs 50 of them). The ground comparison also works
where the session drives other streets than the store but sees the same ground. Then, by
default, it:

1. fits a roll, pitch and height offset to the session (`--no-tilt-correction` turns it off);
2. fits a height offset along the session, every 30 submaps (`--no-height-profile` turns it off);
3. refuses the session if the remaining height difference is above 1.5 m at the 95th
   percentile (`--max-height-drift M`; `0` turns the check off). A refused session stays
   uncommitted.

Each step needs at least 20 compared submaps, so a session that shares little with the store is
added at its anchor transform, unchecked. The change evidence is traced where the session is
finally placed, after these corrections.

Comparing paths alone, six NCLT update sessions (the pairs in "Should this session update the
map?") overlapped the stored path in 0-2 submaps and went in uncorrected, one 3.35 m off. With
the ground, 153-468 submaps of each were compared and all six were corrected. Their height
error against the dataset's ground truth (90th percentile) went from 3.93 to 0.66 m, 2.52 to
0.87 m, 2.39 to 0.77 m, 1.86 to 1.01 m and 0.72 to 0.46 m; 0.64 m stayed 0.68 m. The error
includes that of the base session against the ground truth (0.5-0.9 m).

The stored side of the ground comparison is the stored ground, not every stored point: against
every point, ground a session put metres off found walls and trees at its height and looked
level. On the 20-session NCLT chain below, that fitted 2012-03-31 to the wrong tilt (roll
-0.25°, pitch 1.0°, against 1.0° and 1.75° comparing paths alone) and let it in 6.2 m off at
the 90th percentile; the 2012-11-16 → 11-17 pair stayed 4.0 m off.

On NCLT, the corrections brought the height consistency of the 20-session store to 0.11 m (the
median over sessions of the 95th percentile of the height difference of their paths) comparing
paths alone, and 0.13 m with the ground. The ground pulls the paths a little apart and the
sessions closer to the truth: rebuilt with the same 19 updates, the store's height error against
the ground truth (median over sessions of the 90th percentile) went from 0.86 to 0.78 m, its
worst session from 2.10 to 1.98 m, and the share of 20 m cells whose ground is more than 0.3 m
off the other sessions' from 3.8% to 2.8%. All 19 updates were committed either way. On
sessions the chain had not used, the paths-only corrections cut the median from 0.21 m (tilt
only) to 0.11 m. Tracing the change evidence
after the corrections cut the removed voxels that a later session still sees from 22% to 17%.

## Several robots

Robots can update one store at the same time: every change of `store.json` holds a lock
(`store.lock`) and reads the list again first, so no commit is lost. Each robot localizes in,
fits its heights to and traces its changes through the sessions committed when it started, not
those of the robots running beside it; a session committed meanwhile is recorded in its entry
as `concurrent_with`. On NCLT, three robots added at once matched, within 0.002 m of height
consistency, the same three added one after another. The lock is a POSIX `flock` on the store
directory, so the robots must share one file system (not a network share without locking).

Robots on their own computers share a store through a map server:

![Three robots sharing a store through the map server](assets/images/long_term_map_server_robots.gif)

```bash
python -m lidarslam serve STORE --host 0.0.0.0 --port 8770      # on the server

python -m lidarslam live robot.bag --out run --store MIRROR \
  --map-server http://SERVER:8770 \
  --odometry-params ODOMETRY.yaml --backend-params BACKEND.yaml \
  --relocalize-anywhere --detect-changes                          # on each robot
```

Each robot pulls the committed sessions it lacks into its mirror, maps the session against
them, and pushes it back; the server commits it (with `concurrent_with`) and rebuilds the
bundle. `GET /map/cells?x=&y=&r=` lists the bundle's 20 m cells around a position and
`GET /map/pointcloud_map/<cell>.pcd` fetches one. The server has no authentication: serve it on
a trusted network. On NCLT, three robots through the server committed sessions byte-identical to
the same three sharing a store directory.

## Measure how far surfaces moved (experimental)

![What moved in fourteen months on NCLT](assets/images/long_term_displacement_nclt.gif)

([MP4](assets/images/long_term_displacement_nclt.mp4), 1120x630)

```bash
python -m lidarslam store displacement STORE --from 0003 --to 0017 --out displacement
```

Measures how far the surfaces of one session moved by another, along the surface normal (M3C2),
after re-aligning the later session tile by tile (ICP). It writes `displacement.pcd` (each core
point with its displacement, level of detection and whether it is significant),
`summary.json`, and `cells.csv` (fill and cut volumes per 5 m cell, from upward-facing
surfaces). Foliage is left out.

Read `median_lod_m` in `summary.json` first: a displacement is significant only above its level
of detection, which depends on how well the two sessions were mapped. On NCLT it was 0.05-0.12 m
for most pairs of sessions and about 0.23 m with a session that had drifted; moved patches were
recovered to within 0.03 m in most cases. A movement that covers a whole 30 m tile is taken as
misalignment and removed.

The volumes count significant displacements only (small holes in a surface are filled from
their neighbours). On NCLT, ground raised or lowered by four to nine times the run's level of
detection came out 5-16% short of its true volume; by one to three times it, 18-49% short. Read
them for changes several times the level of detection, as a lower bound for smaller ones.

## Inspect, export, undo

```bash
python -m lidarslam store info STORE         # the committed sessions
python -m lidarslam store export STORE       # the Autoware bundle in STORE/export
python -m lidarslam store export STORE --before ID --out DIR  # the map before session ID
python -m lidarslam store rollback STORE     # take the latest session off the map
```

Sessions are append-only; a rollback leaves the session's files in place. What a session changed
can be reviewed and edited, by a person or an agent, before it is used:
[Review Map Updates](map-review.md).

## Should this session update the map? (experimental)

```bash
python -m lidarslam store assess STORE --out assess    # the latest session; --session ID for another
```

Compares a committed session with the map as it was before it, per 20 m floor cell
(`--cell-m`), in the 0.15 m voxels of the change evidence: what the session saw again
(within 0.3 m of the old map), what it added, and what its change evidence removed. A new voxel
counts as added only where the earlier sessions saw free space: their stored scans, traced from
their submap origins, passed through it and did not hit it (the removal rule of the change
evidence, the other way round). New structure where the map never looked (another viewpoint, a
longer range) is reported as "not seen before" and does not count. Likewise a removed voxel
does not count where the session saw a surface within 0.3 m of it ("shifted": the same wall or
ground a little off). Each cell is `keep`, `update` (at least 10% of what the session saw there
was added, or at least 10% of the old map there was removed, and at least 50 voxels),
`new_area` (the map had almost nothing there), `height_off` (the session's ground lies more
than 0.3 m above or below the map's there), `horizontal_off` (the session's structure, its points
more than 0.3 m above the ground, lies more than 0.5 m off the map's across: the shift a
translation-only NDT from where the session was placed finds onto the map's structure, as
normal distributions in 2 m and then 1 m cubes; a cell where the shift fits fewer than half its
points onto the map's surfaces, or fewer than as placed, is not judged across) or
`unseen` (the session saw too little of it to judge). The session gets one recommendation:

| Recommendation | When | Next |
| --- | --- | --- |
| `keep` | No new area, and fewer than 5% of the cells it saw changed | The map is current; `store rollback` keeps the map version unchanged |
| `update` | At least 5% of the cells changed, or some are new | Review them (`store candidates`, `store review-pack`), export, check the map for localization again |
| `remap` | More than half of the cells the session saw changed | Map the place again as a new store |
| `inspect` | Fewer than a quarter of the overlapping cells confirm half of what the session saw, and either fewer than 80% confirm 80% of what it saw where the map looked or, over those cells, the map confirms less than 90% of it; or a quarter or more of the cells with ground in both are `height_off`, or 30% or more of those with structure in both are off across by more than 1 m | The session does not fit the map (anchor, height fit, drift): roll it back and look at it |

`assess` writes `report.md` (the recommendation and the cells to update), `summary.json` and
`cells.csv` to `--out`. Without change evidence (a session added without `--detect-changes`)
removals are not assessed and the report says so.

On NCLT (each update session starts from the dataset's ground truth, then `live
--detect-changes --refine-visibility --assess-update`), and on the same stores with the update
moved by 1 m and 3°. "Paths only" is `live` comparing heights where the paths overlap, as before
the ground comparison; the height error is the update's against the ground truth (90th
percentile) and across (median, with the ground), which `assess` does not see:

| Pair | Apart | Paths only: recommendation | Cells `update` / `height_off` / `horizontal_off` / new | Height error | With the ground: recommendation | Cells `update` / `height_off` / `horizontal_off` / new | Height error | Error across | Moved by 1 m, 3° / raised 1 m, 1° |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 2012-11-16 → 11-17 | 1 day | `inspect` (height) | 0 / 15 / 10 / 15 | 3.9 m | `update` | 3 / 9 / 12 / 14 | 0.7 m | 0.55 m | `inspect` / `inspect` |
| 2012-11-04 → 11-16 | 12 days | `inspect` (across) | 4 / 9 / 16 / 9 | 0.6 m | `inspect` (across) | 0 / 3 / 30 / 9 | 0.7 m | 1.62 m | `inspect` / `inspect` |
| 2012-05-11 → 05-26 | 15 days | `inspect` (height) | 3 / 33 / 0 / 1 | 2.4 m | `update` | 4 / 7 / 0 / 1 | 0.8 m | 0.59 m | `inspect` / `inspect` |
| 2012-02-18 → 06-15 | 4 months | `inspect` (height) | 3 / 52 / 0 / 5 | 2.5 m | `update` | 4 / 7 / 4 / 5 | 0.9 m | 0.28 m | `inspect` / `inspect` |
| 2012-01-15 → 06-15 | 5 months | `update` (new area only) | 0 / 1 / 2 / 24 | 0.7 m | `update` | 0 / 1 / 2 / 24 | 0.5 m | 0.29 m | `inspect` / `inspect` |
| 2012-01-15 → 11-16 | 10 months | `inspect` (height) | 1 / 20 / 7 / 22 | 1.9 m | `inspect` (across) | 5 / 0 / 13 / 22 | 1.0 m | 1.13 m | `inspect` / `inspect` |

(The stores were moved after the session was committed: in the plane by 1 m and 3° about the
middle of its path, or raised by 1 m and tilted by 1°. Moved in the plane, the paths-only
stores were `inspect` too. The paths-only cells were counted with the earlier check across, a
nearest-point ICP.)

What this shows:

- **Most of what looked like change was height drift.** Comparing paths alone, the live height
  check did not run on these sessions (0-2 submaps of path overlap); 2012-02-18 → 06-15 went
  in 3.35 m off at the one it compared. Comparing the ground too, it corrected all six (see
  "Heights are fitted to the store"). Where the session is off in height, its change evidence
  removes the old ground and walls as seen through (the 15-day pair: 23% of the removed points
  had a new point within 0.15 m). `assess` compares the ground of every cell the two sessions
  share and called the four sessions with large height errors `inspect`; the two with small
  ones passed. After the ground correction none is off in height; the two that stay `inspect`
  are off across (next point).
- **Drift across is caught where most of the session still lands near the map.** In dense
  surroundings a session a metre off across keeps most of what it saw within 0.3 m of some
  surface of the map, so the fits pass it: the 12-day and 10-month pairs, 1.6 and 1.1 m off the
  ground truth across at the median, were `update` until `assess` also asked where the session's
  structure settles on the map's (a translation-only NDT per cell from where the session was
  placed, as a localizer would). They are off by more than 1 m in 58% and 34% of their cells
  with structure, the other four in 0-11%; the twelve moved sessions in 83-97%.
- **Where several sessions thickened the map, only distributions find the offset.** The check
  across was first a nearest-point ICP. On the 20-session store it found a fifth of the offset
  the ground truth gives cell by cell (2012-03-31: 0.2 m at the median against 0.8 m): with the
  stored walls 0.3-0.5 m thick from the sessions' disagreement, the session's points lie inside
  them and every nearest point is near. Aligned to the walls' normal distributions instead, the
  offsets follow the ground truth (slope 0.86, correlation 0.87-0.93 over the six pairs and 14
  sessions of the chain). Being true, they show that most sessions of the chain are more than
  0.5 m off the ones before in a third to a half of their cells (ground truth alike), so a cell
  is `horizontal_off` from half a metre (its changes there are the offset) but a session is
  `inspect` only when 30% of its cells are more than a metre off.
- **A misplaced session is caught.** All twelve moved sessions are `inspect`, those raised for
  their ground (a quarter to a half of the cells `height_off`). Moved in the plane, 9-19% of the
  cells where the session overlaps the map confirm half of what it saw, against 53-76% placed.
  Counting what the session saw anywhere alone called the winter-to-summer pair `inspect` for
  the leaves, so `assess` also asks where the map looked: over those cells the map confirms
  73-87% of what the moved sessions saw there, against 92-99% placed. Counting the cells with
  80% of it confirmed instead let three moved sessions through once their heights were fitted
  to the ground (72-89% of their cells, against 90-100% placed).
- **New viewpoints are not changes.** Comparing the maps alone (every new voxel away from the
  old map counted as added) called the one-day pair `remap`, with more additions than the
  ten-month pair. The same happened with the maps placed from ground truth, and at every voxel
  size and match distance tried (0.15-0.5 m, 0.3-2 m). With the visibility check 4% of those
  voxels count as added (9,013 of 204,329 one day apart).
- **How much changed is not checked.** NCLT has no labels of what changed. Treat the cells
  `update` lists as where to look. `keep` needs a session that changes fewer than 5% of the
  cells it sees and covers no new area; no pair here did.

`live` can do this at the end of a session. With `--assess-update` it writes the same report to
`OUT/update_assessment/` and the recommendation to its summary (`store_update`). With
`--rollback-unless-update` it also takes the session off the map again when the recommendation
is `keep` (the map version stays as it was) or `inspect` (the session does not fit). A `remap`
stays on the map for you to decide. The rollback is skipped when another robot committed a
session in the meantime, and a session taken off is not pushed to a map server.

```bash
python -m lidarslam live later.bag --out run2 --store STORE \
  --odometry-params ODOMETRY.yaml --backend-params BACKEND.yaml \
  --relocalize-anywhere --detect-changes --rollback-unless-update
```

## Is the update fit to localize on? (experimental)

After an `update`, check it with the localizer before using the map. Once a session is anchored
and committed, `live` writes `trajectory_committed.tum`: every live pose in the store frame as
the session went into the map (moved with the backend's optimized keyframes and the store's
height fits). `check_map_update.py` in lidar_localization_ros2 (its docs/map_check.md, "Check a map store
update") takes that run and the store, exports the map before the session (`store export --before`),
aligns the session's scans along that trajectory to the map before it and to the map with it
with the localizer's own registration, and says `adopt`, `review` or `reject`. With `--live` it
runs `live --assess-update` itself, so adding a session and checking it is one command, and
without `--out` it keeps its checks in the store (`localization_checks/`, which the store
ignores) to judge each session against how far the earlier ones were off.

The map before the session is the one that tells whether the session sits where it should: the
map with it holds its own scans along its own trajectory wherever it was placed. On six NCLT pairs
(lidar_localization_ros2's map_check.md has the table), the two updates that were more than a
metre off the ground truth horizontally (1.6 m and 1.1 m at the median) were off the map before
them at 54% and 35% of the places where it held their scans (`reject` and `review`), against
0-27% for the other four. `store assess` called all six `update` before it checked the offset
across, and calls those two `inspect` since. The same sessions moved by 1 m and 3° were off at
97-100%.

On the 20-session NCLT chain (with the ground), `store assess` called 5 of the 19 sessions
`update`, 13 `keep` and only 2012-03-31 `inspect`: still its worst in height (0.51 m at the 90th
percentile against the sessions before it), it was off in height in 29 of its 74 overlapping
cells. Across, it is off by more than a metre in 65% of the cells with structure, `inspect` on
its own too (with the nearest-point ICP it was 22%, under the threshold); the next sessions are
at 27% (2012-03-25) and at most 16%. The update check rejected it on its own too: off the map before it at 69% of the
places. It rejected no other session, and adopted none: a lifelong store's sessions disagree
among themselves by 0.3-0.5 m against the ground truth, about the check's 0.5 m offset, so the
other updates were off the map before them at 11-36% of the places and came out `review`.

## Limits

- **The offset across rests on structure.** A cell with fewer than 200 structure points (open
  ground, a car park) is not checked across, and a long plain wall pins the shift only across
  itself. The NDT starts where the session was placed and reaches a few metres through the 2 m
  cubes and their neighbours (on NCLT up to 4 m, as the ground truth): a session placed further
  off is caught by the fits instead (all six moved by 1 m and 3° fail them). The 1 m and 30% are
  set on NCLT: 2012-03-25 (27%) is close to them.

- **The update check traces submaps, not scans.** Each earlier submap is traced from its
  origin, so a point the submap took from elsewhere in it can mark space free that was not; the
  removal rule (several separated views, almost no hit) keeps this rare, but the added counts
  are approximate.

- **The change evidence makes mistakes.** On NCLT, 17-19% of the removals a later session
  decided were kept by it. Most are removals decided closest to the rule, and some are real
  changes: an older session still sees what a newer one removed.
- **A brief overlap is neither corrected nor checked.** Below 20 compared submaps the height
  fits and the height check do not run. NCLT 2012-04-29 (14 submaps) needed no correction, but
  a session that drifts in a brief overlap goes in as it is.
- **Map-quality metrics do not show the corrections.** The corrected store's entropy is slightly
  lower and more of it is planar, but its plane patches are thicker on average, so the
  preregistered comparison was mixed.
- **A brief visit may not anchor.** `--relocalize-anywhere` anchors once two searches agree on
  a verified place. A session that is in the store only for a short while may not give them:
  on NCLT, 2012-04-29, which is in a new store for a few seconds and then for its last 20 s,
  did not anchor in real time, and 2012-02-12 anchored only at the end of its first 17 s visit.
  The search itself is fast enough at the shipped Scan Context gate (the median search takes
  0.05-2.3 s per session in real time).
- **A second site.** On Oxford Spires (handheld), with stacked levels kept apart, the six Christ
  Church sessions went into one store with a height consistency of 0.11-0.16 m each; at the
  Bodleian Library the second session overlapped the first too little to be corrected and is
  0.4 m off in height ([the checks](roadmap/long-term-mapping-2026-11.md)).
- **Stacked levels.** Where the store has passed both under and over a place, the height check
  and fits compare with the nearest stored level (heights more than 2 m apart), so a session that
  drifts by about a floor height onto another level would be taken as on it. Comparing with the
  median of both levels had refused a session on the upper one (Oxford Spires, Christ Church 03).
