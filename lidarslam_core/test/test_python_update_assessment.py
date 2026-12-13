"""Should a session update the stored map (lidarslam.update_assessment).

The decisions on synthetic store points (a scene of 20 m cells seen again, with a building
added, a wall removed, a new area, a misplaced session, a mostly changed place), then the whole
command on the two-session box-room store of test_python_map_edits, whose change evidence
removes part of the first session.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest

lidarslam = pytest.importorskip('lidarslam')
core = pytest.importorskip('lidarslam._core')

from lidarslam import update_assessment as ua  # noqa: E402
from lidarslam.map_edits import KEPT, REMOVED_BY_EVIDENCE, VOXEL_M  # noqa: E402

CELL_VOXELS = int(round(20.0 / VOXEL_M))  # 133 voxels across a 20 m cell


def wall(cell_x: int, cell_y: int = 0, rows: int = 20, offset: int = 10) -> np.ndarray:
    """A wall of voxels along x through cell (cell_x, cell_y), ``rows`` voxels high."""
    x = np.arange(CELL_VOXELS * cell_x + 1, CELL_VOXELS * (cell_x + 1) - 1)
    y = CELL_VOXELS * cell_y + offset
    return np.array([[i, y, z] for i in x for z in range(rows)], dtype=np.int64)


def points(*groups: tuple[np.ndarray, int, int]) -> dict[str, np.ndarray]:
    """Store points from (voxels, session, state) groups, one point per voxel."""
    voxel = np.concatenate([g[0] for g in groups])
    return {
        'voxel': voxel,
        'xyz': (voxel + .5) * VOXEL_M,
        'session': np.concatenate([np.full(len(g[0]), g[1]) for g in groups]),
        'state': np.concatenate([np.full(len(g[0]), g[2]) for g in groups]),
        'submap': np.zeros(len(voxel), dtype=np.int64),
    }


def scene(cells: int = 4) -> np.ndarray:
    return np.concatenate([wall(c) for c in range(cells)])


ENTRY = {'id': '0001', 'map_change_evidence': True}


def by_cell(summary):
    return {(c['cell_x'], c['cell_y']): c['decision'] for c in summary['all_cells']}


def test_a_session_that_sees_the_same_place_keeps_the_map():
    old = scene()
    before = points((old, 0, KEPT))
    # Seen again one voxel off: the same surfaces.
    after = points((old, 0, KEPT), (old + [0, 1, 0], 1, KEPT))
    summary = ua.assess_points(before, after, 1, ENTRY)
    assert summary['recommendation'] == 'keep'
    assert set(by_cell(summary).values()) == {'keep'}
    assert summary['voxels']['added'] == 0 and summary['voxels']['removed'] == 0


def test_a_new_building_and_a_removed_wall_are_updates_in_their_cells():
    old = scene()
    building = wall(1, offset=80)  # a parallel wall 10.5 m from the old one, cell 1
    gone = wall(2)
    before = points((old, 0, KEPT))
    after = points((np.concatenate([wall(0), wall(1), wall(3)]), 0, KEPT),
                   (gone, 0, REMOVED_BY_EVIDENCE),
                   (np.concatenate([wall(0), wall(1), building, wall(3)]), 1, KEPT))
    summary = ua.assess_points(before, after, 1, ENTRY)
    cells = by_cell(summary)
    assert cells == {(0, 0): 'keep', (1, 0): 'update', (2, 0): 'update', (3, 0): 'keep'}
    assert summary['recommendation'] == 'update'
    assert summary['voxels']['removed'] == len(gone)
    assert summary['voxels']['added'] == len(building)


def test_a_new_area_and_cells_the_session_did_not_see():
    old = scene()
    elsewhere = wall(0, cell_y=3)
    before = points((old, 0, KEPT))
    after = points((old, 0, KEPT), (np.concatenate([wall(0), elsewhere]), 1, KEPT))
    summary = ua.assess_points(before, after, 1, ENTRY)
    cells = by_cell(summary)
    assert cells[(0, 3)] == 'new_area'
    assert cells[(0, 0)] == 'keep'
    assert cells[(1, 0)] == cells[(2, 0)] == cells[(3, 0)] == 'unseen'
    assert summary['recommendation'] == 'update'


def test_a_session_that_does_not_fit_the_map_is_to_inspect():
    old = scene()
    before = points((old, 0, KEPT))
    after = points((old, 0, KEPT), (old + [0, 7, 0], 1, KEPT))  # 1.05 m off
    summary = ua.assess_points(before, after, 1, ENTRY)
    assert summary['recommendation'] == 'inspect'


def test_a_mostly_changed_place_is_to_map_again():
    old = scene(5)
    changed = (2, 3, 4)
    before = points((old, 0, KEPT))
    # Cells 2-4: the old walls are gone and new ones stand 10.5 m away; cells 0-1 as before.
    after = points((np.concatenate([wall(0), wall(1)]), 0, KEPT),
                   (np.concatenate([wall(c) for c in changed]), 0, REMOVED_BY_EVIDENCE),
                   (np.concatenate([wall(0), wall(1)] + [wall(c, offset=80) for c in changed]),
                    1, KEPT))
    summary = ua.assess_points(before, after, 1, ENTRY)
    cells = by_cell(summary)
    assert [cells[(c, 0)] for c in range(5)] == ['keep', 'keep', 'update', 'update', 'update']
    assert summary['recommendation'] == 'remap'


def test_without_change_evidence_removals_are_not_assessed():
    old = scene()
    before = points((old, 0, KEPT))
    after = points((old, 0, KEPT), (old, 1, KEPT))
    summary = ua.assess_points(before, after, 1, {'id': '0001'})
    assert summary['recommendation'] == 'keep'
    assert any('no change evidence' in note for note in summary['notes'])


def test_new_structure_where_the_map_never_looked_is_not_a_change():
    old = scene()
    before = points((old, 0, KEPT))
    # The session sees the old walls and, 10.5 m behind them, walls the map never saw.
    after = points((old, 0, KEPT),
                   (np.concatenate([old] + [wall(c, offset=80) for c in range(4)]), 1, KEPT))
    unseen = ua.assess_points(before, after, 1, ENTRY,
                              seen_free=lambda v: np.zeros(len(v), dtype=bool))
    assert unseen['recommendation'] == 'keep'
    assert unseen['voxels']['added'] == 0
    assert unseen['voxels']['unverified'] == 4 * len(wall(0))
    # Where the earlier sessions saw free space (here: cell 1 only), they are changes.
    in_cell_1 = ua.assess_points(
        before, after, 1, ENTRY,
        seen_free=lambda v: (v[:, 0] * VOXEL_M >= 20) & (v[:, 0] * VOXEL_M < 40))
    assert by_cell(in_cell_1) == {(0, 0): 'keep', (1, 0): 'update', (2, 0): 'keep',
                                  (3, 0): 'keep'}
    assert in_cell_1['recommendation'] == 'update'
    assert ua.assess_points(before, after, 1, ENTRY)['notes'][0].startswith('Added voxels')


def test_a_session_that_sees_much_the_map_never_did_still_fits():
    old = scene()
    before = points((old, 0, KEPT))
    # Two thirds of what the session sees lies where the map never looked (summer leaves over
    # a winter map): it confirms a third of what it saw, but all of what it saw where the map
    # looked.
    extra = [wall(c, offset=o) for c in range(4) for o in (60, 100)]
    after = points((old, 0, KEPT), (np.concatenate([old] + extra), 1, KEPT))
    summary = ua.assess_points(before, after, 1, ENTRY,
                               seen_free=lambda v: np.zeros(len(v), dtype=bool))
    assert all(c['fit'] < 0.5 for c in summary['all_cells'])
    assert summary['recommendation'] == 'keep'


def test_a_session_that_fits_each_cell_a_little_off_is_to_inspect():
    # Moved by 1 m and 3 deg, an NCLT session confirmed under half of what it saw in most cells,
    # and 85% of what it saw where the map looked in most of them: little in each, but over all
    # the cells the map saw free space where it put 15% of its surfaces.
    def cells(confirmed, added):
        return [{'decision': 'keep', 'fit': 0.3, 'verified_fit': confirmed / (confirmed + added),
                 'confirmed': confirmed, 'added': added} for _ in range(8)]
    params = dict(ua.DEFAULTS)
    recommendation, reasons = ua.recommend(cells(85, 15), params)
    assert recommendation == 'inspect' and 'confirms 85%' in reasons[0]
    # Placed, the map confirms 95% of it: leaves or a new viewpoint, not a misplaced session.
    assert ua.recommend(cells(95, 5), params)[0] != 'inspect'


def test_the_shift_across_onto_the_map_structure():
    # A corner in each cell: a wall along x and one along y. The session sees it 1.05 m off
    # along x and y (7 voxels): the ICP from where it was placed finds the shift back.
    def corner(c):
        along_y = wall(c)[:, [1, 0, 2]] + [CELL_VOXELS * c - 10 + 20, -CELL_VOXELS * c, 0]
        return np.concatenate([wall(c), along_y])
    old = np.concatenate([corner(c) for c in range(3)])
    before = points((old, 0, KEPT))
    after = points((old, 0, KEPT), (old + [7, 7, 0], 1, KEPT))
    offsets = [o for o in ua.horizontal_offsets(before, after, 1, 20.0).values()
               if o[2] >= ua.DEFAULTS['min_structure_points']]
    assert len(offsets) == 3
    for dx, dy, _ in offsets:
        assert abs(dx + 1.05) < 0.1 and abs(dy + 1.05) < 0.1
    placed = points((old, 0, KEPT), (old, 1, KEPT))
    for dx, dy, _ in ua.horizontal_offsets(before, placed, 1, 20.0).values():
        assert abs(dx) < 0.05 and abs(dy) < 0.05


def test_a_session_off_across_in_a_third_of_its_cells_is_to_inspect():
    # Most of what it saw lands near the map's surfaces (dense surroundings), but its structure
    # sits 1.2 m off the map's in three of eight cells. Off by 0.8 m, as the sessions of a
    # long-term store are among themselves, it is not.
    def cells(off, offset_m=1.2):
        return [{'decision': 'keep', 'fit': 0.9, 'verified_fit': 0.95, 'confirmed': 95,
                 'added': 5, 'structure_points': 500, 'ground_points': 0,
                 'horizontal_offset_x_m': offset_m if i < off else 0.1,
                 'horizontal_offset_y_m': 0.0} for i in range(8)]
    params = dict(ua.DEFAULTS)
    recommendation, reasons = ua.recommend(cells(3), params)
    assert recommendation == 'inspect' and 'across' in reasons[0]
    assert ua.recommend(cells(2), params)[0] != 'inspect'
    assert ua.recommend(cells(3, 0.8), params)[0] != 'inspect'
    # The cell itself is off across from half a metre: its changes there are the offset.
    assert ua.judge_cell({**cells(1, 0.8)[0], 'old': 1000, 'new': 1000, 'removed': 0,
                          'height_offset_m': 0.0}, params)['decision'] == 'horizontal_off'
    assert ua.judge_cell({**cells(1)[0], 'old': 1000, 'new': 1000, 'removed': 0,
                          'height_offset_m': 0.0}, params)['decision'] == 'horizontal_off'


def floor(cell_x: int, z: int = 0) -> np.ndarray:
    """Ground of cell (cell_x, 0): every third voxel at height ``z``."""
    r = np.arange(CELL_VOXELS * cell_x + 1, CELL_VOXELS * (cell_x + 1) - 1, 3)
    c = np.arange(1, CELL_VOXELS - 1, 3)
    return np.array([[x, y, z] for x in r for y in c], dtype=np.int64)


def test_a_session_off_in_height_is_to_inspect():
    old = np.concatenate([scene()] + [floor(c) for c in range(4)])
    before = points((old, 0, KEPT))
    # The same place, 0.45 m higher: the walls still match, the ground does not.
    after = points((old, 0, KEPT), (old + [0, 0, 3], 1, KEPT))
    summary = ua.assess_points(before, after, 1, ENTRY,
                               seen_free=lambda v: np.zeros(len(v), dtype=bool))
    assert set(by_cell(summary).values()) == {'height_off'}
    assert all(abs(c['height_offset_m'] - 0.45) < 0.01 for c in summary['all_cells'])
    assert summary['recommendation'] == 'inspect'
    assert 'height' in summary['reasons'][0]
    # In height, the same session passes.
    level = ua.assess_points(before, points((old, 0, KEPT), (old, 1, KEPT)), 1, ENTRY)
    assert level['recommendation'] == 'keep'
    assert all(c['height_offset_m'] == 0 for c in level['all_cells'])


def test_a_few_changed_cells_among_many_keep_the_map():
    old = scene(25)
    before = points((old, 0, KEPT))
    after = points((old, 0, KEPT), (np.concatenate([old, wall(1, offset=80)]), 1, KEPT))
    summary = ua.assess_points(before, after, 1, ENTRY)
    assert summary['recommendation'] == 'keep'
    assert '1 of the 25 cells' in summary['reasons'][0]
    assert [(c['cell_x'], c['decision']) for c in summary['changed_cells']] == [(1, 'update')]


def test_report_files(tmp_path: Path):
    old = scene()
    before = points((old, 0, KEPT))
    after = points((old, 0, KEPT), (np.concatenate([old, wall(1, offset=80)]), 1, KEPT))
    summary = ua.assess_points(before, after, 1, ENTRY)
    report = ua.write(summary, tmp_path)
    assert 'UPDATE' in report.read_text().splitlines()[0]
    assert '| 20..40, 0..20 | update |' in report.read_text()
    assert json.loads((tmp_path / 'summary.json').read_text())['recommendation'] == 'update'
    assert len((tmp_path / 'cells.csv').read_text().splitlines()) == 1 + 4


if hasattr(core, 'store_points'):
    from test_python_map_edits import store  # noqa: E402,F401  (the fixture)

    def test_store_command_on_a_store_with_change_evidence(store, tmp_path: Path, capsys):
        from lidarslam.__main__ import main as cli

        summary = ua.assess(store)
        assert summary['session'] == store.sessions[-1]['id']
        assert summary['voxels']['removed'] + summary['voxels']['shifted'] > 0
        assert summary['voxels']['new'] > 0
        assert 'unverified' in summary['voxels']
        assert not any(n.startswith('Added voxels') for n in summary['notes'])
        assert summary['recommendation'] in ua.RECOMMENDATIONS
        with pytest.raises(ValueError):
            ua.assess(store, store.sessions[0]['id'])
        assert cli(['store', 'assess', str(store.path), '--out', str(tmp_path / 'out')]) == 0
        printed = capsys.readouterr().out
        assert json.loads(printed[:printed.rindex('}') + 1])['session'] == summary['session']
        assert (tmp_path / 'out' / 'report.md').is_file()


if hasattr(core, 'store_points'):

    def test_live_takes_a_session_that_changes_nothing_off_the_map(tmp_path: Path):
        from lidarslam import live
        from lidarslam.store import Store
        from test_python_mapping import ODOMETRY_PARAMS
        from test_python_odometry import _write_log
        from test_python_store import BACKEND_PARAMS

        log = tmp_path / 'log'
        _write_log(log)
        path = tmp_path / 'store'
        first = live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'base', store=path,
                            detect_changes=True, assess_update=True)
        assert first['store_update'] == {'recommendation': 'first_session'}
        # The same log again: the same room, so nothing to update.
        again = live.replay(log, ODOMETRY_PARAMS, BACKEND_PARAMS, tmp_path / 'again',
                            store=path, initial_pose=[0.05, 0, 0, 0, 0, 0, 1],
                            detect_changes=True, height_profile=False,
                            rollback_unless_update=True)
        assert again['store_update']['recommendation'] == 'keep', again['store_update']
        assert 'store_session' not in again
        assert again['store_session_rolled_back']
        assert (tmp_path / 'again' / 'update_assessment' / 'report.md').is_file()
        assert [entry['id'] for entry in Store.open(path).sessions] == [first['store_session']]
