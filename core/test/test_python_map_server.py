"""The map server (lidarslam serve): robots pull a store, push sessions, fetch map cells."""

from __future__ import annotations

import io
import json
from pathlib import Path
import tarfile
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import numpy as np
import pytest

pytest.importorskip('lidarslam._core')
from lidarslam.map_server import MapServer, live_session, pull, push  # noqa: E402
from lidarslam.store import Store  # noqa: E402

ALIGNED = {'store_from_session': np.eye(4).tolist()}


def _write_session(store: Store, payload: bytes = b'submaps') -> str:
    session_id, directory = store.new_session()
    (directory / 'submaps.bin').write_bytes(payload)
    (directory / 'session.json').write_text(json.dumps({'id': session_id, **ALIGNED}))
    return session_id


@pytest.fixture
def server(tmp_path: Path):
    store = Store.create(tmp_path / 'server')
    for payload in (b'first', b'second'):
        store.commit(_write_session(store, payload), ALIGNED)
    served = MapServer(tmp_path / 'server', port=0, export=False)
    served.start()
    yield served, f'http://127.0.0.1:{served.port}'
    served.shutdown()


def test_robots_pull_push_and_see_each_other(server, tmp_path: Path) -> None:
    served, url = server
    assert pull(url, tmp_path / 'robot')['fetched'] == ['0000', '0001']
    mirror = Store.open(tmp_path / 'robot')
    assert (mirror.session_dir('0001') / 'submaps.bin').read_bytes() == b'second'
    assert pull(url, tmp_path / 'robot')['fetched'] == []  # sessions are immutable

    # Another robot's session reaches the server while this robot maps.
    other = Store.open(tmp_path / 'server')
    other_id = _write_session(other, b'other robot')
    other.commit(other_id, ALIGNED)

    local = _write_session(mirror, b'this robot')
    mirror.commit(local, ALIGNED)
    entry = push(url, tmp_path / 'robot', local, ['0000', '0001'])
    assert entry['concurrent_with'] == [other_id]
    assert entry['id'] != other_id
    shared = Store.open(tmp_path / 'server')
    assert [e['id'] for e in shared.sessions] == ['0000', '0001', other_id, entry['id']]
    session = json.loads((shared.session_dir(entry['id']) / 'session.json').read_text())
    assert session['id'] == entry['id']
    assert (shared.session_dir(entry['id']) / 'submaps.bin').read_bytes() == b'this robot'


def test_live_session_pulls_runs_and_pushes(server, tmp_path: Path) -> None:
    _, url = server

    def run(store_path):
        mirror = Store.open(store_path)
        assert [e['id'] for e in mirror.sessions] == ['0000', '0001']
        session_id = _write_session(mirror, b'live')
        mirror.commit(session_id, ALIGNED)
        return {'store_session': session_id}

    summary = live_session(url, tmp_path / 'robot', run)
    committed = summary['map_server']['session']
    assert committed['id'] == '0002'
    mirror = Store.open(tmp_path / 'robot')
    assert [e['id'] for e in mirror.sessions] == ['0000', '0001', '0002']
    assert (mirror.session_dir('0002') / 'submaps.bin').read_bytes() == b'live'


def test_unsafe_uploads_are_refused_and_left_uncommitted(server, tmp_path: Path) -> None:
    served, url = server
    buffer = io.BytesIO()
    with tarfile.open(fileobj=buffer, mode='w') as archive:
        info = tarfile.TarInfo('../escape.txt')
        info.size = 2
        archive.addfile(info, io.BytesIO(b'hi'))
    request = Request(f'{url}/sessions', data=buffer.getvalue(), method='POST')
    with pytest.raises(HTTPError) as error:
        urlopen(request)
    assert error.value.code == 400
    assert not (tmp_path / 'escape.txt').exists()
    assert sorted(p.name for p in (tmp_path / 'server' / 'sessions').iterdir()) == ['0000', '0001']
    with pytest.raises(HTTPError) as error:
        urlopen(f'{url}/sessions/0009.tar')
    assert error.value.code == 404


def test_map_cells_around_a_position(server, tmp_path: Path) -> None:
    _, url = server
    cells = tmp_path / 'server' / 'export' / 'pointcloud_map'
    cells.mkdir(parents=True)
    (cells.parent / 'map_bundle.yaml').write_text('bundle: 1\n')
    (cells / 'pointcloud_map_metadata.yaml').write_text(
        'x_resolution: 20.0\ny_resolution: 20.0\n'
        '0_0.pcd: [0, 0]\n20_0.pcd: [20, 0]\n100_100.pcd: [100, 100]\n')
    (cells / '0_0.pcd').write_bytes(b'cell')
    bundle = json.loads(urlopen(f'{url}/map').read())
    assert bundle['cell_size'] == [20.0, 20.0] and len(bundle['cells']) == 3
    near = json.loads(urlopen(f'{url}/map/cells?x=10&y=10&r=15').read())['cells']
    assert sorted(c['file'] for c in near) == ['pointcloud_map/0_0.pcd', 'pointcloud_map/20_0.pcd']
    assert urlopen(f'{url}/map/pointcloud_map/0_0.pcd').read() == b'cell'
    with pytest.raises(HTTPError):
        urlopen(f'{url}/map/../store.json')
