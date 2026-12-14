"""A map server: one long-term map store shared over HTTP by several robots.

``python -m lidarslam serve STORE`` serves a store; robots keep a local mirror of it
(:func:`pull`), map a live session into the mirror as usual (relocalizing, fitting heights and
tracing changes against the sessions it holds), and send the new session back (:func:`push`).
The server is the only writer of the shared store: it commits each pushed session under the
store lock, records the sessions committed since the robot pulled as ``concurrent_with``, and
rebuilds the Autoware bundle. Robots (or Autoware's map loader) fetch the bundle's grid cells
around a position.

Endpoints (JSON unless noted)::

    GET  /store.json                 the store's list of sessions and edits
    GET  /edits/<id>.json            an applied edit (immutable)
    GET  /sessions/<id>.tar          a committed session's directory (tar; immutable)
    POST /sessions?seen=<id>,<id>    a new session's directory (tar) -> its committed entry
    GET  /map                        the bundle: state, grid size and its cells
    GET  /map/cells?x=&y=&r=         the cells within r metres of (x, y)
    GET  /map/<file>                 a file of the bundle (pointcloud_map/<cell>.pcd, ...)

There is no authentication: serve on a trusted network (the default binds 127.0.0.1).
"""

from __future__ import annotations

import io
import json
from pathlib import Path, PurePosixPath
import re
import shutil
import tarfile
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Callable
from urllib.parse import parse_qs, urlparse
from urllib.request import Request, urlopen

from lidarslam.store import Store

_ID = re.compile(r'^\d{4,}$')
_CHUNK = 1 << 20


def _safe_extract(archive: tarfile.TarFile, target: Path) -> None:
    """Extracts regular files and directories only, all inside ``target``."""
    for member in archive.getmembers():
        name = PurePosixPath(member.name)
        if (name.is_absolute() or '..' in name.parts or not (member.isfile() or member.isdir())):
            raise ValueError(f'refused archive member {member.name!r}')
    if hasattr(tarfile, 'data_filter'):
        archive.extractall(target, filter='data')
    else:  # pragma: no cover - Python without extraction filters
        archive.extractall(target)


def _session_tar(directory: Path) -> bytes:
    buffer = io.BytesIO()
    with tarfile.open(fileobj=buffer, mode='w') as archive:
        for path in sorted(directory.iterdir()):
            if path.is_file():
                archive.add(path, arcname=path.name)
    return buffer.getvalue()


def _cells(export: Path) -> tuple[float, float, list[dict[str, Any]]]:
    """The grid cells of a bundle (pointcloud_map_metadata.yaml): x and y size, and each cell's
    file and origin."""
    import yaml
    with (export / 'pointcloud_map' / 'pointcloud_map_metadata.yaml').open() as handle:
        metadata = yaml.safe_load(handle)
    size_x, size_y = float(metadata.pop('x_resolution')), float(metadata.pop('y_resolution'))
    cells = [{'file': f'pointcloud_map/{name}', 'x': float(origin[0]), 'y': float(origin[1])}
             for name, origin in metadata.items()]
    return size_x, size_y, cells


class MapServer:
    """Serves ``store`` on (host, port); :meth:`serve_forever` or :meth:`start` (a thread)."""

    def __init__(self, store: str | Path, host: str = '127.0.0.1', port: int = 8770,
                 export: bool = True, log: Callable[[str], None] | None = None):
        self.path = Path(store)
        Store.open(self.path)  # a store, readable
        self.export = export
        self.log = log or (lambda message: None)
        self._export_lock = threading.Lock()
        self.httpd = ThreadingHTTPServer((host, port), self._handler())
        self.port = self.httpd.server_address[1]

    def start(self) -> threading.Thread:
        thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)
        thread.start()
        return thread

    def serve_forever(self) -> None:
        self.httpd.serve_forever()

    def shutdown(self) -> None:
        self.httpd.shutdown()
        self.httpd.server_close()

    def _rebuild(self) -> None:
        with self._export_lock:  # one rebuild at a time; each reads the latest list
            try:
                store = Store.open(self.path)
                store.export_if_aligned()
                self.log(f'exported {len(store.sessions)} sessions')
            except Exception as error:  # keep serving; the next push rebuilds again
                self.log(f'export failed: {error}')

    def receive(self, body: bytes, seen: list[str] | None) -> dict[str, Any]:
        store = Store.open(self.path)
        session_id, directory = store.new_session()
        try:
            with tarfile.open(fileobj=io.BytesIO(body), mode='r') as archive:
                _safe_extract(archive, directory)
            info = json.loads((directory / 'session.json').read_text(encoding='utf-8'))
            info.pop('id', None)
            info.pop('concurrent_with', None)
            info.pop('committed', None)
            (directory / 'session.json').write_text(
                json.dumps({'id': session_id, **info}, indent=2) + '\n', encoding='utf-8')
            entry = store.commit(session_id, info, seen=seen)
        except Exception:
            shutil.rmtree(directory, ignore_errors=True)  # never committed
            raise
        self.log(f'committed {session_id} (concurrent with {entry.get("concurrent_with", [])})')
        if self.export:
            threading.Thread(target=self._rebuild, daemon=True).start()
        return entry

    def _handler(self):
        server = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, format, *args):  # noqa: A002 - BaseHTTPRequestHandler API
                server.log(format % args)

            def _send(self, status: int, body: bytes, kind: str = 'application/json') -> None:
                self.send_response(status)
                self.send_header('Content-Type', kind)
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def _json(self, value: Any, status: int = 200) -> None:
                self._send(status, (json.dumps(value) + '\n').encode())

            def _file(self, path: Path, kind: str = 'application/octet-stream') -> None:
                self.send_response(200)
                self.send_header('Content-Type', kind)
                self.send_header('Content-Length', str(path.stat().st_size))
                self.end_headers()
                with path.open('rb') as handle:
                    shutil.copyfileobj(handle, self.wfile, _CHUNK)

            def do_GET(self):  # noqa: N802 - BaseHTTPRequestHandler API
                url = urlparse(self.path)
                parts = [p for p in url.path.split('/') if p]
                store = Store.open(server.path)
                export = server.path / 'export'
                try:
                    if parts == ['store.json']:
                        return self._json({'frame': store.frame, 'sessions': store.sessions,
                                           'edits': store.edits})
                    if len(parts) == 2 and parts[0] == 'edits' and parts[1].endswith('.json'):
                        edit_id = parts[1][:-5]
                        if not _ID.match(edit_id) or edit_id not in {e['id'] for e in store.edits}:
                            return self._json({'error': 'no such edit'}, 404)
                        return self._file(server.path / 'edits' / parts[1], 'application/json')
                    if len(parts) == 2 and parts[0] == 'sessions' and parts[1].endswith('.tar'):
                        session_id = parts[1][:-4]
                        if not _ID.match(session_id) or session_id not in {
                                e['id'] for e in store.sessions}:
                            return self._json({'error': 'no such session'}, 404)
                        return self._send(200, _session_tar(store.session_dir(session_id)),
                                          'application/x-tar')
                    if parts and parts[0] == 'map':
                        if not (export / 'map_bundle.yaml').is_file():
                            return self._json({'error': 'no export yet'}, 404)
                        size_x, size_y, cells = _cells(export)
                        if parts == ['map']:
                            return self._json({'sessions': [e['id'] for e in store.sessions],
                                               'edits': [e['id'] for e in store.edits],
                                               'cell_size': [size_x, size_y], 'cells': cells})
                        if parts == ['map', 'cells']:
                            query = parse_qs(url.query)
                            x, y = float(query['x'][0]), float(query['y'][0])
                            r = float(query.get('r', ['50'])[0])
                            near = [c for c in cells
                                    if (max(c['x'] - x, 0, x - c['x'] - size_x) ** 2 +
                                        max(c['y'] - y, 0, y - c['y'] - size_y) ** 2) <= r * r]
                            return self._json({'cells': near})
                        relative = PurePosixPath(*parts[1:])
                        if '..' in relative.parts:
                            return self._json({'error': 'bad path'}, 400)
                        target = export / relative
                        if target.is_file():
                            return self._file(target)
                    return self._json({'error': 'not found'}, 404)
                except (KeyError, ValueError) as error:
                    return self._json({'error': str(error)}, 400)

            def do_POST(self):  # noqa: N802 - BaseHTTPRequestHandler API
                url = urlparse(self.path)
                if url.path.rstrip('/') != '/sessions':
                    return self._json({'error': 'not found'}, 404)
                length = int(self.headers.get('Content-Length', '0'))
                body = self.rfile.read(length)
                query = parse_qs(url.query)
                seen = ([s for s in query['seen'][0].split(',') if s]
                        if 'seen' in query else None)
                try:
                    return self._json(server.receive(body, seen))
                except (ValueError, FileNotFoundError, tarfile.TarError, KeyError) as error:
                    return self._json({'error': str(error)}, 400)

        return Handler


def _get(url: str) -> bytes:
    with urlopen(url) as response:  # noqa: S310 - the map server URL the user gave
        return response.read()


def pull(url: str, mirror: str | Path) -> dict[str, Any]:
    """Makes ``mirror`` a store holding the server's committed sessions (fetching only those it
    lacks; sessions are immutable). Returns the server's list."""
    url = url.rstrip('/')
    mirror = Path(mirror)
    remote = json.loads(_get(f'{url}/store.json'))
    if not (mirror / 'store.json').is_file():
        Store.create(mirror, remote['frame'])
    store = Store.open(mirror)
    fetched = []
    for entry in remote['sessions']:
        directory = store.session_dir(entry['id'])
        if (directory / 'session.json').is_file():
            continue
        staging = mirror / 'sessions' / f'.{entry["id"]}.pull'
        shutil.rmtree(staging, ignore_errors=True)
        staging.mkdir(parents=True)
        with tarfile.open(fileobj=io.BytesIO(_get(f'{url}/sessions/{entry["id"]}.tar'))) as tar:
            _safe_extract(tar, staging)
        staging.rename(directory)
        fetched.append(entry['id'])
    with store._locked():
        index = dict(store._index)
        index['sessions'] = remote['sessions']
        index['edits'] = remote.get('edits', [])
        from lidarslam.store import _INDEX, _write_json
        _write_json(mirror / _INDEX, index)
    for edit in remote.get('edits', []):  # the edit documents the export needs
        path = mirror / 'edits' / f'{edit["id"]}.json'
        if not path.is_file():
            path.parent.mkdir(exist_ok=True)
            path.write_bytes(_get(f'{url}/edits/{edit["id"]}.json'))
    return {'sessions': [e['id'] for e in remote['sessions']], 'fetched': fetched}


def push(url: str, mirror: str | Path, session_id: str, seen: list[str]) -> dict[str, Any]:
    """Sends the mirror's session ``session_id`` (mapped against the sessions ``seen``) to the
    server; returns the entry the server committed (its id may differ from the mirror's)."""
    directory = Store.open(mirror).session_dir(session_id)
    request = Request(f'{url.rstrip("/")}/sessions?seen={",".join(seen)}',
                      data=_session_tar(Path(directory)), method='POST',
                      headers={'Content-Type': 'application/x-tar'})
    with urlopen(request) as response:  # noqa: S310 - the map server URL the user gave
        return json.loads(response.read())


def live_session(url: str, mirror: str | Path, run: Callable[[str], dict[str, Any]],
                 log: Callable[[str], None] | None = None) -> dict[str, Any]:
    """A live session of a robot on the map server: pull the store into ``mirror``, ``run(mirror)``
    (``lidarslam.live.replay`` with ``store=mirror``; returns its summary), and push the session
    it added. The summary gains ``map_server`` (what was pulled and the committed entry)."""
    pulled = pull(url, mirror)
    if log is not None:
        log(f'pulled {len(pulled["sessions"])} sessions ({len(pulled["fetched"])} fetched)')
    summary = run(str(mirror))
    report: dict[str, Any] = {'url': url, 'pulled': pulled}
    local = summary.get('store_session')
    if local is not None:
        entry = push(url, mirror, local, pulled['sessions'])
        report['session'] = entry
        sessions = Path(mirror) / 'sessions'
        if entry['id'] != local:  # keep the mirror's copy under the server's id
            if (sessions / entry['id']).exists():
                shutil.rmtree(sessions / local)
            else:
                (sessions / local).rename(sessions / entry['id'])
        pull(url, mirror)  # the mirror lists what the server holds now
    summary['map_server'] = report
    return summary
