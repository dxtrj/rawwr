#!/usr/bin/env python3
"""RAWI management server — HTTP on port 8080.
Serves the web dashboard and a REST API for system control and map management.
"""

import json
import mimetypes
import os
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
from urllib.parse import urlparse, unquote

# ── Paths ─────────────────────────────────────────────────────────────────────
RAWI = Path('/home/raspi/rbot/RAWI-')
WS   = Path('/home/raspi/thesis_ws')
DASH = RAWI / 'web_dashboard'
MAPS = WS / 'maps'
LOGS = WS / 'logs'

ROS_PREFIX = (
    'source /opt/ros/jazzy/setup.bash && '
    f'source {WS}/install/setup.bash && '
    'export ROS_DOMAIN_ID=7 && '
    'export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET && '
    'unset ROS_LOCALHOST_ONLY'
)

# ── Global state ──────────────────────────────────────────────────────────────
_log: list = []
_log_lock = threading.Lock()
_active_action: str = ''
_active_map: str = os.environ.get('ACTIVE_MAP', 'school_map_backup')


def emit(line: str) -> None:
    with _log_lock:
        _log.append(line)
        if len(_log) > 600:
            del _log[:200]


def get_logs(n: int = 80) -> list:
    with _log_lock:
        return list(_log[-n:])


# ── Process utilities ─────────────────────────────────────────────────────────
def _is_running(pattern: str) -> bool:
    return subprocess.run(
        ['pgrep', '-f', pattern], capture_output=True
    ).returncode == 0


def _kill(pattern: str) -> None:
    subprocess.run(['pkill', '-f', pattern], capture_output=True)


def _stop_nav_nodes() -> None:
    """Kill navigation/mapping nodes but keep rosbridge and pose_broadcaster."""
    emit('Stopping navigation nodes…')
    for p in [
        'rplidar_node', 'rf2o_laser_odometry',
        'async_slam_toolbox', 'slam_toolbox',
        'amcl', 'map_server', 'lifecycle_manager',
        'motor_uart_bridge', 'actuator_uart_bridge',
        'goal_nav_server', 'station_markers',
        'astar_frame_navigator', 'slam_wander',
        'static_transform_publisher',
    ]:
        _kill(p)
    time.sleep(2)
    emit('Navigation nodes stopped.')


def _ensure_rosbridge() -> None:
    if not _is_running('rosbridge'):
        emit('Starting rosbridge WebSocket server…')
        env = _ros_env()
        proc = subprocess.Popen(
            ['bash', '-c',
             f'{ROS_PREFIX} && ros2 launch rosbridge_server '
             'rosbridge_websocket_launch.xml'],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, env=env
        )
        threading.Thread(
            target=lambda: [emit(l.rstrip()) for l in proc.stdout],
            daemon=True
        ).start()
        time.sleep(2)


def _ensure_pose_broadcaster() -> None:
    if not _is_running('pose_broadcaster'):
        emit('Starting pose_broadcaster…')
        subprocess.Popen(
            ['python3', str(RAWI / 'pose_broadcaster.py')],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        )


def _ros_env() -> dict:
    env = {**os.environ,
           'ROS_DOMAIN_ID': '7',
           'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET'}
    env.pop('ROS_LOCALHOST_ONLY', None)
    return env


def _run_script_bg(script: str, args=(), env_extra=None) -> None:
    """Start a shell script in a background daemon thread (non-blocking)."""
    env = _ros_env()
    if env_extra:
        env.update(env_extra)
    cmd = ['bash', str(RAWI / script)] + list(args)

    def _read(proc):
        for line in proc.stdout:
            emit(line.rstrip())

    proc = subprocess.Popen(
        cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, env=env, cwd=str(WS)
    )
    threading.Thread(target=_read, args=(proc,), daemon=True).start()


def _run_ros_cmd(cmd: str, timeout: int = 20) -> int:
    proc = subprocess.Popen(
        f'bash -c \'{ROS_PREFIX} && {cmd}\'',
        shell=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True
    )
    try:
        out, _ = proc.communicate(timeout=timeout)
        for line in out.splitlines():
            emit(line)
    except subprocess.TimeoutExpired:
        proc.kill()
        emit(f'TIMEOUT: {cmd[:80]}')
        return -1
    return proc.returncode


# ── Actions ───────────────────────────────────────────────────────────────────
def _dispatch(action: str, params: dict) -> None:
    global _active_action, _active_map

    def _run():
        global _active_action, _active_map
        # Prevent overlapping actions (stop_all can always interrupt)
        if _active_action and action != 'stop_all':
            emit(f'BUSY: action "{_active_action}" is still running — please wait.')
            return
        _active_action = action
        try:
            if action == 'stop_all':
                _stop_nav_nodes()

            elif action == 'start_mapping':
                name = (params.get('map_name') or 'new_map').strip()
                _active_map = name
                emit(f'→ Starting mapping session: {name}')
                _stop_nav_nodes()
                _run_script_bg(
                    'start_mapping.sh', [name],
                    {'NO_WANDER': '1', 'MANAGED': '1',
                     'ACTIVE_MAP': name}
                )
                time.sleep(3)
                _ensure_rosbridge()
                _ensure_pose_broadcaster()

            elif action == 'start_localization':
                name = (params.get('map_name') or _active_map).strip()
                pg = MAPS / f'{name}.posegraph'
                if not pg.exists():
                    emit(f'WARNING: No posegraph for "{name}" — starting in mapping mode instead.')
                    emit(f'  Drive the robot around the area, then Save Map to generate the posegraph.')
                _active_map = name
                emit(f'→ Starting localization: {name}')
                _stop_nav_nodes()
                _run_script_bg(
                    'start_localization.sh', [],
                    {'LOCALIZATION_MAP': name, 'MANAGED': '1',
                     'ACTIVE_MAP': name}
                )
                time.sleep(3)
                _ensure_rosbridge()
                _ensure_pose_broadcaster()

            elif action == 'save_map':
                name = (params.get('map_name') or _active_map).strip()
                MAPS.mkdir(parents=True, exist_ok=True)
                out = MAPS / name
                emit(f'→ Saving map: {out}')

                # Guard: SLAM must be running to have a /map topic to save
                if not _is_running('slam_toolbox'):
                    emit('ERROR: slam_toolbox is not running — start mapping or localization first.')
                    return

                # Wait briefly for /map to be available if SLAM just started
                for attempt in range(6):
                    r = subprocess.run(
                        f'bash -c \'{ROS_PREFIX} && ros2 topic list\'',
                        shell=True, capture_output=True, text=True, timeout=5
                    )
                    if '/map' in r.stdout:
                        break
                    emit(f'  Waiting for /map topic… ({attempt+1}/6)')
                    time.sleep(3)
                else:
                    emit('ERROR: /map topic not available after 18 s. SLAM may still be initialising — try again shortly.')
                    return

                # Save occupancy grid (pgm + yaml)
                rc1 = _run_ros_cmd(
                    f'ros2 run nav2_map_server map_saver_cli -f {out}',
                    timeout=25
                )
                grid_ok = rc1 == 0 and (MAPS / f'{name}.pgm').exists()
                if not grid_ok:
                    emit(f'WARNING: map_saver_cli failed (rc={rc1}) — pgm/yaml may be incomplete.')

                # Save SLAM pose graph using serialize_map (SerializePoseGraph).
                # save_map saves the occupancy grid again and returns result=255 from
                # a Jazzy slam_toolbox; serialize_map is the correct service for .posegraph.
                # ros2 service call always exits 0 even on failure, so we check the file.
                emit('  Serializing pose graph…')
                _run_ros_cmd(
                    f'ros2 service call /slam_toolbox/serialize_map '
                    f'slam_toolbox/srv/SerializePoseGraph '
                    f'"{{filename: \\"{out}\\"}}"',
                    timeout=25
                )
                pg_file = MAPS / f'{name}.posegraph'
                pg_ok = pg_file.exists()

                if not pg_ok:
                    # Fallback: some versions use save_map for the posegraph
                    emit('  serialize_map did not produce .posegraph — trying save_map fallback…')
                    _run_ros_cmd(
                        f'ros2 service call /slam_toolbox/save_map '
                        f'slam_toolbox/srv/SaveMap '
                        f'"{{name: {{data: \\"{out}\\"}}}}"',
                        timeout=25
                    )
                    pg_ok = pg_file.exists()

                _active_map = name
                if grid_ok and pg_ok:
                    emit(f'✓ Map saved successfully: {name}')
                    emit(f'  Files: {name}.yaml  {name}.pgm  {name}.posegraph')
                elif grid_ok:
                    emit(f'WARNING: Occupancy grid saved but pose graph FAILED.')
                    emit(f'  Localization mode requires the .posegraph file.')
                    emit(f'  Try manually: ros2 service call /slam_toolbox/serialize_map '
                         f'slam_toolbox/srv/SerializePoseGraph "{{filename: \\"{out}\\"}}"')
                else:
                    emit(f'Map save had errors — check log above.')

            else:
                emit(f'Unknown action: {action}')

        except Exception as exc:
            emit(f'ERROR [{action}]: {exc}')
        finally:
            _active_action = ''

    threading.Thread(target=_run, daemon=True).start()


# ── Map helpers ───────────────────────────────────────────────────────────────
def _list_maps() -> list:
    if not MAPS.exists():
        return []
    seen: dict = {}
    for f in sorted(MAPS.iterdir()):
        if f.name.endswith('_stations.json'):
            stem = f.name[:-len('_stations.json')]
            if stem in seen:
                seen[stem]['has_stations'] = True
            continue
        if f.suffix not in ('.yaml', '.pgm', '.posegraph', '.data'):
            continue
        stem = f.stem
        if stem not in seen:
            seen[stem] = {
                'name': stem,
                'has_yaml': False, 'has_pgm': False,
                'has_posegraph': False, 'has_stations': False,
                'mtime': 0,
            }
        if f.suffix == '.yaml':
            seen[stem]['has_yaml'] = True
            seen[stem]['mtime'] = max(seen[stem]['mtime'],
                                      int(f.stat().st_mtime))
        elif f.suffix == '.pgm':
            seen[stem]['has_pgm'] = True
        elif f.suffix == '.posegraph':
            seen[stem]['has_posegraph'] = True

    for stem in list(seen.keys()):
        if (MAPS / f'{stem}_stations.json').exists():
            seen[stem]['has_stations'] = True

    return sorted(seen.values(), key=lambda m: m['mtime'], reverse=True)


def _get_stations(map_name: str) -> list:
    f = MAPS / f'{map_name}_stations.json'
    return json.loads(f.read_text()) if f.exists() else []


def _save_stations(map_name: str, stations: list) -> None:
    MAPS.mkdir(parents=True, exist_ok=True)
    (MAPS / f'{map_name}_stations.json').write_text(
        json.dumps(stations, indent=2)
    )


def _delete_map(map_name: str) -> None:
    for ext in ('.yaml', '.pgm', '.posegraph', '.data'):
        p = MAPS / f'{map_name}{ext}'
        if p.exists():
            p.unlink()
    stn = MAPS / f'{map_name}_stations.json'
    if stn.exists():
        stn.unlink()


def _get_status() -> dict:
    nodes = {
        'lidar':     _is_running('rplidar_node'),
        'rf2o':      _is_running('rf2o_laser_odometry'),
        'slam':      _is_running('slam_toolbox'),
        'rosbridge': _is_running('rosbridge'),
        'motor':     _is_running('motor_uart_bridge'),
        'actuator':  _is_running('actuator_uart_bridge'),
        'nav':       _is_running('goal_nav_server'),
    }
    if nodes['slam'] and nodes['lidar']:
        mode = 'localization' if nodes['nav'] else 'mapping'
    elif nodes['lidar']:
        mode = 'starting'
    else:
        mode = 'stopped'

    return {
        'mode': mode,
        'nodes': nodes,
        'active_action': _active_action,
        'active_map': _active_map,
        'logs': get_logs(60),
    }


# ── HTTP handler ──────────────────────────────────────────────────────────────
class _Handler(BaseHTTPRequestHandler):
    def log_message(self, *_):
        pass

    def _cors(self):
        self.send_header('Access-Control-Allow-Origin', '*')
        self.send_header('Access-Control-Allow-Methods',
                         'GET,POST,PUT,DELETE,OPTIONS')
        self.send_header('Access-Control-Allow-Headers', 'Content-Type')

    def _json(self, data, code: int = 200):
        body = json.dumps(data).encode()
        self.send_response(code)
        self.send_header('Content-Type', 'application/json')
        self._cors()
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _body(self) -> dict:
        n = int(self.headers.get('Content-Length', 0))
        return json.loads(self.rfile.read(n)) if n else {}

    def do_OPTIONS(self):
        self.send_response(204)
        self._cors()
        self.end_headers()

    def do_GET(self):
        path = urlparse(self.path).path.rstrip('/')

        if path == '/api/status':
            return self._json(_get_status())
        if path == '/api/maps':
            return self._json(_list_maps())
        if path == '/api/logs':
            return self._json(get_logs(100))

        if path.startswith('/api/maps/') and path.endswith('/stations'):
            name = unquote(path[len('/api/maps/'):-len('/stations')])
            return self._json(_get_stations(name))

        # Serve map files: /maps/<file>
        if path.startswith('/maps/'):
            fpath = WS / path.lstrip('/')
            if fpath.is_file():
                ct = (mimetypes.guess_type(str(fpath))[0]
                      or 'application/octet-stream')
                body = fpath.read_bytes()
                self.send_response(200)
                self.send_header('Content-Type', ct)
                self._cors()
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            return self._json({'error': 'not found'}, 404)

        # Static dashboard files
        if path in ('', '/'):
            fpath = DASH / 'index.html'
        else:
            fpath = DASH / path.lstrip('/')
        if fpath.is_file():
            ct = mimetypes.guess_type(str(fpath))[0] or 'text/plain'
            body = fpath.read_bytes()
            self.send_response(200)
            self.send_header('Content-Type', ct)
            self._cors()
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        else:
            self._json({'error': 'not found'}, 404)

    def do_POST(self):
        path = urlparse(self.path).path.rstrip('/')
        if path == '/api/action':
            body = self._body()
            _dispatch(body.get('action', ''), body.get('params', {}))
            return self._json({'ok': True})
        self._json({'error': 'not found'}, 404)

    def do_PUT(self):
        path = urlparse(self.path).path.rstrip('/')
        if path.startswith('/api/maps/') and path.endswith('/stations'):
            name = unquote(path[len('/api/maps/'):-len('/stations')])
            _save_stations(name, self._body())
            return self._json({'ok': True})
        self._json({'error': 'not found'}, 404)

    def do_DELETE(self):
        path = urlparse(self.path).path.rstrip('/')
        if path.startswith('/api/maps/'):
            name = unquote(path[len('/api/maps/'):])
            _delete_map(name)
            return self._json({'ok': True})
        self._json({'error': 'not found'}, 404)


# ── Main ──────────────────────────────────────────────────────────────────────
if __name__ == '__main__':
    LOGS.mkdir(parents=True, exist_ok=True)
    emit('RAWI dashboard server ready on :8080')
    server = HTTPServer(('0.0.0.0', 8080), _Handler)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
