#!/usr/bin/env python3
"""MCT443s AMR — Avengers: Doomsday 3D Command & Digital Twin Server.

Runs a local HTTP + SSE server (127.0.0.1:8765) and opens a clean browser app window.
Talks to the Raspberry Pi 4 over passwordless SSH (`doomsday_pi_agent.py` in Zero-Wi-Fi-DDS
LOCALHOST mode) or runs fully offline in `--demo` mode.

Launch via:
    ./launch_doomsday_gui.sh
    ./launch_doomsday_gui.sh --demo
"""

from __future__ import annotations

import argparse
from collections import deque
import csv
import datetime
import functools
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import mimetypes
import os
import queue
import secrets
import shlex
import shutil
import subprocess
import sys
import threading
import time
from typing import Any, Callable, Optional
from urllib.parse import parse_qs, urlparse
import webbrowser

from .demo import DemoBackend
from .twin import DigitalTwin

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(HERE)
WEB_DIR = os.path.join(HERE, 'web')
MESH_DIR = os.path.join(REPO_ROOT, 'ros2_ws', 'src', 'amr_robot', 'meshes', 'visual')
PI_AGENT_LOCAL = os.path.join(HERE, 'doomsday_pi_agent.py')
PREFS_PATH = os.path.expanduser('~/.config/mct443s_doomsday_gui.json')
RUN_GUI_PREFS = os.path.expanduser('~/.config/mct443s_amr_run_gui.json')
DEFAULT_PI_HOST = 'amr@192.168.12.23'
DEFAULT_PI_WS = '~/MCT443s-AMR-Project/ros2_ws'

_SSH_BASE = [
    '-o', 'ConnectTimeout=5',
    '-o', 'BatchMode=yes',
    '-o', 'StrictHostKeyChecking=accept-new',
    '-o', 'ServerAliveInterval=4',
    '-o', 'ServerAliveCountMax=3',
]


def _load_prefs() -> dict[str, Any]:
    for path in (PREFS_PATH, RUN_GUI_PREFS):
        try:
            with open(path, 'r', encoding='utf-8') as f:
                d = json.load(f)
                if isinstance(d, dict) and d.get('pi_host'):
                    return {
                        'pi_host': str(d.get('pi_host', DEFAULT_PI_HOST)),
                        'pi_ws': str(d.get('pi_ws', DEFAULT_PI_WS)),
                    }
        except Exception:
            pass
    return {'pi_host': DEFAULT_PI_HOST, 'pi_ws': DEFAULT_PI_WS}


def _save_prefs(pi_host: str, pi_ws: str) -> None:
    try:
        os.makedirs(os.path.dirname(PREFS_PATH), exist_ok=True)
        with open(PREFS_PATH, 'w', encoding='utf-8') as f:
            json.dump({'pi_host': pi_host.strip(), 'pi_ws': pi_ws.strip()}, f, indent=2)
    except Exception:
        pass


class SshPiBackend:
    """Manages a persistent passwordless SSH session running `doomsday_pi_agent.py` on Pi 4."""

    def __init__(self, on_message: Callable[[dict[str, Any]], None], on_lost: Callable[[str], None]) -> None:
        self._emit = on_message
        self._on_lost = on_lost
        self._proc: Optional[subprocess.Popen] = None
        self._lock = threading.Lock()
        self.host = DEFAULT_PI_HOST
        self.ws = DEFAULT_PI_WS

    def connect(self, host: str, ws: str = DEFAULT_PI_WS) -> dict[str, Any]:
        self.close()
        self.host = host.strip()
        self.ws = ws.strip() or DEFAULT_PI_WS

        # 1. Ensure ~/.doomsday_gui exists and copy the latest pi agent over SCP
        r_mk = subprocess.run(
            ['ssh', *_SSH_BASE, self.host, 'mkdir -p ~/.doomsday_gui'],
            capture_output=True, text=True,
        )
        if r_mk.returncode != 0:
            err = (r_mk.stderr or r_mk.stdout).strip() or f'SSH failed (exit {r_mk.returncode})'
            return {'ok': False, 'error': err}

        r_cp = subprocess.run(
            ['scp', *_SSH_BASE, PI_AGENT_LOCAL, f'{self.host}:~/.doomsday_gui/doomsday_pi_agent.py'],
            capture_output=True, text=True,
        )
        if r_cp.returncode != 0:
            err = (r_cp.stderr or r_cp.stdout).strip() or f'SCP failed (exit {r_cp.returncode})'
            return {'ok': False, 'error': err}

        # 2. Launch persistent bidirectional agent in Zero-Wi-Fi-DDS LOCALHOST mode
        remote_sh = (
            'export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && unset ROS_STATIC_PEERS && '
            f'export AMR_WS={shlex.quote(self.ws)} && '
            'source /opt/ros/jazzy/setup.bash && '
            'if [ -f ~/camera_ws/install/setup.bash ]; then source ~/camera_ws/install/setup.bash; fi && '
            f'if [ -f {self.ws}/install/setup.bash ]; then source {self.ws}/install/setup.bash; fi && '
            'exec python3 -u ~/.doomsday_gui/doomsday_pi_agent.py'
        )
        try:
            proc = subprocess.Popen(
                ['ssh', *_SSH_BASE, self.host, f'bash -lc {shlex.quote(remote_sh)}'],
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                bufsize=1,
            )
        except Exception as exc:
            return {'ok': False, 'error': str(exc)}

        self._proc = proc
        threading.Thread(target=self._read_stdout, args=(proc,), daemon=True).start()
        threading.Thread(target=self._read_stderr, args=(proc,), daemon=True).start()
        return {'ok': True}

    def _send(self, payload: dict[str, Any]) -> dict[str, Any]:
        with self._lock:
            proc = self._proc
            if proc is None or proc.poll() is not None or proc.stdin is None:
                return {'ok': False, 'error': 'Not connected to Raspberry Pi.'}
            try:
                proc.stdin.write(json.dumps(payload, separators=(',', ':')) + '\n')
                proc.stdin.flush()
                return {'ok': True}
            except Exception as exc:
                return {'ok': False, 'error': str(exc)}

    def _read_stdout(self, proc: subprocess.Popen) -> None:
        if proc.stdout is not None:
            for line in proc.stdout:
                line = line.strip()
                if not line:
                    continue
                try:
                    msg = json.loads(line)
                except ValueError:
                    self._emit({'t': 'log', 'lines': [line]})
                    continue
                self._emit(msg)
        rc = proc.wait()
        if self._proc is proc:
            self._proc = None
            self._on_lost(f'SSH session closed (exit {rc})')

    def _read_stderr(self, proc: subprocess.Popen) -> None:
        if proc.stderr is not None:
            for line in proc.stderr:
                txt = line.strip()
                if txt:
                    self._emit({'t': 'log', 'lines': [f'[SSH] {txt}']})

    def start_race(self, cfg: dict[str, Any]) -> dict[str, Any]:
        return self._send({'op': 'start_race', 'cfg': cfg})

    def start_camera(self, cfg: dict[str, Any]) -> dict[str, Any]:
        return self._send({'op': 'start_camera', 'cfg': cfg})

    def start_manual(self, cfg: dict[str, Any]) -> dict[str, Any]:
        return self._send({'op': 'start_manual', 'cfg': cfg})

    def stop(self, kill_all: bool = False) -> dict[str, Any]:
        return self._send({'op': 'stop', 'kill_all': kill_all})

    def set_estop(self, active: bool) -> dict[str, Any]:
        return self._send({'op': 'estop', 'active': bool(active)})

    def set_armed(self, armed: bool) -> dict[str, Any]:
        return self._send({'op': 'arm', 'armed': bool(armed)})

    def set_teleop(self, v: float, w: float) -> dict[str, Any]:
        return self._send({'op': 'teleop', 'v': float(v), 'w': float(w)})

    def send_goto(self, payload: dict[str, Any]) -> dict[str, Any]:
        return self._send({'op': 'goto', 'payload': payload})

    def set_video(self, enabled: bool) -> dict[str, Any]:
        return self._send({'op': 'video', 'enabled': bool(enabled)})

    def cleanup(self) -> dict[str, Any]:
        return self._send({'op': 'cleanup'})

    def close(self) -> None:
        proc = self._proc
        self._proc = None
        if proc is not None and proc.poll() is None:
            try:
                if proc.stdin:
                    proc.stdin.write(json.dumps({'op': 'stop', 'kill_all': False}) + '\n')
                    proc.stdin.flush()
            except Exception:
                pass
            try:
                proc.terminate()
                proc.wait(timeout=1.5)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass


class DoomsdayApp:
    """Central state coordinator shared across HTTP routes and SSE browser clients."""

    def __init__(self, demo: bool = False, speedup: float = 1.0) -> None:
        self.demo = demo
        self.speedup = speedup
        self.key = secrets.token_urlsafe(20)
        self.lock = threading.Lock()
        self.clients: list[queue.Queue] = []

        prefs = _load_prefs()
        self.pi_host: str = prefs['pi_host']
        self.pi_ws: str = prefs['pi_ws']
        self.connected: bool = False
        self.conn_label: str = 'Offline'
        self.workspace: str = ''

        self.twin = DigitalTwin()
        self.logs: deque[dict[str, Any]] = deque(maxlen=500)
        self.scorecard: list[dict[str, Any]] = []
        self.latest_jpg: Optional[str] = None

        self.csv_enabled: bool = True
        self._csv_rows: list[tuple] = []
        self._csv_t0: float = 0.0
        self._csv_path: Optional[str] = None

        self._backend: Any = None
        if demo:
            self._backend = DemoBackend(self._on_backend_msg, speedup=speedup)
            self._backend.connect('demo@latveria')
            self.connected = True
            self.conn_label = 'DEMO MODE (Latverian Simulator)'

    # --- SSE fanout ---
    def broadcast(self, event: str, data: Any) -> None:
        payload = f'event: {event}\ndata: {json.dumps(data, separators=(",", ":"))}\n\n'
        with self.lock:
            for q in list(self.clients):
                try:
                    q.put_nowait(payload)
                except queue.Full:
                    # Never permanently drop a live SSE client; drop stale queued item or skip frame
                    if event == 'frame':
                        continue
                    try:
                        q.get_nowait()
                        q.put_nowait(payload)
                    except (queue.Empty, queue.Full):
                        pass

    def add_log(self, lines: list[str]) -> None:
        ts = time.strftime('%H:%M:%S')
        entries = []
        for raw in lines:
            low = raw.lower()
            lvl = 'error' if ('[error]' in low or 'failed' in low or 'emergency' in low or 'e-stop' in low) else (
                'warn' if ('[warn]' in low or 'switch' in low or 'target locked' in low or 'laser' in low) else (
                    'key' if ('finished' in low or 'go!' in low or 'locked' in low or 'doom' in low or 'reached' in low) else 'info'
                )
            )
            entry = {'ts': ts, 'lvl': lvl, 'text': raw}
            self.logs.append(entry)
            entries.append(entry)
        self.broadcast('log', entries)

    # --- Backend callbacks ---
    def _on_backend_msg(self, msg: dict[str, Any]) -> None:
        kind = msg.get('t')
        if kind == 'hello':
            self.connected = True
            self.workspace = str(msg.get('workspace', ''))
            self.conn_label = f'Connected · {msg.get("host", self.pi_host)}'
            self.broadcast('connection', self.conn_state())
        elif kind == 'log':
            lines = msg.get('lines') or []
            if lines:
                self.add_log(lines)
        elif kind == 'frame':
            jpg = msg.get('jpg')
            if jpg:
                self.latest_jpg = jpg
                self.broadcast('frame', {'jpg': jpg})
        elif kind == 'proc':
            self.twin.proc_kind = str(msg.get('kind', 'idle'))
            self.twin.running = bool(msg.get('running', False))
            if not self.twin.running:
                self.twin.manual_armed = False
                self._flush_csv()
            self.broadcast('twin', self.twin.snapshot())
        elif kind == 'data':
            completed = self.twin.ingest(msg)
            snap = self.twin.snapshot()
            if self._csv_path and self.twin.proc_kind == 'race':
                self._csv_rows.append((
                    round(time.monotonic() - self._csv_t0, 3),
                    snap['state'], snap['active_lane'], snap['detected_lane'],
                    snap['x'], snap['y'], snap['th'], snap['v'], snap['w'],
                    snap['e_y'], snap['e_psi'], snap['conf'],
                    snap['tof_m'], snap['obs_det'], snap['obs_dist'],
                ))
            self.broadcast('twin', snap)
            if completed is not None:
                completed['run_no'] = len(self.scorecard) + 1
                completed['at'] = time.strftime('%H:%M:%S')
                self.scorecard.insert(0, completed)
                self.scorecard = self.scorecard[:20]
                self.broadcast('scorecard', self.scorecard)
                saved = self._flush_csv()
                if saved:
                    self.add_log([f'[CSV] Saved telemetry to {saved}'])

    def _on_ssh_lost(self, reason: str) -> None:
        self.connected = False
        self.conn_label = f'Disconnected ({reason})'
        self.twin.running = False
        self.twin.proc_kind = 'idle'
        self.twin.manual_armed = False
        self.add_log([f'[SSH] {reason}'])
        self.broadcast('connection', self.conn_state())
        self.broadcast('twin', self.twin.snapshot())

    def _start_csv(self, cfg: dict[str, Any]) -> None:
        if not cfg.get('record_csv', True):
            self._csv_path = None
            self._csv_rows.clear()
            return
        ts = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        task_tag = f't{cfg.get("task", 2)}'
        mode_tag = str(cfg.get('mode', 'fast'))
        self._csv_path = os.path.join(REPO_ROOT, 'logs', f'doomsday_{task_tag}_{mode_tag}_{ts}.csv')
        self._csv_rows.clear()
        self._csv_t0 = time.monotonic()

    def _flush_csv(self) -> Optional[str]:
        if not self._csv_path or not self._csv_rows:
            self._csv_path = None
            return None
        path = self._csv_path
        rows = list(self._csv_rows)
        self._csv_path = None
        self._csv_rows.clear()
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, 'w', newline='', encoding='utf-8') as f:
                w = csv.writer(f)
                w.writerow([
                    't_s', 'state', 'active_lane', 'detected_lane',
                    'x', 'y', 'yaw', 'v', 'w', 'e_y', 'e_psi', 'conf',
                    'tof_m', 'obs_det', 'obs_dist',
                ])
                w.writerows(rows)
            return os.path.relpath(path, REPO_ROOT)
        except Exception:
            return None

    def conn_state(self) -> dict[str, Any]:
        return {
            'demo': self.demo,
            'connected': self.connected,
            'label': self.conn_label,
            'pi_host': self.pi_host,
            'pi_ws': self.pi_ws,
            'workspace': self.workspace,
        }

    def initial_payload(self) -> dict[str, Any]:
        return {
            'connection': self.conn_state(),
            'twin': self.twin.snapshot(),
            'logs': list(self.logs),
            'scorecard': self.scorecard,
        }

    # --- Actions ---
    def connect_pi(self, host: str, ws: str) -> dict[str, Any]:
        if self.demo:
            self.connected = True
            self.conn_label = 'DEMO MODE (Latverian Simulator)'
            self.broadcast('connection', self.conn_state())
            return {'ok': True}
        self.pi_host = host.strip() or self.pi_host
        self.pi_ws = ws.strip() or self.pi_ws
        _save_prefs(self.pi_host, self.pi_ws)
        self.add_log([f'[SSH] Connecting to {self.pi_host} (Zero-Wi-Fi-DDS agent)...'])
        if self._backend is not None:
            self._backend.close()
        be = SshPiBackend(self._on_backend_msg, self._on_ssh_lost)
        res = be.connect(self.pi_host, self.pi_ws)
        if not res.get('ok'):
            self.connected = False
            self.conn_label = 'Connection failed'
            self.add_log([f'[SSH] Failed: {res.get("error")}'])
            self.broadcast('connection', self.conn_state())
            return res
        self._backend = be
        self.connected = True
        self.conn_label = f'Connected · {self.pi_host}'
        self.broadcast('connection', self.conn_state())
        return {'ok': True}

    def disconnect_pi(self) -> dict[str, Any]:
        if self.demo:
            return {'ok': True}
        if self._backend is not None:
            self._backend.close()
            self._backend = None
        self.connected = False
        self.conn_label = 'Disconnected'
        self.twin.running = False
        self.twin.proc_kind = 'idle'
        self.broadcast('connection', self.conn_state())
        self.broadcast('twin', self.twin.snapshot())
        return {'ok': True}

    def test_ssh(self, host: str) -> dict[str, Any]:
        if self.demo:
            self.add_log(['[SSH] Demo mode active — no physical Raspberry Pi required.'])
            return {'ok': True, 'detail': 'Demo mode'}
        host = host.strip() or self.pi_host
        self.pi_host = host
        _save_prefs(self.pi_host, self.pi_ws)
        self.add_log([f'[SSH] Testing {host}...'])
        r = subprocess.run(
            ['ssh', *_SSH_BASE, host, 'hostname && ip -brief addr show wlan0 && ls /dev/ttyUSB* 2>/dev/null || true'],
            capture_output=True, text=True,
        )
        if r.returncode == 0:
            info = ' | '.join(ln.strip() for ln in r.stdout.splitlines() if ln.strip())
            self.add_log([f'[SSH] OK: {info}'])
            return {'ok': True, 'detail': info}
        err = (r.stderr or r.stdout).strip() or f'Exit {r.returncode}'
        self.add_log([f'[SSH] Failed ({r.returncode}): {err}'])
        return {'ok': False, 'error': err}

    def start_race(self, cfg: dict[str, Any]) -> dict[str, Any]:
        if not self.connected or self._backend is None:
            return {'ok': False, 'error': 'Connect to Raspberry Pi first (or launch with --demo).'}
        self.twin.configure(cfg)
        self.twin.estop = False
        self.twin.manual_armed = False
        self.twin.proc_kind = 'race'
        self.twin.running = True
        self.twin.reset_run()
        self._start_csv(cfg)
        self.broadcast('twin', self.twin.snapshot())
        return self._backend.start_race(cfg)

    def start_camera(self, cfg: dict[str, Any]) -> dict[str, Any]:
        if not self.connected or self._backend is None:
            return {'ok': False, 'error': 'Connect to Raspberry Pi first.'}
        self.twin.configure(cfg)
        self.twin.manual_armed = False
        self.twin.proc_kind = 'camera'
        self.twin.running = True
        self.twin.reset_run()
        self.broadcast('twin', self.twin.snapshot())
        return self._backend.start_camera(cfg)

    def start_manual(self, cfg: dict[str, Any]) -> dict[str, Any]:
        if not self.connected or self._backend is None:
            return {'ok': False, 'error': 'Connect to Raspberry Pi first.'}
        self.twin.estop = False
        self.twin.manual_armed = False
        self.twin.proc_kind = 'manual'
        self.twin.running = True
        self.twin.reset_run()
        self.broadcast('twin', self.twin.snapshot())
        return self._backend.start_manual(cfg)

    def stop(self) -> dict[str, Any]:
        if self._backend is not None:
            self._backend.stop(kill_all=False)
        self.twin.running = False
        self.twin.proc_kind = 'idle'
        self.twin.manual_armed = False
        self._flush_csv()
        self.broadcast('twin', self.twin.snapshot())
        return {'ok': True}

    def estop(self, active: bool) -> dict[str, Any]:
        self.twin.estop = bool(active)
        if active:
            self.twin.state = 'EMERGENCY_STOP'
        if self._backend is not None:
            self._backend.set_estop(active)
        self.broadcast('twin', self.twin.snapshot())
        return {'ok': True}

    def arm_manual(self, armed: bool) -> dict[str, Any]:
        if self.twin.proc_kind != 'manual' and armed:
            return {'ok': False, 'error': 'Start Manual Bridge before arming.'}
        self.twin.manual_armed = bool(armed)
        if self._backend is not None:
            self._backend.set_armed(armed)
        self.broadcast('twin', self.twin.snapshot())
        return {'ok': True}

    def teleop(self, v: float, w: float) -> dict[str, Any]:
        if self._backend is not None:
            self._backend.set_teleop(v, w)
        return {'ok': True}

    def goto_pose(self, payload: dict[str, Any]) -> dict[str, Any]:
        if self._backend is not None:
            self._backend.send_goto(payload)
        return {'ok': True}

    def zero_origin(self) -> dict[str, Any]:
        self.twin.zero_manual_origin()
        if self._backend is not None:
            self._backend.send_goto({'cmd': 'zero_origin'})
        self.broadcast('twin', self.twin.snapshot())
        return {'ok': True}

    def set_video(self, enabled: bool) -> dict[str, Any]:
        if self._backend is not None:
            self._backend.set_video(enabled)
        return {'ok': True}

    def cleanup_pi(self) -> dict[str, Any]:
        if self.demo:
            self.stop()
            self.add_log(['[DEMO] Cleaned up simulated ROS 2 state.'])
            return {'ok': True}
        if self._backend is not None:
            self._backend.cleanup()
            return {'ok': True}
        # Fallback direct SSH cleanup even if agent not connected
        host = self.pi_host
        self.add_log([f'[Pi] Running direct ROS 2 cleanup on {host}...'])
        kill_pat = 'ros2 launch|ros2 run|camera_node|esp32_bridge|control_node|lane_node|obstacle_node|tof_calib|encoder_filter|ekf_node|goto_pose_node'
        cmd = f'pkill -INT -f "{kill_pat}" 2>/dev/null || true; sleep 0.5; pkill -9 -f "{kill_pat}" 2>/dev/null || true'
        r = subprocess.run(['ssh', *_SSH_BASE, host, cmd], capture_output=True, text=True)
        self.add_log(['[Pi] Direct ROS 2 cleanup complete.' if r.returncode == 0 else f'[Pi] Cleanup error: {r.stderr.strip()}'])
        return {'ok': r.returncode == 0}

    def update_preview_config(self, cfg: dict[str, Any]) -> dict[str, Any]:
        self.twin.configure(cfg)
        if not self.twin.running:
            self.twin.reset_run()
        self.broadcast('twin', self.twin.snapshot())
        return {'ok': True}

    def fire_laser(self, target_id: Optional[str] = None) -> dict[str, Any]:
        ev = self.twin.trigger_laser_at(obs_id=target_id)
        self.add_log([f'[DOOM-LASER] Arcane plasma discharge -> target {ev["target_id"]} at ({ev["tx"]:.2f}, {ev["ty"]:+.2f}) m!'])
        self.broadcast('twin', self.twin.snapshot())
        return {'ok': True, 'event': ev}


def _make_handler(app: DoomsdayApp):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, fmt: str, *args) -> None:
            pass  # keep terminal clean

        def _send_bytes(self, code: int, body: bytes, ctype: str, cache: str = 'no-store') -> None:
            self.close_connection = True
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', cache)
            self.send_header('Connection', 'close')
            self.end_headers()
            self.wfile.write(body)

        def _send_json(self, code: int, data: Any) -> None:
            self._send_bytes(code, json.dumps(data, separators=(',', ':')).encode('utf-8'),
                             'application/json; charset=utf-8')

        def _check_key(self, parsed) -> bool:
            q_key = parse_qs(parsed.query).get('key', [''])[0]
            h_key = self.headers.get('X-Key', '')
            return secrets.compare_digest(q_key or h_key, app.key)

        def do_GET(self) -> None:
            parsed = urlparse(self.path)
            path = parsed.path

            if path == '/events':
                if not self._check_key(parsed):
                    return self._send_json(403, {'error': 'Invalid session key'})
                self.send_response(200)
                self.send_header('Content-Type', 'text/event-stream; charset=utf-8')
                self.send_header('Cache-Control', 'no-cache')
                self.send_header('Connection', 'keep-alive')
                self.end_headers()

                q: queue.Queue = queue.Queue(maxsize=120)
                with app.lock:
                    app.clients.append(q)
                try:
                    init_msg = f'event: init\ndata: {json.dumps(app.initial_payload(), separators=(",", ":"))}\n\n'
                    self.wfile.write(init_msg.encode('utf-8'))
                    self.wfile.flush()
                    while True:
                        try:
                            chunk = q.get(timeout=10.0)
                        except queue.Empty:
                            chunk = ': ping\n\n'
                        self.wfile.write(chunk.encode('utf-8'))
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                finally:
                    with app.lock:
                        if q in app.clients:
                            app.clients.remove(q)
                return

            if path in ('/', '/index.html'):
                try:
                    with open(os.path.join(WEB_DIR, 'index.html'), 'r', encoding='utf-8') as f:
                        html = f.read().replace('__SESSION_KEY__', app.key)
                    return self._send_bytes(200, html.encode('utf-8'), 'text/html; charset=utf-8')
                except OSError as exc:
                    return self._send_bytes(500, str(exc).encode('utf-8'), 'text/plain')

            # Serve real 4WD SolidWorks STL meshes from ros2_ws/src/amr_robot/meshes/visual/
            if path.startswith('/meshes/'):
                name = os.path.basename(path[len('/meshes/'):])
                full = os.path.realpath(os.path.join(MESH_DIR, name))
                if not full.startswith(os.path.realpath(MESH_DIR)) or not os.path.isfile(full):
                    return self._send_bytes(404, b'Mesh not found', 'text/plain')
                with open(full, 'rb') as f:
                    return self._send_bytes(200, f.read(), 'application/octet-stream', cache='public, max-age=3600')

            # Serve static web assets (JS modules, CSS, fonts)
            rel = path.lstrip('/')
            full = os.path.realpath(os.path.join(WEB_DIR, rel))
            if not full.startswith(os.path.realpath(WEB_DIR)) or not os.path.isfile(full):
                return self._send_bytes(404, b'Not found', 'text/plain')
            ctype, _ = mimetypes.guess_type(full)
            if full.endswith('.js'):
                ctype = 'text/javascript; charset=utf-8'
            elif full.endswith('.css'):
                ctype = 'text/css; charset=utf-8'
            elif full.endswith('.woff2'):
                ctype = 'font/woff2'
            elif not ctype:
                ctype = 'application/octet-stream'
            with open(full, 'rb') as f:
                cache = 'public, max-age=3600' if rel.startswith(('assets/', 'fonts/', 'lib/')) else 'no-store'
                return self._send_bytes(200, f.read(), ctype, cache=cache)

        def do_POST(self) -> None:
            parsed = urlparse(self.path)
            if not self._check_key(parsed):
                return self._send_json(403, {'ok': False, 'error': 'Invalid session key'})

            length = int(self.headers.get('Content-Length', '0') or '0')
            raw = self.rfile.read(min(length, 1024 * 256)) if length > 0 else b'{}'
            try:
                body = json.loads(raw.decode('utf-8')) if raw else {}
            except ValueError:
                body = {}

            p = parsed.path
            if p == '/api/connect':
                res = app.connect_pi(body.get('pi_host', ''), body.get('pi_ws', ''))
            elif p == '/api/disconnect':
                res = app.disconnect_pi()
            elif p == '/api/test_ssh':
                res = app.test_ssh(body.get('pi_host', ''))
            elif p == '/api/cleanup':
                res = app.cleanup_pi()
            elif p == '/api/start_race':
                res = app.start_race(body)
            elif p == '/api/start_camera':
                res = app.start_camera(body)
            elif p == '/api/start_manual':
                res = app.start_manual(body)
            elif p == '/api/stop':
                res = app.stop()
            elif p == '/api/estop':
                res = app.estop(bool(body.get('active', True)))
            elif p == '/api/arm':
                res = app.arm_manual(bool(body.get('armed', False)))
            elif p == '/api/teleop':
                res = app.teleop(float(body.get('v', 0.0)), float(body.get('w', 0.0)))
            elif p == '/api/goto':
                res = app.goto_pose(body)
            elif p == '/api/zero_origin':
                res = app.zero_origin()
            elif p == '/api/video':
                res = app.set_video(bool(body.get('enabled', False)))
            elif p == '/api/config':
                res = app.update_preview_config(body)
            elif p == '/api/fire_laser':
                res = app.fire_laser(body.get('target_id'))
            elif p == '/api/clear_scorecard':
                app.scorecard.clear()
                app.broadcast('scorecard', app.scorecard)
                res = {'ok': True}
            else:
                return self._send_json(404, {'ok': False, 'error': f'Unknown route {p}'})

            return self._send_json(200 if res.get('ok', True) else 400, res)

    return Handler


def _open_window(url: str) -> None:
    for browser in ('google-chrome', 'chromium', 'chromium-browser', 'microsoft-edge'):
        exe = shutil.which(browser)
        if exe:
            try:
                subprocess.Popen(
                    [exe, f'--app={url}', '--window-size=1480,920'],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                )
                return
            except Exception:
                pass
    webbrowser.open(url)


def main() -> int:
    parser = argparse.ArgumentParser(description='MCT443s AMR — Avengers: Doomsday 3D Command GUI')
    parser.add_argument('--demo', action='store_true', help='Run offline with built-in 4WD simulator')
    parser.add_argument('--speed', type=float, default=1.0, help='Demo simulation speed multiplier')
    parser.add_argument('--port', type=int, default=8765, help='Local HTTP port (0 = auto)')
    parser.add_argument('--no-window', action='store_true', help='Start server without opening browser')
    args = parser.parse_args()

    app = DoomsdayApp(demo=args.demo, speedup=args.speed)
    handler = _make_handler(app)
    try:
        server = ThreadingHTTPServer(('127.0.0.1', args.port), handler)
    except OSError:
        server = ThreadingHTTPServer(('127.0.0.1', 0), handler)

    port = server.server_address[1]
    url = f'http://127.0.0.1:{port}/'
    print(f'\n  ╔══════════════════════════════════════════════════════════╗')
    print(f'  ║  MCT443s AMR · AVENGERS: DOOMSDAY 3D COMMAND CENTER      ║')
    print(f'  ╚══════════════════════════════════════════════════════════╝')
    print(f'  Mode : {"DEMO SIMULATOR" if args.demo else f"LIVE PI ({app.pi_host})"}')
    print(f'  URL  : {url}')
    print(f'  Press Ctrl+C to shut down.\n', flush=True)

    if not args.no_window:
        threading.Timer(0.35, functools.partial(_open_window, url)).start()

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print('\nShutting down Doomsday Command Center...')
    finally:
        if app._backend is not None:
            app._backend.close()
        server.server_close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
