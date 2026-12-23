#!/usr/bin/env python3
"""On-Pi Zero-Wi-Fi-DDS Agent for the Avengers: Doomsday 3D AMR GUI.

Uploaded automatically to `~/.doomsday_gui/doomsday_pi_agent.py` on the Raspberry Pi 4.
Runs ROS 2 locally (`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`) so ZERO Wi-Fi DDS
traffic touches the wireless link during a 10 m race, while streaming lightweight 20 Hz
JSON telemetry + optional throttled BEV JPEG frames + real-time console logs over SSH
and accepting instant stdin JSON commands for:
  - Race launch (`ros2 launch amr_robot real.launch.py ...`)
  - Pre-Run Camera Check (`camera_node + lane_node`, motors OFF)
  - Manual Drive Bridge (`esp32_bridge + ekf + tof_calib + obstacle + goto_pose`)
  - Gated Manual Teleop (`/cmd_vel`), Go-To Pose (`/manual/goto_cmd`), and E-STOP (`/estop`)
  - Clean ROS 2 process-group teardown
"""

from __future__ import annotations

import base64
import json
import math
import os
import shlex
import signal
import subprocess
import sys
import threading
import time

HOME = os.path.expanduser('~')
WS = os.path.expanduser(os.environ.get('AMR_WS', '~/MCT443s-AMR-Project/ros2_ws'))
CFG_DIR = os.path.join(WS, 'src', 'amr_robot', 'config')

_KILL_PATTERN = (
    'ros2 launch|ros2 run|camera_node|esp32_bridge|control_node|lane_node|'
    'obstacle_node|tof_calib|encoder_filter|ekf_node|goto_pose_node|'
    'static_transform_publisher|robot_state_publisher|/task/active_lane'
)

_out_lock = threading.Lock()


def say(kind: str, **data) -> None:
    data['t'] = kind
    with _out_lock:
        try:
            sys.stdout.write(json.dumps(data, separators=(',', ':')) + '\n')
            sys.stdout.flush()
        except BrokenPipeError:
            os._exit(0)


def _finite(v) -> float | None:
    try:
        x = float(v)
        return round(x, 4) if math.isfinite(x) else None
    except (TypeError, ValueError):
        return None


def _quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _safe_kill_ros() -> None:
    cmd = (
        f'for _p in $(pgrep -f "{_KILL_PATTERN}" 2>/dev/null); do '
        '[ "$_p" = "$$" ] || [ "$_p" = "$PPID" ] && continue; '
        '_c=$(ps -p "$_p" -o comm= 2>/dev/null | tr -d " "); '
        'case "$_c" in bash|sh|sshd|ssh|python3) '
        'grep -qa "doomsday_pi_agent" "/proc/$_p/cmdline" 2>/dev/null && continue ;; esac; '
        'kill -INT "$_p" 2>/dev/null || true; done; sleep 0.5; '
        f'for _p in $(pgrep -f "{_KILL_PATTERN}" 2>/dev/null); do '
        '[ "$_p" = "$$" ] || [ "$_p" = "$PPID" ] && continue; '
        'grep -qa "doomsday_pi_agent" "/proc/$_p/cmdline" 2>/dev/null && continue; '
        'kill -9 "$_p" 2>/dev/null || true; done'
    )
    subprocess.run(['bash', '-lc', cmd], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


class PiAgent:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.proc: subprocess.Popen | None = None
        self.proc_kind: str = 'idle'
        self.data: dict = {}
        self.seq: int = 0
        self.video_enabled: bool = False
        self.last_video_sent: float = 0.0
        self.armed: bool = False
        self.teleop_v: float = 0.0
        self.teleop_w: float = 0.0
        self.estop_latched: bool = False
        self.ros_ready: bool = False

        self._node = None
        self._estop_pub = None
        self._goto_pub = None
        self._teleop_pub = None
        self._video_sub = None

    def _put(self, key: str, value) -> None:
        with self.lock:
            self.seq += 1
            self.data[key] = value
            self.data['_seq'] = self.seq
            self.data['_at'] = time.monotonic()

    def start_ros(self) -> None:
        try:
            import rclpy
            from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
            from geometry_msgs.msg import Twist
            from nav_msgs.msg import Odometry
            from sensor_msgs.msg import CompressedImage, Range
            from std_msgs.msg import Bool, Int8, String
            from amr_interfaces.msg import LaneState, ObstacleState
        except ImportError as exc:
            say('log', lines=[f'[PiAgent] ROS 2 Python import failed: {exc}'])
            return

        self._Twist = Twist
        self._Bool = Bool
        self._String = String
        self._CompressedImage = CompressedImage
        self._qos_mon = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        rclpy.init()
        node = rclpy.create_node('doomsday_pi_agent')
        self._node = node
        self._estop_pub = node.create_publisher(Bool, '/estop', 10)
        self._goto_pub = node.create_publisher(String, '/manual/goto_cmd', 10)

        def on_state(m: String):
            self._put('state', m.data)

        def on_active_lane(m: Int8):
            self._put('active_lane', int(m.data))

        def on_det_lane(m: Int8):
            self._put('detected_lane', int(m.data))

        def on_odom(m: Odometry):
            p, q, tw = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
            yaw = _quat_to_yaw(q.x, q.y, q.z, q.w)
            self._put('odom', {
                'x': _finite(p.x), 'y': _finite(p.y), 'th': _finite(yaw),
                'v': _finite(tw.linear.x), 'w': _finite(tw.angular.z),
            })

        def on_wheel(m: Odometry):
            with self.lock:
                has_ekf = 'odom' in self.data and (time.monotonic() - self.data.get('_ekf_at', 0.0)) < 0.5
            if has_ekf:
                return
            on_odom(m)

        def on_ekf(m: Odometry):
            with self.lock:
                self.data['_ekf_at'] = time.monotonic()
            on_odom(m)

        def on_lane(m: LaneState):
            self._put('lane', {
                'e_y': _finite(m.e_y),
                'e_psi': _finite(m.e_psi),
                'conf': _finite(m.confidence),
            })

        def on_obs(m: ObstacleState):
            self._put('obs', {
                'detected': bool(m.detected),
                'distance': _finite(m.distance),
            })

        def on_tof(m: Range):
            self._put('tof', _finite(m.range))

        def on_goto_status(m: String):
            try:
                st = json.loads(m.data)
            except Exception:
                st = {'status': m.data}
            self._put('goto', {
                'active': bool(st.get('active', False)),
                'status': str(st.get('status', 'Idle')),
                'goal': st.get('goal'),
            })

        node.create_subscription(String, '/control/state', on_state, self._qos_mon)
        node.create_subscription(Int8, '/task/active_lane', on_active_lane, self._qos_mon)
        node.create_subscription(Int8, '/perception/detected_lane', on_det_lane, self._qos_mon)
        node.create_subscription(Odometry, '/odometry/filtered', on_ekf, self._qos_mon)
        node.create_subscription(Odometry, '/wheel/odom_raw', on_wheel, self._qos_mon)
        node.create_subscription(LaneState, '/perception/lane_state', on_lane, self._qos_mon)
        node.create_subscription(ObstacleState, '/perception/obstacle_state', on_obs, self._qos_mon)
        node.create_subscription(Range, '/tof/range', on_tof, self._qos_mon)
        node.create_subscription(String, '/manual/goto_status', on_goto_status, self._qos_mon)

        node.create_timer(0.05, self._teleop_tick)
        self.ros_ready = True
        say('log', lines=['[PiAgent] Local ROS 2 subscriber online (Zero-Wi-Fi-DDS LOCALHOST mode).'])

        try:
            rclpy.spin(node)
        except Exception:
            pass

    def _on_video(self, msg) -> None:
        now = time.monotonic()
        if not self.video_enabled or (now - self.last_video_sent) < 0.14:
            return
        self.last_video_sent = now
        try:
            b64 = base64.b64encode(bytes(msg.data)).decode('ascii')
            say('frame', jpg=b64)
        except Exception:
            pass

    def set_video(self, enabled: bool) -> None:
        self.video_enabled = bool(enabled)
        if not self._node:
            return
        if enabled and self._video_sub is None:
            self._video_sub = self._node.create_subscription(
                self._CompressedImage, '/perception/debug_image/compressed', self._on_video, self._qos_mon
            )
        elif not enabled and self._video_sub is not None:
            try:
                self._node.destroy_subscription(self._video_sub)
            except Exception:
                pass
            self._video_sub = None

    def set_armed(self, armed: bool) -> None:
        with self.lock:
            self.armed = bool(armed)
            self.teleop_v = 0.0
            self.teleop_w = 0.0
        if not self._node:
            return
        if armed:
            if self._teleop_pub is None:
                self._teleop_pub = self._node.create_publisher(self._Twist, '/cmd_vel', 10)
        else:
            if self._teleop_pub is not None:
                try:
                    self._teleop_pub.publish(self._Twist())
                    self._node.destroy_publisher(self._teleop_pub)
                except Exception:
                    pass
                self._teleop_pub = None

    def _teleop_tick(self) -> None:
        with self.lock:
            armed = self.armed and not self.estop_latched and self.proc_kind == 'manual'
            v, w = self.teleop_v, self.teleop_w
        if armed and self._teleop_pub is not None and (v != 0.0 or w != 0.0):
            tw = self._Twist()
            tw.linear.x = float(v)
            tw.angular.z = float(w)
            self._teleop_pub.publish(tw)

    def publish_estop(self, active: bool) -> None:
        with self.lock:
            self.estop_latched = bool(active)
            if active:
                self.teleop_v = 0.0
                self.teleop_w = 0.0
        if self._estop_pub is not None:
            msg = self._Bool()
            msg.data = bool(active)
            for _ in range(3 if active else 1):
                self._estop_pub.publish(msg)
        if active and self._teleop_pub is not None:
            self._teleop_pub.publish(self._Twist())
        if active and self._goto_pub is not None:
            m = self._String()
            m.data = json.dumps({'cmd': 'cancel', 'reason': 'E-STOP'})
            self._goto_pub.publish(m)

    def send_goto(self, payload: dict) -> None:
        if self._goto_pub is not None:
            m = self._String()
            m.data = json.dumps(payload, separators=(',', ':'))
            self._goto_pub.publish(m)

    def stop_proc(self, kill_all: bool = False) -> None:
        self.set_armed(False)
        proc = self.proc
        self.proc = None
        if proc is not None and proc.poll() is None:
            for sig, wait in ((signal.SIGINT, 3.0), (signal.SIGTERM, 1.5), (signal.SIGKILL, 0.5)):
                try:
                    os.killpg(os.getpgid(proc.pid), sig)
                except ProcessLookupError:
                    break
                end = time.time() + wait
                while time.time() < end and proc.poll() is None:
                    time.sleep(0.08)
                if proc.poll() is not None:
                    break
        if kill_all:
            _safe_kill_ros()
        self.proc_kind = 'idle'
        say('proc', kind='idle', running=False)

    def _spawn(self, kind: str, shell_cmd: str) -> None:
        self.stop_proc(kill_all=True)
        with self.lock:
            self.data.clear()
        self.publish_estop(False)

        env = dict(os.environ, PYTHONUNBUFFERED='1', RCUTILS_COLORIZED_OUTPUT='0',
                   ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
        env.pop('ROS_STATIC_PEERS', None)

        full_sh = (
            'source /opt/ros/jazzy/setup.bash && '
            'if [ -f ~/camera_ws/install/setup.bash ]; then source ~/camera_ws/install/setup.bash; fi && '
            f'source {shlex.quote(WS)}/install/setup.bash && '
            f'{shell_cmd}'
        )
        proc = subprocess.Popen(
            ['bash', '-lc', full_sh],
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            env=env,
            start_new_session=True,
            text=True,
            bufsize=1,
        )
        self.proc = proc
        self.proc_kind = kind
        say('proc', kind=kind, running=True)

        def _pump():
            batch = []
            last_flush = time.monotonic()
            if proc.stdout is not None:
                for raw in proc.stdout:
                    line = raw.rstrip('\r\n')
                    if line:
                        batch.append(line)
                    if len(batch) >= 8 or (batch and time.monotonic() - last_flush > 0.12):
                        say('log', lines=batch)
                        batch = []
                        last_flush = time.monotonic()
            if batch:
                say('log', lines=batch)
            rc = proc.wait()
            if self.proc is proc:
                self.proc = None
                self.proc_kind = 'idle'
                self.set_armed(False)
                say('proc', kind='idle', running=False, rc=rc)

        threading.Thread(target=_pump, daemon=True).start()

    def start_race(self, cfg: dict) -> None:
        self.set_armed(False)
        self.set_video(bool(cfg.get('live_video', False)))
        task = int(cfg.get('task', 2))
        mode = str(cfg.get('mode', 'fast'))
        enable_sw = 'true' if task == 2 else 'false'
        dist = float(cfg.get('target_distance_m', 10.02))
        lane = int(cfg.get('active_lane', 0 if task == 2 else 1))
        det = float(cfg.get('obstacle_detect_dist_m', 0.90))
        clr = float(cfg.get('obstacle_clear_dist_m', 1.00))
        vc = float(cfg.get('v_cruise', 0.80 if mode == 'fast' else 0.55))
        vs = float(cfg.get('v_switch', 0.65 if mode == 'fast' else 0.36))
        cmd = (
            f'exec ros2 launch amr_robot real.launch.py '
            f'mode:={shlex.quote(mode)} enable_lane_switch:={enable_sw} '
            f'target_distance_m:={dist:.2f} active_lane:={lane} '
            f'obstacle_detect_dist_m:={det:.2f} obstacle_clear_dist_m:={clr:.2f} '
            f'v_cruise:={vc:.2f} v_switch:={vs:.2f}'
        )
        say('log', lines=[f'[Pi] Launching {cmd}'])
        self._spawn('race', cmd)

    def start_camera(self, cfg: dict) -> None:
        self.set_armed(False)
        self.set_video(True)
        task = int(cfg.get('task', 2))
        track_lanes = 0 if task == 2 else 1
        bev_y = 0.42 if task == 2 else 0.36
        lane = int(cfg.get('active_lane', 0 if task == 2 else 1))
        cmd = (
            f'CFG_DIR={shlex.quote(CFG_DIR)} && '
            "trap 'kill 0' INT TERM EXIT; "
            'ros2 run camera_ros camera_node --ros-args -r __node:=camera '
            '-p width:=320 -p height:=240 -p format:=RGB888 '
            '-p FrameDurationLimits:="[33333, 33333]" '
            '-p camera_info_url:="file://${CFG_DIR}/camera_calib.yaml" '
            '-r ~/image_raw:=/camera/image_raw -r ~/camera_info:=/camera/camera_info & '
            f'ros2 topic pub -r 2 /task/active_lane std_msgs/msg/Int8 "{{data: {lane}}}" >/dev/null 2>&1 & '
            f'ros2 run amr_robot lane_node --ros-args --params-file "${{CFG_DIR}}/lane_vision.yaml" '
            f'-p track_lanes:={track_lanes} -p bev_y_half_m:={bev_y}'
        )
        say('log', lines=['[Pi] Starting Pre-Run Camera Check (motors OFF)...'])
        self._spawn('camera', cmd)

    def start_manual(self, cfg: dict) -> None:
        self.set_video(False)
        det = float(cfg.get('tof_guard_m', 0.35))
        clr = min(1.30, det + 0.10)
        cmd = (
            f'CFG_DIR={shlex.quote(CFG_DIR)} && '
            "trap 'kill 0' INT TERM EXIT; "
            'ros2 run tf2_ros static_transform_publisher --frame-id base_footprint --child-frame-id imu_link >/dev/null 2>&1 & '
            'ros2 run amr_robot encoder_filter_node --mode filter '
            '--input-topic /wheel/odom_unfiltered --output-topic /wheel/odom_raw '
            '--yaml "${CFG_DIR}/encoder_calib.yaml" --ros-args -p publish_tf:=false & '
            'ros2 run amr_robot tof_calib_node --mode apply --yaml "${CFG_DIR}/tof_calib.yaml" & '
            f'ros2 run amr_robot obstacle_node --ros-args -p detect_distance_m:={det:.2f} '
            f'-p clear_distance_m:={clr:.2f} -p confirm_samples:=7 & '
            'ros2 run robot_localization ekf_node --ros-args -r __node:=ekf_filter_node '
            '--params-file "${CFG_DIR}/ekf.yaml" & '
            'ros2 run amr_robot goto_pose_node & '
            'ros2 run amr_robot esp32_bridge_node --ros-args -p odom_topic:=/wheel/odom_unfiltered '
            '-p tof_topic:=/tof/range_raw -p publish_tf:=false'
        )
        say('log', lines=['[Pi] Starting Manual Bridge (ESP32 + EKF + ToF + Go-To Pose; autonomy OFF)...'])
        self._spawn('manual', cmd)

    def handle_stdin(self) -> None:
        for raw in sys.stdin:
            raw = raw.strip()
            if not raw:
                continue
            try:
                cmd = json.loads(raw)
            except ValueError:
                continue
            op = cmd.get('op')
            if op == 'start_race':
                self.start_race(cmd.get('cfg', {}))
            elif op == 'start_camera':
                self.start_camera(cmd.get('cfg', {}))
            elif op == 'start_manual':
                self.start_manual(cmd.get('cfg', {}))
            elif op == 'stop':
                self.stop_proc(kill_all=bool(cmd.get('kill_all', False)))
            elif op == 'estop':
                self.publish_estop(bool(cmd.get('active', True)))
            elif op == 'arm':
                self.set_armed(bool(cmd.get('armed', False)))
            elif op == 'teleop':
                with self.lock:
                    self.teleop_v = float(cmd.get('v', 0.0))
                    self.teleop_w = float(cmd.get('w', 0.0))
                if self._teleop_pub is not None and self.armed and not self.estop_latched:
                    tw = self._Twist()
                    tw.linear.x = self.teleop_v
                    tw.angular.z = self.teleop_w
                    self._teleop_pub.publish(tw)
            elif op == 'goto':
                self.send_goto(cmd.get('payload', {}))
            elif op == 'video':
                self.set_video(bool(cmd.get('enabled', False)))
            elif op == 'cleanup':
                self.stop_proc(kill_all=True)
                say('log', lines=['[Pi] Remote ROS 2 cleanup complete.'])

    def run(self) -> None:
        say('hello', workspace=WS, host=os.uname().nodename)
        threading.Thread(target=self.start_ros, daemon=True).start()
        threading.Thread(target=self.handle_stdin, daemon=True).start()

        last_seq = 0
        last_beat = time.monotonic()
        while True:
            now = time.monotonic()
            with self.lock:
                seq = self.data.get('_seq', 0)
                if seq != last_seq:
                    snap = {k: v for k, v in self.data.items() if not k.startswith('_')}
                    last_seq = seq
                else:
                    snap = None
            if snap:
                say('data', **snap)
                last_beat = now
            elif now - last_beat > 1.2:
                say('here')
                last_beat = now
            time.sleep(0.05)


if __name__ == '__main__':
    try:
        PiAgent().run()
    except (KeyboardInterrupt, BrokenPipeError):
        os._exit(0)
