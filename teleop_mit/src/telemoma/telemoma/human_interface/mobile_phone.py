import os
import re
import socket
import struct
import numpy as np

import time
import threading
from typing import Dict
from scipy.spatial.transform import Rotation
from telemoma.human_interface.teleop_core import BaseTeleopInterface, TeleopAction, TeleopObservation
from telemoma.utils.general_utils import run_threaded_command

_SEQ_RE = re.compile(r'^<seq:(\d+)>\s*')
_BRACKET_RE = re.compile(r'\[[^\]]*\]\s*')

BUFFER_SIZE = 4096
# Jitter buffer: the robot follows the phone's pose from a short delay ago, placed on the
# phone's own frame clock (seq / ARKIT_FPS) and interpolated, so network gaps/bursts don't reach
# the target. PLAYOUT_DELAY_SEC is the starting delay; 0 = old behavior (newest packet as it arrives).
PLAYOUT_DELAY_SEC = 0.035
ARKIT_FPS = 60.0              # nominal; the real frame rate is measured from arrivals
# The delay then sizes itself to the connection: it covers PLAYOUT_JITTER_PCT of packet lateness
# seen over the last PLAYOUT_JITTER_WINDOW_SEC. A steady delay feels fine, a changing one doesn't,
# so it grows at most PLAYOUT_DELAY_GROW s per s (robot runs ~5% slow meanwhile) and shrinks slower.
PLAYOUT_DELAY_MIN = 0.020
PLAYOUT_DELAY_MAX = 0.150
PLAYOUT_JITTER_PCT = 95
PLAYOUT_JITTER_WINDOW_SEC = 10.0
PLAYOUT_DELAY_GROW = 0.05
PLAYOUT_DELAY_SHRINK = 0.01
# After a WiFi stall the robot holds, then replays the missed motion along the hand's path at up
# to PLAYOUT_CATCHUP_MAX x speed (closing the gap with time constant PLAYOUT_CATCHUP_TAU) instead
# of jumping to where the hand is now.
PLAYOUT_CATCHUP_MAX = 2.0
PLAYOUT_CATCHUP_TAU = 0.25
PLAYOUT_SLOW_RATE = 0.95      # when ahead of schedule, run at most 5% slow (never backwards)
# A freeze longer than this is not replayed (the motion would arrive too late to be useful): the
# robot stays where it stopped and re-anchors to the phone's current pose, like lifting a mouse.
# Freeze packets are also left out of the jitter estimate so they don't inflate the delay.
PLAYOUT_RESYNC_GAP_SEC = 0.2
# ARKit sometimes loses tracking briefly (fast motion, poor light) and comes back with its world
# shifted: the phone "teleports". A pose change faster than a hand can move, or a big change across
# frames the phone itself dropped, is treated like a freeze: re-anchor instead of following it.
TRACKING_JUMP_SPEED = 3.0         # m/s
TRACKING_JUMP_ANG_SPEED = 20.0    # rad/s
TRACKING_JUMP_AFTER_DROP = (0.05, 0.5)  # m, rad across a gap of more than 3 dropped frames
# Per-run packet timing log for replaying real sessions offline; None = off. Logs both when each
# packet reached the laptop (kernel timestamp) and when this process read it, to tell network
# delays apart from this process being too busy to read.
PACKET_LOG_DIR = os.path.join(os.environ.get('TELEOP_LOG_ROOT', '~/ros2_ws/logs'), 'packets')
SO_TIMESTAMPNS = 35           # Linux socket option (not exposed by name in Python's socket module)
STABLE_START_WINDOW_SEC = 0.5
STABLE_START_STILLNESS_SEC = 0.15
STABLE_START_MAX_GAP_SEC = 0.20
STABLE_START_MAX_POS_STEP = 0.12
STABLE_START_MAX_ROT_STEP = np.deg2rad(45.0)
STABLE_START_MAX_SPEED = 0.75
STABLE_START_MAX_ANGULAR_SPEED = np.deg2rad(90.0)
CONTROL_MODE_PRESETS = {
    'Beginner': {
        'position_gain': 0.35,
        'rotation_gain': 0.35,
        'position_deadband': 0.004,
        'rotation_deadband': np.deg2rad(2.0),
        'max_pos_speed': 1.00,
        'max_rot_speed': 5.0,
    },
    'Intermediate': {
        'position_gain': 0.50,
        'rotation_gain': 0.50,
        'position_deadband': 0.003,
        'rotation_deadband': np.deg2rad(1.5),
        'max_pos_speed': 1.60,
        'max_rot_speed': 8.0,
    },
    'Expert': {
        'position_gain': 0.70,
        'rotation_gain': 0.75,
        'position_deadband': 0.002,
        'rotation_deadband': np.deg2rad(1.0),
        'max_pos_speed': 2.30,
        'max_rot_speed': 11.0,
    },
    'Pro': {
        'position_gain': 1.00,
        'rotation_gain': 1.00,
        'position_deadband': 0.001,
        'rotation_deadband': np.deg2rad(0.5),
        'max_pos_speed': 3.00,
        'max_rot_speed': 14.0,
    },
}
DEFAULT_CONTROL_MODE = 'Intermediate'


def _kernel_arrival(ancdata):
    """When the packet reached the laptop's network stack (vs. when Python got to read it)."""
    for level, kind, data in ancdata:
        if level == socket.SOL_SOCKET and kind == SO_TIMESTAMPNS and len(data) >= 16:
            sec, nsec = struct.unpack('qq', data[:16])
            return sec + nsec * 1e-9
    return None


def _soft_deadband(vec, width):
    """Zero inside the deadband, then grows continuously from zero (no snap at the edge)."""
    norm = np.linalg.norm(vec)
    if norm <= width:
        return np.zeros_like(vec)
    return vec * (norm - width) / norm


class iPhoneReader:

    def __init__(self, address, port) -> None:
        self.ADDRESS = address
        self.PORT = port

        self.running = True

        self.socket = {
            'right': None,
            'left': None,
        }

        self._queue = {'right': [], 'left': []}
        self.latest_pose = {'right': None, 'left': None}
        self.pose_history = {'right': [], 'left': []}
        self._highest_seq = {'right': -1, 'left': -1}
        self._playout_render = {'right': None, 'left': None}
        self._playout_last_call = {'right': None, 'left': None}
        self._playout_delay = {'right': None, 'left': None}
        self._frame_arrivals = {'right': [], 'left': []}   # (arrival time, seq) for the jitter window
        self._prev_newest_arrival = {'right': None, 'left': None}
        self.resync_count = {'right': 0, 'left': 0}
        self.last_resync_reason = {'right': '', 'left': ''}
        self._packet_log = None
        if PACKET_LOG_DIR:
            log_dir = os.path.expanduser(PACKET_LOG_DIR)
            os.makedirs(log_dir, exist_ok=True)
            path = os.path.join(log_dir, time.strftime('packets_%Y%m%d_%H%M%S') + f'_{os.getpid()}.csv')
            self._packet_log = open(path, 'w')
            self._packet_log.write('kernel_arrival,read_time,side,seq,command\n')
            print(f'Logging packet timing to {path}')
        self._lock = threading.Lock()

        self.stats = {
            side: {'total': 0, 'bad': 0, 'last_recv': None, 'max_gap': 0.0,
                   'burst_count': 0, 'burst_size': 0, 'max_burst': 0}
            for side in ['right', 'left']
        }
        self._burst_window = 0.010
        self._stats_last_print = time.time()
        self.freeze_threshold = 0.5
        self.connected = {'right': False, 'left': False}
        self.disconnect_threshold = 2.0

        self._recv_threads = []
        for side in ['right', 'left']:
            if self.PORT[side] is None:
                continue
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.settimeout(0.5)
            try:
                sock.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMPNS, 1)
            except OSError:
                pass   # not Linux: kernel_arrival is logged empty
            sock.bind((self.ADDRESS, self.PORT[side]))
            self.socket[side] = sock
            print(f'Listening for {side} iPhone on UDP port {self.PORT[side]}')
            t = threading.Thread(target=self._recv_loop, args=(side,), daemon=True)
            t.start()
            self._recv_threads.append(t)

    def _recv_loop(self, side):
        while self.running:
            try:
                data, ancdata, _, _ = self.socket[side].recvmsg(BUFFER_SIZE, socket.CMSG_SPACE(16))
            except socket.timeout:   # must come before OSError, which it subclasses
                if self.connected[side] and self.stats[side]['last_recv'] is not None:
                    if time.time() - self.stats[side]['last_recv'] > self.disconnect_threshold:
                        print(f'[DISCONNECTED] {side} iPhone disconnected')
                        self.connected[side] = False
                continue
            except OSError:
                continue

            now = time.time()
            kernel_t = _kernel_arrival(ancdata)
            if self.stats[side]['last_recv'] is not None:
                gap = now - self.stats[side]['last_recv']
                if gap > self.freeze_threshold:
                    print(f'[FREEZE] {side}: {gap:.3f}s gap between packets')
                if gap > self.stats[side]['max_gap']:
                    self.stats[side]['max_gap'] = gap
                if gap < self._burst_window:
                    self.stats[side]['burst_size'] += 1
                else:
                    if self.stats[side]['burst_size'] > 1:
                        self.stats[side]['burst_count'] += 1
                        if self.stats[side]['burst_size'] > self.stats[side]['max_burst']:
                            self.stats[side]['max_burst'] = self.stats[side]['burst_size']
                    self.stats[side]['burst_size'] = 1
            else:
                self.stats[side]['burst_size'] = 1

            if not self.connected[side]:
                print(f'[CONNECTED] {side} iPhone connected')
                self.connected[side] = True
            self.stats[side]['last_recv'] = now
            self.stats[side]['total'] += 1

            text = data.decode('utf8')
            m = _SEQ_RE.match(text)
            seq = int(m.group(1)) if m else None
            if self._packet_log is not None:
                command = _BRACKET_RE.sub('', _SEQ_RE.sub('', text)).split(' ', 1)[0]
                kernel = f'{kernel_t:.6f}' if kernel_t is not None else ''
                self._packet_log.write(
                    f'{kernel},{now:.6f},{side},{"" if seq is None else seq},{command}\n')
            if m:
                if '<Start>' in text:
                    self._highest_seq[side] = seq
                elif seq < self._highest_seq[side]:
                    self.stats[side]['bad'] += 1
                    continue
                else:
                    self._highest_seq[side] = seq

            parsed = self._parse(text, side)
            if parsed is not None:
                with self._lock:
                    self._queue[side].append((now, parsed))
                    if parsed['command'] in ['<Idle>', '<Start>', '<Track>', '<End>']:
                        self.latest_pose[side] = (now, parsed['pos'].copy(), parsed['quat'].copy())
                        history = self.pose_history[side]
                        last_seq = history[-1][3] if history else None
                        if seq is not None and last_seq is not None and seq < last_seq:
                            # App restarted (seq went backwards): old frame clock is meaningless
                            history.clear()
                            self._frame_arrivals[side].clear()
                            self._playout_render[side] = None
                        if seq is None or last_seq is None or seq != last_seq:
                            if seq is not None and last_seq is not None and history and \
                                    self._is_tracking_jump(history[-1], parsed, seq):
                                history.clear()
                                self._playout_render[side] = None
                                self.resync_count[side] += 1
                                self.last_resync_reason[side] = 'phone tracking jump'
                            history.append((now, parsed['pos'].copy(), parsed['quat'].copy(), seq))
                            if seq is not None:
                                arrivals = self._frame_arrivals[side]
                                arrivals.append((now, seq))
                                while arrivals[0][0] < now - PLAYOUT_JITTER_WINDOW_SEC:
                                    arrivals.pop(0)
                        cutoff = now - 2.0
                        self.pose_history[side] = [
                            item for item in self.pose_history[side] if item[0] >= cutoff
                        ]

            if time.time() - self._stats_last_print >= 5.0:
                if self._packet_log is not None:
                    self._packet_log.flush()
                for s in ['right', 'left']:
                    st = self.stats[s]
                    if st['total'] > 0:
                        print(f'[STATS] {s}: {st["total"]} pkts | {st["bad"]} bad | '
                              f'max gap {st["max_gap"]:.3f}s | '
                              f'bursts {st["burst_count"]} | max burst {st["max_burst"]}')
                self._stats_last_print = time.time()

    def _parse(self, data_strings, side):
        # Strip <seq:N> prefix and any [trackingState] tokens
        data_strings = _SEQ_RE.sub('', data_strings)
        data_strings = _BRACKET_RE.sub('', data_strings).strip()
        if '<' in data_strings[1:]:
            if '<Start>' in data_strings[0:]:
                idx = data_strings[1:].find('<') + 1
                data_strings = data_strings[:idx]
                print("Start Detected:" + data_strings)
            else:
                idx = data_strings[1:].rfind('<') + 1
                data_strings = data_strings[idx:]
        parts = data_strings.split(' ')
        command = parts[0]
        try:
            params = np.array([float(s) for s in parts[1:]])
            return dict(
                command=command,
                pos=params[:3] if command in ['<Idle>', '<Start>', '<Track>', '<End>'] else np.zeros(3),
                quat=np.r_[params[4:7], params[3]] if command in ['<Idle>', '<Start>', '<Track>', '<End>'] else np.r_[np.zeros(3), 1],
            )
        except ValueError:
            self.stats[side]['bad'] += 1
            print(f'[BAD PKT] {side}: Failed to parse: {parts}')
        except IndexError as e:
            self.stats[side]['bad'] += 1
            print(f'[BAD PKT] {side}: IndexError: {e}')
        return None

    def get_pose(self):
        result = {'right': [], 'left': []}
        with self._lock:
            for side in ['right', 'left']:
                result[side] = self._queue[side]
                self._queue[side] = []
        return result, ""

    def get_playout_pose(self, side, delay=PLAYOUT_DELAY_SEC):
        """Jitter-buffered pose, same (arrival_time, pos, quat) shape as latest_pose.

        Each frame is placed on the phone's own frame clock (seq), not its arrival time.
        A playout clock (in frames) renders a delay behind the least-delayed recent packet,
        interpolating between the two bracketing frames. It never runs past the newest frame
        (hold during a stall); after a short stall it runs fast to catch up, after a freeze
        longer than PLAYOUT_RESYNC_GAP_SEC it skips to the present and bumps resync_count.
        `delay` is the starting delay; it then adapts slowly to the connection's jitter.
        """
        with self._lock:
            latest = self.latest_pose[side]
            history = [h for h in self.pose_history[side] if h[3] is not None]
            arrivals = np.array(self._frame_arrivals[side], dtype=float)
        if latest is None or delay <= 0 or len(history) < 2 or len(arrivals) < 2:
            return latest

        t_arrive, frame = arrivals[:, 0], arrivals[:, 1]
        period = self._frame_period(frame, t_arrive)
        now = time.time()
        last_call = self._playout_last_call[side]
        elapsed = max(now - last_call, 0.0) if last_call is not None else 0.0

        lateness = t_arrive - frame * period
        best = int(np.argmin(lateness))
        excess = lateness - lateness[best]
        normal = excess[excess < PLAYOUT_RESYNC_GAP_SEC]   # freezes are resynced, not buffered
        wanted = np.clip(np.percentile(normal if len(normal) else excess, PLAYOUT_JITTER_PCT),
                         PLAYOUT_DELAY_MIN, PLAYOUT_DELAY_MAX)
        current = self._playout_delay[side]
        if current is None:
            current = float(np.clip(delay, PLAYOUT_DELAY_MIN, PLAYOUT_DELAY_MAX))
        current += float(np.clip(wanted - current,
                                 -PLAYOUT_DELAY_SHRINK * elapsed, PLAYOUT_DELAY_GROW * elapsed))
        self._playout_delay[side] = current

        # The frame whose best-case arrival time is `current` seconds ago
        goal = frame[best] + (now - current - t_arrive[best]) / period
        render = self._playout_render[side]
        prev_newest = self._prev_newest_arrival[side]
        self._prev_newest_arrival[side] = latest[0]
        freeze_gap = latest[0] - prev_newest if prev_newest is not None else 0.0
        if freeze_gap > PLAYOUT_RESYNC_GAP_SEC:
            # Too late to replay: skip to the present; the policy re-anchors on resync_count
            self.resync_count[side] += 1
            self.last_resync_reason[side] = f'{freeze_gap:.2f}s network freeze'
            render = goal
        elif render is None or last_call is None:
            render = goal
        else:
            rate = np.clip(1.0 + (goal - render) * period / PLAYOUT_CATCHUP_TAU,
                           PLAYOUT_SLOW_RATE, PLAYOUT_CATCHUP_MAX)
            render += rate * elapsed / period
        frames = np.array([h[3] for h in history], dtype=float)
        render = float(np.clip(render, frames[0], frames[-1]))
        self._playout_render[side] = render
        self._playout_last_call[side] = now

        if render >= frames[-1]:
            _, pos, quat, _ = history[-1]
        elif render <= frames[0]:
            _, pos, quat, _ = history[0]
        else:
            i = int(np.searchsorted(frames, render))
            a = (render - frames[i - 1]) / (frames[i] - frames[i - 1])
            pos = (1.0 - a) * history[i - 1][1] + a * history[i][1]
            r0 = Rotation.from_quat(history[i - 1][2])
            r1 = Rotation.from_quat(history[i][2])
            quat = (r0 * Rotation.from_rotvec(a * (r0.inv() * r1).as_rotvec())).as_quat()
        return (latest[0], pos, quat)

    @staticmethod
    def _is_tracking_jump(prev, parsed, seq):
        _, p0, q0, s0 = prev
        frames = max(seq - s0, 1)
        dt = frames / ARKIT_FPS
        dpos = np.linalg.norm(parsed['pos'] - p0)
        drot = (Rotation.from_quat(q0).inv() * Rotation.from_quat(parsed['quat'])).magnitude()
        if dpos / dt > TRACKING_JUMP_SPEED or drot / dt > TRACKING_JUMP_ANG_SPEED:
            return True
        max_pos, max_rot = TRACKING_JUMP_AFTER_DROP
        return frames > 4 and (dpos > max_pos or drot > max_rot)

    @staticmethod
    def _frame_period(frame, t_arrive):
        """Phone frame period from the least-delayed packets (ARKit may run at e.g. 59.94 fps)."""
        nominal = 1.0 / ARKIT_FPS
        t = frame * nominal
        if t[-1] - t[0] < 2.0:
            return nominal
        lateness = t_arrive - t
        first_half = t < (t[0] + t[-1]) / 2
        i = int(np.argmin(np.where(first_half, lateness, np.inf)))
        j = int(np.argmin(np.where(first_half, np.inf, lateness)))
        drift = (lateness[j] - lateness[i]) / (t[j] - t[i])
        return nominal * (1.0 + float(np.clip(drift, -0.005, 0.005)))

    def stop(self):
        self.running = False
        for side in ['right', 'left']:
            if self.socket[side] is None:
                continue
            self.socket[side].close()
            print("Socket Closed")
        if self._packet_log is not None:
            self._packet_log.close()


class MobilePhonePolicy(BaseTeleopInterface):
    def __init__(self, address: str, port: Dict[str, int] = None,
                 coordinate_change: np.ndarray = None, rot_matrix: np.ndarray = None) -> None:

        self.running = True
        self.control_mode = DEFAULT_CONTROL_MODE
        self.pending_control_mode = None
        self._apply_control_mode(DEFAULT_CONTROL_MODE, announce=False)
        self.coordinate_change = coordinate_change if coordinate_change is not None else np.eye(3)
        self.rot_matrix = rot_matrix if rot_matrix is not None else np.eye(3)

        self.target_gripper = {'right': 1, 'left': 1}
        self.rot_locked = {'right': False, 'left': False}
        self.experiment_running = False
        self._state_lock = threading.Lock()
        self._seen_resyncs = {'right': 0, 'left': 0}

        self.phone_reader = iPhoneReader(address, port)
        self.reset_state()

    def _apply_control_mode(self, mode, announce=True):
        preset = CONTROL_MODE_PRESETS.get(mode)
        if preset is None:
            print(f'[CONTROL MODE] Ignoring unknown mode: {mode}')
            return False
        self.control_mode = mode
        self.position_gain = preset['position_gain']
        self.rotation_gain = preset['rotation_gain']
        self.position_deadband = preset['position_deadband']
        self.rotation_deadband = preset['rotation_deadband']
        self.max_pos_speed = preset['max_pos_speed']
        self.max_rot_speed = preset['max_rot_speed']
        if announce:
            print(
                f'[CONTROL MODE] {mode}: '
                f'pos_gain={self.position_gain:.2f} rot_gain={self.rotation_gain:.2f} '
                f'pos_deadband={self.position_deadband * 1000:.1f}mm '
                f'rot_deadband={np.rad2deg(self.rotation_deadband):.1f}deg '
                f'max_pos_speed={self.max_pos_speed:.2f}m/s '
                f'max_rot_speed={np.rad2deg(self.max_rot_speed):.0f}deg/s'
            )
        return True

    def _extract_control_mode(self, command):
        prefix = '<ControlMode:'
        if not command.startswith(prefix) or not command.endswith('>'):
            return None
        return command[len(prefix):-1]

    def start(self):
        run_threaded_command(self._update_internal_state)

    def stop(self):
        self.running = False
        self.phone_reader.stop()

    def reset_state(self) -> None:
        self._state = {
            side: {
                "pos": None,
                "quat": None,
                "vel": None,
                "last_packet_time": None,
                "movement_enabled": False,
                "controller_on": True,
                "prev_gripper": False,
                "gripper_toggle": False,
                "command": None,
                "needs_fresh_start_after_reset": False,
            }
            for side in ['right', 'left']
        }
        self._state['buttons'] = {}

        self.reset_origin = {'right': False, 'left': False}
        self.robot_origin = {'right': None, 'left': None}
        self.phone_origin = {'right': None, 'left': None}
        self._last_target = {'right': None, 'left': None}

    def _stable_start_ok(self, side):
        now = time.time()
        with self.phone_reader._lock:
            history = list(self.phone_reader.pose_history[side])
        warmup_history = [item for item in history if now - item[0] <= STABLE_START_WINDOW_SEC]
        if len(warmup_history) < 3:
            return False, "not enough recent pose frames"

        warmup_times = np.array([item[0] for item in warmup_history])
        gaps = np.diff(warmup_times)
        if len(gaps) == 0 or np.max(gaps) > STABLE_START_MAX_GAP_SEC:
            max_gap = float(np.max(gaps)) if len(gaps) else 0.0
            return False, f"packet gap {max_gap * 1000:.0f}ms"

        still_history = [item for item in warmup_history if now - item[0] <= STABLE_START_STILLNESS_SEC]
        if len(still_history) < 3:
            return False, "not enough stillness frames"

        times = np.array([item[0] for item in still_history])
        positions = np.array([item[1] for item in still_history])
        quats = [item[2] for item in still_history]

        pos_steps = np.linalg.norm(np.diff(positions, axis=0), axis=1)
        if len(pos_steps) and np.max(pos_steps) > STABLE_START_MAX_POS_STEP:
            return False, f"pose jump {np.max(pos_steps) * 1000:.0f}mm"

        rot_steps = []
        for q_prev, q_cur in zip(quats[:-1], quats[1:]):
            rot_steps.append((Rotation.from_quat(q_prev).inv() * Rotation.from_quat(q_cur)).magnitude())
        if rot_steps and max(rot_steps) > STABLE_START_MAX_ROT_STEP:
            return False, f"rotation jump {np.rad2deg(max(rot_steps)):.1f}deg"

        duration = times[-1] - times[0]
        if duration <= 0:
            return False, "zero pose window"
        phone_speed = np.linalg.norm(positions[-1] - positions[0]) / duration
        if phone_speed > STABLE_START_MAX_SPEED:
            return False, f"phone moving {phone_speed:.2f}m/s"

        if len(quats) >= 2:
            angular_delta = (Rotation.from_quat(quats[0]).inv() * Rotation.from_quat(quats[-1])).magnitude()
            angular_speed = angular_delta / duration
            if angular_speed > STABLE_START_MAX_ANGULAR_SPEED:
                return False, f"phone rotating {np.rad2deg(angular_speed):.0f}deg/s"

        return True, f"stable {duration:.2f}s"

    def _update_internal_state(self):
        while self.running:
            time.sleep(0.002)
            try:
                packets_by_side, _ = self.phone_reader.get_pose()
                for side in ['right', 'left']:
                    pkts = packets_by_side[side]
                    if not pkts:
                        continue

                    with self._state_lock:
                        self._state[side]["controller_on"] = True

                    start_rejected = False
                    for _, pkt in pkts:
                        cmd = pkt['command']
                        if cmd == '<ExpStart>':
                            if not self.experiment_running:
                                self.experiment_running = True
                                print('[EXPERIMENT] Started')
                        elif cmd == '<ExpStop>':
                            if self.experiment_running:
                                self.experiment_running = False
                                print('[EXPERIMENT] Stopped')
                        elif cmd in ['<End>', '<Idle>']:
                            with self._state_lock:
                                self._state[side]["movement_enabled"] = False
                                self._state[side]['command'] = None
                                self._state[side]['vel'] = None
                                self._state[side]['last_packet_time'] = None
                        elif cmd == '<Gripper>':
                            with self._state_lock:
                                self._state[side]["gripper_toggle"] = True
                        elif cmd == '<LockRot>':
                            self.rot_locked[side] = not self.rot_locked[side]
                            print(f'[ROT LOCK] {side}: {"locked" if self.rot_locked[side] else "unlocked"}')
                        elif self._extract_control_mode(cmd) is not None:
                            mode = self._extract_control_mode(cmd)
                            with self._state_lock:
                                active = self._state[side]["movement_enabled"]
                            if active:
                                self.pending_control_mode = mode
                                print(f'[CONTROL MODE] Queued {mode}; will apply on next <Start>')
                            else:
                                self._apply_control_mode(mode)
                        elif cmd == '<Reset>':
                            with self._state_lock:
                                self._state[side]['pos'] = None
                                self._state[side]['quat'] = None
                                self._state[side]['vel'] = None
                                self._state[side]['last_packet_time'] = None
                                self._state[side]['movement_enabled'] = False
                                self._state[side]['command'] = '<Reset>'
                                self._state[side]['needs_fresh_start_after_reset'] = True
                            with self.phone_reader._lock:
                                self.phone_reader.latest_pose[side] = None
                            self.robot_origin[side] = None
                            self.phone_origin[side] = None
                            self.reset_origin[side] = False
                            self.rot_locked[side] = False
                            print(f'[RESET] {side}: motion disabled until fresh <Start>')
                            break
                        elif cmd == '<Start>':
                            ok, reason = self._stable_start_ok(side)
                            if not ok:
                                with self._state_lock:
                                    self._state[side]["movement_enabled"] = False
                                    self._state[side]['command'] = None
                                    self._state[side]['pos'] = None
                                    self._state[side]['quat'] = None
                                    self._state[side]['vel'] = None
                                self.robot_origin[side] = None
                                self.phone_origin[side] = None
                                self.reset_origin[side] = False
                                print(f'[START REJECTED] {side}: {reason}')
                                start_rejected = True
                                break
                            print(f'[START ACCEPTED] {side}: {reason}')
                            if self.pending_control_mode is not None:
                                self._apply_control_mode(self.pending_control_mode)
                                self.pending_control_mode = None
                            with self._state_lock:
                                if self._state[side]['needs_fresh_start_after_reset']:
                                    print(f'[RESET] {side}: fresh <Start> received; motion re-enabled')
                                self._state[side]['needs_fresh_start_after_reset'] = False
                            self.reset_origin[side] = True

                    if start_rejected:
                        continue

                    last_t, last_pkt = pkts[-1]
                    command = last_pkt['command']
                    pos = last_pkt['pos']
                    quat = last_pkt['quat']

                    if (command in ['<Idle>', '<ExpStart>', '<ExpStop>']
                            or self._extract_control_mode(command) is not None):
                        continue

                    with self._state_lock:
                        waiting_for_start = self._state[side]['needs_fresh_start_after_reset']
                        reset_pending = self._state[side]['command'] == '<Reset>'

                    if reset_pending:
                        continue

                    if waiting_for_start and command != '<Start>':
                        with self._state_lock:
                            self._state[side]["movement_enabled"] = False
                            self._state[side]['command'] = None
                        continue

                    with self._state_lock:
                        prev_pos = self._state[side]['pos']
                        prev_t = self._state[side]['last_packet_time']
                    if (command == '<Track>'
                            and prev_pos is not None
                            and prev_t is not None
                            and last_t - prev_t > 0.005):
                        vel = (pos - prev_pos) / (last_t - prev_t)
                    else:
                        vel = None

                    if command in ['<Start>', '<End>', '<Reset>']:
                        vel = None

                    with self._state_lock:
                        self._state[side]['vel'] = vel
                        self._state[side]['last_packet_time'] = last_t
                        self._state[side]["movement_enabled"] = command in ['<Start>', '<Track>']
                        self._state[side]['command'] = command
                        if command in ['<Start>', '<Track>', '<End>']:
                            self._state[side]['pos'] = pos
                            self._state[side]['quat'] = quat

            except ValueError as e:
                print(e)
            except IndexError as e:
                print(e)

    def _calculate_action(self, robot_obs: Dict[str, np.ndarray], side: str) -> np.ndarray:
        with self._state_lock:
            gripper_toggle = self._state[side]["gripper_toggle"]
            movement_enabled = self._state[side]["movement_enabled"]
            command = self._state[side]["command"]
            waiting_for_start = self._state[side]["needs_fresh_start_after_reset"]
            self._state[side]["gripper_toggle"] = False
        if gripper_toggle:
            # Act on a press whatever else is going on: it used to count only if no pose packet
            # landed first (~half the time) and never while Start Teleop was held
            self.target_gripper[side] = 1 - int(robot_obs["gripper_position"] > 0.5)
            return np.concatenate([np.full(6, -2), [self.target_gripper[side]], [0], [int(self.rot_locked[side])]])
        latest = self.phone_reader.get_playout_pose(side)
        resynced = False
        resyncs = self.phone_reader.resync_count[side]
        if resyncs != self._seen_resyncs[side]:
            self._seen_resyncs[side] = resyncs
            resynced = True

        null_action = np.zeros(6)

        if command is not None:
            if movement_enabled:
                if latest is None:
                    return None
                pose_t, pos, quat = latest
                if time.time() - pose_t > 0.3:
                    return None

                robot_pos = np.array(robot_obs["cartesian_position"][:3])
                robot_quat = robot_obs["cartesian_position"][3:]

                if self.reset_origin[side]:
                    if np.linalg.norm(quat[:3]) > 0.01 and np.linalg.norm(robot_quat) > 0.01:
                        self.robot_origin[side] = {"pos": robot_pos, "quat": robot_quat}
                        self.phone_origin[side] = {"pos": pos, "quat": quat}
                        self.reset_origin[side] = False
                elif resynced and self._last_target[side] is not None:
                    # The hand moved during a network freeze: continue from the last commanded
                    # target instead of chasing the hand (no jump, no late replay)
                    self.robot_origin[side] = self._last_target[side]
                    self.phone_origin[side] = {"pos": pos, "quat": quat}
                    print(f'[RESYNC] {side}: {self.phone_reader.last_resync_reason[side]}; '
                          f're-anchored instead of following it')

                if self.robot_origin[side] is None or self.phone_origin[side] is None:
                    return None

                predicted_pos = pos

                R_p0 = Rotation.from_quat(self.phone_origin[side]["quat"])
                R_p = Rotation.from_quat(quat)
                R_r0 = Rotation.from_quat(self.robot_origin[side]["quat"])

                delta_world = predicted_pos - self.phone_origin[side]["pos"]
                delta_local = _soft_deadband(R_p0.inv().apply(delta_world), self.position_deadband)
                target_pos_offset = self.coordinate_change @ delta_local * self.position_gain
                target_pos = self.robot_origin[side]["pos"] + target_pos_offset

                phone_euler = self.rot_matrix @ (R_p0.inv() * R_p).as_euler('xyz')
                phone_euler = _soft_deadband(phone_euler, self.rotation_deadband) * self.rotation_gain
                R_target = Rotation.from_euler('xyz', phone_euler) * R_r0
                target_rotvec = R_target.as_rotvec()
                self._last_target[side] = {"pos": target_pos, "quat": R_target.as_quat()}

                return np.concatenate([
                    target_pos,
                    target_rotvec,
                    [self.target_gripper[side]],
                    [1],
                    [int(self.rot_locked[side])],
                    [self.max_pos_speed],
                    [self.max_rot_speed]
                ])

            elif command == '<Reset>':
                self.robot_origin[side] = None
                self.phone_origin[side] = None
                self.rot_locked[side] = False
                with self._state_lock:
                    self._state[side]['vel'] = None
                    self._state[side]['command'] = None
                return np.concatenate([np.full(6, -1), [self.target_gripper[side]], [0], [int(self.rot_locked[side])]])

            if command in ['<Reset>', '<End>']:
                with self._state_lock:
                    self._state[side]['command'] = None

        if waiting_for_start:
            return np.concatenate([null_action, [self.target_gripper[side]], [0], [int(self.rot_locked[side])]])

        return np.concatenate([null_action, [self.target_gripper[side]], [0], [int(self.rot_locked[side])]])

    def get_action(self, obs: TeleopObservation) -> TeleopAction:
        action = self.get_default_action()

        for arm in ['right']:
            eef_data = obs[arm]
            if eef_data is None:
                continue
            robot_obs = {'cartesian_position': eef_data[:-1], 'gripper_position': eef_data[-1]}
            new_action = self._calculate_action(robot_obs, arm)
            if new_action is not None:
                action[arm] = new_action
        return action


if __name__ == '__main__':
    COMPUTER_IP = "0.0.0.0"
    PORTS = {'right': 6789, 'left': None}

    print(f"Starting Phone Server on {COMPUTER_IP} with ports {PORTS}...")
    reader = iPhoneReader(COMPUTER_IP, PORTS)

    try:
        while True:
            packets, _ = reader.get_pose()
            if packets['right'] or packets['left']:
                print(f"Received: {packets}")
            time.sleep(0.1)
    except KeyboardInterrupt:
        print("Stopping...")
        reader.stop()
