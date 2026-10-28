import re
import socket
import numpy as np

import time
import threading
from collections import deque
from typing import Dict
from scipy.spatial.transform import Rotation
from telemoma.human_interface.teleop_core import BaseTeleopInterface, TeleopAction, TeleopObservation
from telemoma.utils.general_utils import run_threaded_command

_SEQ_RE = re.compile(r'^<seq:(\d+)>\s*')
_BRACKET_RE = re.compile(r'\[[^\]]*\]\s*')
_PHONE_TS_RE = re.compile(r'\[t:([-+\d.eE]+),([-+\d.eE]+)\]')
# Any bracketed token that is not the [t:...] timestamp is the tracking label.
_TRACKING_RE = re.compile(r'\[(?!t:)([^\]]*)\]')

POSE_COMMANDS = ('<Idle>', '<Start>', '<Track>', '<End>')
PACKET_LOG_MAXLEN = 20000

BUFFER_SIZE = 4096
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
        self._lock = threading.Lock()

        # Every datagram lands here, accepted or not; the recorder drains it.
        self._packet_log = {side: deque(maxlen=PACKET_LOG_MAXLEN) for side in ['right', 'left']}
        self.tracking_state = {'right': '', 'left': ''}

        self.stats = {
            side: {'total': 0, 'bad': 0, 'last_recv': None, 'max_gap': 0.0,
                   'burst_count': 0, 'burst_size': 0, 'max_burst': 0, 'untracked': 0}
            for side in ['right', 'left']
        }
        self._burst_window = 0.010
        self._stats_last_print = time.monotonic()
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
            sock.bind((self.ADDRESS, self.PORT[side]))
            self.socket[side] = sock
            print(f'Listening for {side} iPhone on UDP port {self.PORT[side]}')
            t = threading.Thread(target=self._recv_loop, args=(side,), daemon=True)
            t.start()
            self._recv_threads.append(t)

    def _recv_loop(self, side):
        while self.running:
            try:
                data, _ = self.socket[side].recvfrom(BUFFER_SIZE)
            except OSError:
                continue
            except socket.timeout:
                if self.connected[side] and self.stats[side]['last_recv'] is not None:
                    if time.monotonic() - self.stats[side]['last_recv'] > self.disconnect_threshold:
                        print(f'[DISCONNECTED] {side} iPhone disconnected')
                        self.connected[side] = False
                continue

            now = time.monotonic()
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

            text = data.decode('utf8', errors='replace')

            seq = -1
            m = _SEQ_RE.match(text)
            if m:
                seq = int(m.group(1))

            phone_t = phone_wall = float('nan')
            ts = _PHONE_TS_RE.search(text)
            if ts:
                try:
                    phone_t, phone_wall = float(ts.group(1)), float(ts.group(2))
                except ValueError:
                    pass

            track = _TRACKING_RE.search(text)
            tracking = track.group(1) if track else ''

            reject = ''
            if m:
                if '<Start>' in text:
                    self._highest_seq[side] = seq
                elif seq < self._highest_seq[side]:
                    reject = 'seq'
                else:
                    self._highest_seq[side] = seq

            parsed = self._parse(text, side)
            if parsed is None:
                reject = reject or 'parse'
            elif tracking and tracking != 'normal' and parsed['command'] in POSE_COMMANDS:
                # ARKit does not trust this pose, so it must not drive the arm,
                # but it is recorded so tracking loss is distinguishable from
                # a dropped packet.
                reject = reject or 'tracking'

            if reject in ('seq', 'parse'):
                self.stats[side]['bad'] += 1
            elif reject == 'tracking':
                self.stats[side]['untracked'] += 1

            if tracking and tracking != self.tracking_state[side]:
                prev = self.tracking_state[side] or 'init'
                print(f'[TRACKING] {side}: {prev} -> {tracking}')
                self.tracking_state[side] = tracking

            with self._lock:
                self._packet_log[side].append({
                    't': now,
                    'phone_t': phone_t,
                    'phone_wall': phone_wall,
                    'seq': seq,
                    'command': parsed['command'] if parsed else '',
                    'pos': parsed['pos'] if parsed else np.full(3, np.nan),
                    'quat': parsed['quat'] if parsed else np.full(4, np.nan),
                    'pose_valid': bool(parsed and parsed['command'] in POSE_COMMANDS),
                    'tracking': tracking,
                    'accepted': not reject,
                    'reject': reject,
                })

                if not reject:
                    self._queue[side].append((now, parsed))
                    if parsed['command'] in POSE_COMMANDS:
                        self.latest_pose[side] = (now, parsed['pos'].copy(), parsed['quat'].copy())
                        self.pose_history[side].append((now, parsed['pos'].copy(), parsed['quat'].copy()))
                        cutoff = now - 2.0
                        self.pose_history[side] = [
                            item for item in self.pose_history[side] if item[0] >= cutoff
                        ]

            if time.monotonic() - self._stats_last_print >= 5.0:
                for s in ['right', 'left']:
                    st = self.stats[s]
                    if st['total'] > 0:
                        print(f'[STATS] {s}: {st["total"]} pkts | {st["bad"]} bad | '
                              f'{st["untracked"]} untracked | '
                              f'max gap {st["max_gap"]:.3f}s | '
                              f'bursts {st["burst_count"]} | max burst {st["max_burst"]}')
                self._stats_last_print = time.monotonic()

    def drain_packets(self):
        """Hand over and clear the packet log for every side."""
        with self._lock:
            out = {side: list(log) for side, log in self._packet_log.items()}
            for log in self._packet_log.values():
                log.clear()
        return out

    def _parse(self, data_strings, side):
        # Strip <seq:N> prefix and the [trackingState] / [t:...] tokens
        data_strings = _SEQ_RE.sub('', data_strings)
        data_strings = _BRACKET_RE.sub('', data_strings).strip()
        if not data_strings:
            return None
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
                pos=params[:3] if command in POSE_COMMANDS else np.zeros(3),
                quat=np.r_[params[4:7], params[3]] if command in POSE_COMMANDS else np.r_[np.zeros(3), 1],
            )
        except ValueError:
            print(f'[BAD PKT] {side}: Failed to parse: {parts}')
        except IndexError as e:
            print(f'[BAD PKT] {side}: IndexError: {e}')
        return None

    def get_pose(self):
        result = {'right': [], 'left': []}
        with self._lock:
            for side in ['right', 'left']:
                result[side] = self._queue[side]
                self._queue[side] = []
        return result, ""

    def stop(self):
        self.running = False
        for side in ['right', 'left']:
            if self.socket[side] is None:
                continue
            self.socket[side].close()
            print("Socket Closed")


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
        self.app_version = ''
        self._state_lock = threading.Lock()

        self.phone_reader = iPhoneReader(address, port)
        self.reset_state()

    def drain_packets(self):
        return self.phone_reader.drain_packets()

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
        return self._extract_tagged(command, '<ControlMode:')

    def _extract_app_version(self, command):
        return self._extract_tagged(command, '<AppVersion:')

    @staticmethod
    def _extract_tagged(command, prefix):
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

    def _stable_start_ok(self, side):
        now = time.monotonic()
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
                        elif self._extract_app_version(cmd) is not None:
                            version = self._extract_app_version(cmd)
                            if version != self.app_version:
                                self.app_version = version
                                print(f'[APP] Phone app version {version}')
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
                            or self._extract_control_mode(command) is not None
                            or self._extract_app_version(command) is not None):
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
        with self.phone_reader._lock:
            latest = self.phone_reader.latest_pose[side]

        null_action = np.zeros(6)

        if command is not None:
            if movement_enabled:
                if latest is None:
                    return None
                pose_t, pos, quat = latest
                if time.monotonic() - pose_t > 0.3:
                    return None

                robot_pos = np.array(robot_obs["cartesian_position"][:3])
                robot_quat = robot_obs["cartesian_position"][3:]

                if self.reset_origin[side]:
                    if np.linalg.norm(quat[:3]) > 0.01 and np.linalg.norm(robot_quat) > 0.01:
                        self.robot_origin[side] = {"pos": robot_pos, "quat": robot_quat}
                        self.phone_origin[side] = {"pos": pos, "quat": quat}
                        self.reset_origin[side] = False

                if self.robot_origin[side] is None or self.phone_origin[side] is None:
                    return None

                predicted_pos = pos

                R_p0 = Rotation.from_quat(self.phone_origin[side]["quat"])
                R_p = Rotation.from_quat(quat)
                R_r0 = Rotation.from_quat(self.robot_origin[side]["quat"])

                delta_world = predicted_pos - self.phone_origin[side]["pos"]
                delta_local = R_p0.inv().apply(delta_world)
                if np.linalg.norm(delta_local) < self.position_deadband:
                    delta_local = np.zeros(3)
                target_pos_offset = self.coordinate_change @ delta_local * self.position_gain
                target_pos = self.robot_origin[side]["pos"] + target_pos_offset

                phone_euler = self.rot_matrix @ (R_p0.inv() * R_p).as_euler('xyz')
                if np.linalg.norm(phone_euler) < self.rotation_deadband:
                    phone_euler = np.zeros(3)
                else:
                    phone_euler *= self.rotation_gain
                R_target = Rotation.from_euler('xyz', phone_euler) * R_r0
                target_rotvec = R_target.as_rotvec()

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

            if gripper_toggle:
                self.target_gripper[side] = 1 - int(robot_obs["gripper_position"] > 0.5)
                if command in ['<Reset>', '<End>']:
                    with self._state_lock:
                        self._state[side]['command'] = None
                return np.concatenate([np.full(6, -2), [self.target_gripper[side]], [0], [int(self.rot_locked[side])]])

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
