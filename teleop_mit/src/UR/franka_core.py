"""Franka Panda backend with the same interface as ur_core.UR5e.

The 1 kHz control loop lives in the C++ franka_bridge (teleop_mit/franka_bridge), which this class
starts as a subprocess and talks to over localhost UDP: we send a target pose at CONTROL_FREQ, it
smooths it, follows it with a compliant impedance controller, and streams the robot state back.
"""
import os
import signal
import socket
import struct
import subprocess
import time
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from telemoma.utils.general_utils import AttrDict


CONTROL_FREQ = 125.0
BRIDGE_PORT_IN = 7100           # bridge listens for targets here
BRIDGE_PORT_OUT = 7101          # bridge publishes state here
BRIDGE_STARTUP_TIMEOUT_SEC = 30.0

# The bridge also caps speed (1.0 m/s, 2.5 rad/s); the phone presets can only ask for less
MAX_POS_SPEED = 0.6             # m/s
MAX_ROT_SPEED = 2.5             # rad/s
MAX_TARGET_JUMP_POS = 0.20      # m
MAX_TARGET_JUMP_ROT = 1.25      # rad
STALE_TARGET_TIMEOUT_SEC = 0.5
RESET_POS_SPEED = 0.10          # m/s, Reset drives to Franka's standard ready pose
RESET_ROT_SPEED = 0.30          # rad/s
HOME_JOINTS = np.array([0.0, -np.pi / 4, 0.0, -3 * np.pi / 4, 0.0, np.pi / 2, np.pi / 4])
HOME_JOINT_TOL = 0.05           # rad, Reset is done when every joint is this close
HOME_TIMEOUT_SEC = 30.0         # give up (and hold) if the arm can't get there, e.g. blocked
HAND_OPEN_WIDTH = 0.07          # m; the Franka Hand opens to ~0.08

_TARGET_FMT = '<12d'
_MODE_HOLD, _MODE_TRACK, _MODE_HOME = 0, 1, 2
_STATE_FMT = '<20d'
_ROBOT_MODES = ['Other', 'Idle', 'Move', 'Guiding', 'Reflex', 'UserStopped', 'AutomaticErrorRecovery']


def _find_bridge():
    candidates = [os.environ.get('FRANKA_BRIDGE', '')]
    candidates += [str(p / 'teleop_mit/franka_bridge/build/franka_bridge')
                   for p in (Path.home() / 'ros2_ws/src', Path.home() / 'ros2_ws_harish/src')]
    for c in candidates:
        if c and os.access(c, os.X_OK):
            return c
    raise FileNotFoundError(
        'franka_bridge not built; see teleop_mit/franka_bridge/CMakeLists.txt (or set FRANKA_BRIDGE)')


class FrankaPanda:
    def __init__(self, node, robot_ip: str = "192.168.1.1"):
        self.node = node
        self.logger = self.node.get_logger()
        self.robot_ip = robot_ip

        self.arm_enabled = True
        self.gripper_closed = False
        self._gripper_presses = 0       # the bridge toggles the hand on each increase
        self.steps = 0
        self.start_time = None

        self.rot_locked = False
        self.locked_rotvec = None
        self.locked_command_rotvec = None

        self.target_pose = None         # [x, y, z, rotvec(3)]
        self.has_target = False
        self.last_target_time = None
        self.max_pos_speed = MAX_POS_SPEED
        self.max_rot_speed = MAX_ROT_SPEED
        self.resetting = False
        self._reset_started = 0.0
        self.wait_for_release = False   # after a safety stop/reset: ignore Track until the button is released

        self._state = None
        self._state_time = None
        self._fault_count = 0
        self._target_seq = 0

        self._send_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._recv_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._recv_sock.bind(('127.0.0.1', BRIDGE_PORT_OUT))
        self._recv_sock.setblocking(False)

        bridge = _find_bridge()
        self.logger.info(f"Starting Franka bridge for {robot_ip}: {bridge}")
        # The bridge homes the hand only if it hasn't been homed since power-up; FRANKA_HOME_GRIPPER=1
        # forces a re-home (do it with the fingers in free air)
        args = [bridge, robot_ip]
        if os.environ.get('FRANKA_HOME_GRIPPER', '') == '1':
            args.append('--home-gripper')
        self._bridge = subprocess.Popen(args)

        deadline = time.time() + BRIDGE_STARTUP_TIMEOUT_SEC
        while self._state is None:
            if self._bridge.poll() is not None:
                raise RuntimeError(f"franka_bridge exited with code {self._bridge.returncode}")
            if time.time() > deadline:
                self.stop()
                raise RuntimeError("No state from franka_bridge; is FCI active and the robot unlocked?")
            self._poll_state()
            time.sleep(0.01)
        self._fault_count = int(self._state[11])
        self.logger.info("Franka ready. Reset returns to Franka's standard ready pose.")

    # ---- bridge I/O
    def _poll_state(self):
        while True:
            try:
                data = self._recv_sock.recv(512)
            except BlockingIOError:
                break
            if len(data) == struct.calcsize(_STATE_FMT):
                self._state = np.array(struct.unpack(_STATE_FMT, data))
                self._state_time = time.time()
        if self._state is not None:
            self.gripper_closed = self._hand_closed()
        if self._state is not None and int(self._state[11]) != self._fault_count:
            self._fault_count = int(self._state[11])
            self._clear_target()
            self.resetting = False
            self.wait_for_release = True
            self.logger.warn("Franka safety stop (reflex); recovered and holding. "
                             "Release and press Start Teleop again.")

    def _send(self, pose, mode, max_v, max_w):
        quat = Rotation.from_rotvec(pose[3:]).as_quat()   # x, y, z, w
        self._target_seq += 1
        msg = struct.pack(_TARGET_FMT, self._target_seq, *pose[:3], *quat,
                          float(mode), float(self._gripper_presses), max_v, max_w)
        self._send_sock.sendto(msg, ('127.0.0.1', BRIDGE_PORT_IN))

    def _current_pose(self):
        s = self._state
        return np.concatenate([s[1:4], Rotation.from_quat(s[4:8]).as_rotvec()])

    # ---- same surface as UR5e
    @property
    def connected(self):
        return (self._state_time is not None and time.time() - self._state_time < 1.0
                and self._bridge.poll() is None)

    @property
    def eef_pose(self):
        if self._state is None:
            return np.zeros(7)
        return np.concatenate([self._state[1:4], self._state[4:8]])

    @property
    def joint_positions(self):
        return np.zeros(7) if self._state is None else self._state[13:20].copy()

    @property
    def robot_mode(self):
        return 'unknown' if self._state is None else _ROBOT_MODES[int(self._state[10]) % len(_ROBOT_MODES)]

    def _clear_target(self):
        self.target_pose = None
        self.has_target = False
        self.last_target_time = None

    def _snap_to_nearest_90(self, rotvec):
        R = np.round(Rotation.from_rotvec(rotvec).as_matrix()).astype(float)
        U, _, Vt = np.linalg.svd(R)
        R_snap = U @ Vt
        if np.linalg.det(R_snap) < 0:
            U[:, -1] *= -1
            R_snap = U @ Vt
        return Rotation.from_matrix(R_snap).as_rotvec()

    def _apply_rotation_lock(self, target_rotvec):
        locked = Rotation.from_rotvec(self.locked_rotvec)
        delta = (locked.inv() * Rotation.from_rotvec(target_rotvec)).as_rotvec()
        return (locked * Rotation.from_rotvec([0.0, 0.0, delta[2]])).as_rotvec()

    def _set_target(self, target_pos, target_rotvec, max_pos_speed, max_rot_speed):
        if self.rot_locked and self.locked_rotvec is not None:
            target_rotvec = self._apply_rotation_lock(target_rotvec)
            self.locked_command_rotvec = target_rotvec.copy()

        current = self._current_pose()
        pos_jump = np.linalg.norm(np.asarray(target_pos) - current[:3])
        # Rotation is checked against the previous target, not the wrist: during a fast turn the
        # target legitimately runs ahead of the wrist, and that must not count as a jump
        reference = self.target_pose if self.target_pose is not None else current
        rot_jump = (Rotation.from_rotvec(reference[3:]).inv() * Rotation.from_rotvec(target_rotvec)).magnitude()
        if pos_jump > MAX_TARGET_JUMP_POS or rot_jump > MAX_TARGET_JUMP_ROT:
            self._clear_target()
            self.wait_for_release = True
            self.logger.warn("Rejected unsafe target jump; release and press Start Teleop again. "
                             f"pos={pos_jump:.3f}m rot={rot_jump:.3f}rad")
            return False

        self.target_pose = np.concatenate([target_pos, target_rotvec])
        self.max_pos_speed = float(np.clip(max_pos_speed, 0.0, MAX_POS_SPEED))
        self.max_rot_speed = float(np.clip(max_rot_speed, 0.0, MAX_ROT_SPEED))
        self.has_target = True
        self.last_target_time = time.time()
        return True

    def _hand_closed(self):
        # For the observation only; the bridge decides open/close against the hand's homed width
        if self._state is None:
            return self.gripper_closed
        return self._state[9] > 0.5 or self._state[8] < HAND_OPEN_WIDTH

    def toggle_gripper(self):
        self._gripper_presses += 1

    def _stream(self):
        if self._state is None:
            return
        if self.resetting:
            self._send(self._current_pose(), _MODE_HOME, RESET_POS_SPEED, RESET_ROT_SPEED)
            if np.all(np.abs(self.joint_positions - HOME_JOINTS) < HOME_JOINT_TOL):
                self.resetting = False
                self.logger.info("Reset complete (ready pose); press Start Teleop to continue.")
            elif time.time() - self._reset_started > HOME_TIMEOUT_SEC:
                self.resetting = False
                worst = int(np.argmax(np.abs(self.joint_positions - HOME_JOINTS)))
                self.logger.warn(f"Reset gave up after {HOME_TIMEOUT_SEC:.0f} s (joint {worst + 1} "
                                 "didn't arrive; blocked?); holding where it is.")
            return
        if self.has_target and time.time() - self.last_target_time > STALE_TARGET_TIMEOUT_SEC:
            self._clear_target()
        if self.has_target:
            self._send(self.target_pose, _MODE_TRACK, self.max_pos_speed, self.max_rot_speed)
        else:
            self._send(self._current_pose(), _MODE_HOLD, 0.0, 0.0)

    def step(self, action):
        self._poll_state()
        if self.arm_enabled and self.connected and action is not None:
            right_hand = action.get('right', None)
            if right_hand is not None and len(right_hand) >= 8:
                if all(x == -2 for x in right_hand[:5]):
                    self.toggle_gripper()
                elif all(x == -1 for x in right_hand[:5]):
                    self._clear_target()
                    self.rot_locked = False
                    self.locked_rotvec = None
                    self.locked_command_rotvec = None
                    self.resetting = True
                    self._reset_started = time.time()
                    self.wait_for_release = True
                    self.logger.warn("Reset: moving every joint to the ready pose; motion disabled until fresh Start Teleop.")
                else:
                    if len(right_hand) >= 9 and right_hand[8] == 1 and not self.rot_locked:
                        self.locked_rotvec = self._snap_to_nearest_90(self._current_pose()[3:])
                        self.locked_command_rotvec = self.locked_rotvec.copy()
                        self.rot_locked = True
                        self.logger.info(f"Rotation locked: {np.round(self.locked_rotvec, 3)}")
                    elif len(right_hand) >= 9 and right_hand[8] == 0 and self.rot_locked:
                        self.rot_locked = False
                        self.locked_rotvec = None
                        self.locked_command_rotvec = None
                        self.logger.info("Rotation unlocked")
                    if right_hand[7] == 1 and not self.wait_for_release and not self.resetting:
                        max_pos_speed = right_hand[9] if len(right_hand) >= 10 else MAX_POS_SPEED
                        max_rot_speed = right_hand[10] if len(right_hand) >= 11 else MAX_ROT_SPEED
                        self._set_target(right_hand[:3], right_hand[3:6], max_pos_speed, max_rot_speed)
                    elif right_hand[7] != 1:
                        self.wait_for_release = False

        self._stream()

        self.end_time = time.time()
        if self.start_time is not None:
            sleep_time = (1.0 / CONTROL_FREQ) - (self.end_time - self.start_time)
            if sleep_time > 0:
                time.sleep(sleep_time)
        self.start_time = time.time()
        self.steps += 1
        return self.get_observation(), 0, False, {}

    def reset(self):
        return self.get_observation()

    def stop(self):
        try:
            if self._state is not None:
                self._send(self._current_pose(), _MODE_HOLD, 0.0, 0.0)
        except OSError:
            pass
        if self._bridge.poll() is None:
            self._bridge.send_signal(signal.SIGINT)
            try:
                self._bridge.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self._bridge.kill()

    def get_observation(self):
        return AttrDict({
            'left': np.r_[self.eef_pose, 0],
            'right': np.r_[self.eef_pose, float(self.gripper_closed)]
        })
