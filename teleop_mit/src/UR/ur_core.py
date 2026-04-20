import time
import threading
import gc
import numpy as np

from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from scipy.spatial.transform import Rotation

import rtde_control
import rtde_receive

from telemoma.utils.general_utils import AttrDict
from gripper_srv.srv import GripperService


CONTROL_FREQ = 60.0

SERVO_SPEED = 0.5
SERVO_ACCEL = 0.5
SERVO_LOOKAHEAD = 0.05
SERVO_GAIN = 300

LINEAR_SCALE = 1.0
ANGULAR_SCALE = 1.0
MAX_POS_DELTA = 0.1
MAX_ROT_DELTA = 0.05

INTERP_N = 1
COAST_N = 6

# UR5e joint limits and soft margin (radians)
JOINT_LIMITS = np.array([6.28, 6.28, 3.14, 6.28, 6.28, 6.28])
JOINT_SOFT_MARGIN = 0.3


class UR5e:
    def __init__(self, node: Node, robot_ip: str = "192.168.0.101"):
        self.node = node
        self.logger = self.node.get_logger()
        self.robot_ip = robot_ip

        self.arm_enabled = True
        self.gripper_closed = False
        self.steps = 0
        self.start_time = None
        self.interp_remaining = np.zeros(6)
        self.interp_steps = 0
        self.last_step = np.zeros(6)
        self.coast_steps = 0

        self.connected = False
        self._reconnecting = False

        self.rot_locked = False
        self.locked_rotvec = None
        self.locked_yaw = 0.0

        while not self.connected:
            try:
                self._init_rtde()
            except Exception as e:
                self.logger.warn(f"Initial RTDE connect failed, retrying in 2s: {e}")
                time.sleep(2.0)
        self._init_ros()
        self.logger.info("UR5e ready.")

    def _init_rtde(self):
        self.logger.info(f"Connecting to robot at {self.robot_ip} via RTDE...")
        self.rtde_r = rtde_receive.RTDEReceiveInterface(self.robot_ip)
        self.rtde_c = rtde_control.RTDEControlInterface(self.robot_ip)
        self.connected = True
        self.logger.info("RTDE connected.")

    def _reconnect_loop(self):
        self._reconnecting = True
        try:
            self.rtde_c.disconnect()
        except Exception:
            pass
        try:
            self.rtde_r.disconnect()
        except Exception:
            pass
        self.rtde_c = None
        self.rtde_r = None
        gc.collect()
        time.sleep(5.0)
        while not self.connected:
            try:
                self._init_rtde()
                self.interp_remaining = np.zeros(6)
                self.interp_steps = 0
                self.coast_steps = 0
                self.interp_remaining = np.zeros(6)
                self.interp_steps = 0
                self.last_step = np.zeros(6)
                self.coast_steps = 0
                time.sleep(1.0)
            except Exception as e:
                self.logger.warn(f"Reconnect failed, retrying in 2s: {e}")
                time.sleep(2.0)
        self._reconnecting = False

    def _init_ros(self):
        self.eef_pub = self.node.create_publisher(PoseStamped, '/eef_pose', 5)
        self.gripper_client = self.node.create_client(GripperService, 'gripper_service')
        self.logger.info("Waiting for gripper_service...")
        self.gripper_client.wait_for_service(timeout_sec=5.0)
        self.logger.info(f"Gripper service ready: {self.gripper_client.service_is_ready()}")

    @property
    def eef_pose(self):
        try:
            pose = self.rtde_r.getActualTCPPose()
            pos = np.array(pose[:3])
            quat = Rotation.from_rotvec(pose[3:]).as_quat()
            return np.concatenate([pos, quat])
        except Exception:
            return np.zeros(7)

    @property
    def joint_positions(self):
        try:
            return np.array(self.rtde_r.getActualQ())
        except Exception:
            return np.zeros(6)

    def _joint_scale(self):
        try:
            q = np.abs(self.rtde_r.getActualQ())
            dists = JOINT_LIMITS - q
            min_dist = np.min(dists)
            if min_dist < JOINT_SOFT_MARGIN:
                scale = max(0.0, min_dist / JOINT_SOFT_MARGIN)
                if min_dist < 0.05:
                    self.logger.warn(f"Joint near limit: {np.round(q, 2)}")
                return scale
        except Exception:
            pass
        return 1.0

    def _snap_to_nearest_90(self, rotvec):
        R = Rotation.from_rotvec(rotvec).as_matrix()
        R_rounded = np.round(R).astype(float)
        U, _, Vt = np.linalg.svd(R_rounded)
        R_snap = U @ Vt
        if np.linalg.det(R_snap) < 0:
            U[:, -1] *= -1
            R_snap = U @ Vt
        return Rotation.from_matrix(R_snap).as_rotvec()

    def _queue_delta(self, delta_pos, delta_euler):
        dp = np.clip(delta_pos * LINEAR_SCALE, -MAX_POS_DELTA, MAX_POS_DELTA)
        de = np.zeros(3) if self.rot_locked else np.clip(delta_euler * ANGULAR_SCALE, -MAX_ROT_DELTA, MAX_ROT_DELTA)
        self.interp_remaining[:3] = dp
        self.interp_remaining[3:] = de
        self.interp_steps = INTERP_N
        self.coast_steps = 0

    def _stream(self):
        if not self.connected:
            return
        try:
            current = self.rtde_r.getActualTCPPose()

            if self.interp_steps > 0:
                step = self.interp_remaining / self.interp_steps
                self.interp_remaining -= step
                self.interp_steps -= 1
                self.last_step = step
                self.coast_steps = COAST_N
            elif self.coast_steps > 0:
                decay = self.coast_steps / COAST_N
                step = self.last_step * decay
                self.coast_steps -= 1
            else:
                step = None

            if self.rot_locked and self.locked_rotvec is not None:
                locked_rot = self.locked_rotvec
                if step is not None:
                    step = step * self._joint_scale()
                    target_pos = np.array(current[:3]) + step[:3]
                else:
                    target_pos = np.array(current[:3])
                target_pose = np.concatenate([target_pos, locked_rot]).tolist()
            elif step is not None:
                step = step * self._joint_scale()
                target_pos = np.array(current[:3]) + step[:3]
                R_delta = Rotation.from_euler('xyz', step[3:])
                R_target = R_delta * Rotation.from_rotvec(current[3:])
                target_pose = np.concatenate([target_pos, R_target.as_rotvec()]).tolist()
            else:
                target_pose = list(current)

            ok = self.rtde_c.servoL(target_pose, SERVO_SPEED, SERVO_ACCEL,
                                    1.0 / CONTROL_FREQ, SERVO_LOOKAHEAD, SERVO_GAIN)
            if not ok:
                raise RuntimeError("servoL failed")
        except Exception as e:
            self.logger.warn(f"RTDE disconnected: {e}")
            self.connected = False
            if not self._reconnecting:
                threading.Thread(target=self._reconnect_loop, daemon=True).start()

    def close_gripper(self, close=True):
        if self.gripper_client.service_is_ready():
            req = GripperService.Request()
            req.speed = 255
            req.force = 255
            req.position = 255 if close else 0
            self.gripper_client.call_async(req)
            self.gripper_closed = close

    def step(self, action):
        if self.arm_enabled and self.connected and action is not None:
            right_hand = action.get('right', None)

            if right_hand is not None and len(right_hand) >= 8:
                if all(x == -2 for x in right_hand[:5]):
                    self.close_gripper(not self.gripper_closed)
                elif all(x == -1 for x in right_hand[:5]):
                    self.interp_remaining = np.zeros(6)
                    self.interp_steps = 0
                    self.rtde_c.servoStop()
                    self.rtde_c.moveJ([-3.078, -1.907, 2.141, -1.805, -1.565, -2.160], speed=0.15, acceleration=0.1)
                else:
                    if len(right_hand) >= 9 and right_hand[8] == 1 and not self.rot_locked:
                        current = self.rtde_r.getActualTCPPose()
                        self.locked_rotvec = self._snap_to_nearest_90(current[3:])
                        self.locked_yaw = 0.0
                        self.rot_locked = True
                        self.logger.info(f"Rotation locked: {np.round(self.locked_rotvec, 3)}")
                    elif len(right_hand) >= 9 and right_hand[8] == 0 and self.rot_locked:
                        self.rot_locked = False
                        self.locked_rotvec = None
                        self.locked_yaw = 0.0
                        self.logger.info("Rotation unlocked")
                    if right_hand[7] == 1:
                        self._queue_delta(right_hand[:3], right_hand[3:6])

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
            self.rtde_c.servoStop()
            self.rtde_c.stopScript()
        except Exception:
            pass

    def get_observation(self):
        return AttrDict({
            'left': np.r_[self.eef_pose, 0],
            'right': np.r_[self.eef_pose, float(self.gripper_closed)]
        })
