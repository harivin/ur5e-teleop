import time
import threading
import numpy as np

from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from scipy.spatial.transform import Rotation

import rtde_control
import rtde_receive

from telemoma.utils.general_utils import AttrDict
from gripper_srv.srv import GripperService


CONTROL_FREQ  = 60.0

SERVO_SPEED      = 0.5
SERVO_ACCEL      = 0.5
SERVO_LOOKAHEAD  = 0.05
SERVO_GAIN       = 300

LINEAR_SCALE     = 1.0
ANGULAR_SCALE    = 1.0
MAX_POS_DELTA    = 0.1    # m per packet
MAX_ROT_DELTA    = 0.05   # rad per packet

# Spread each packet's delta over N steps: eliminates discrete jumps
INTERP_N         = 2      # 2 steps @ 60Hz (1x phone packet interval)
COAST_N          = 6      # ~100ms of velocity continuation on packet gap


class UR5e:
    def __init__(self, node: Node, robot_ip: str = "192.168.0.101"):
        self.node   = node
        self.logger = self.node.get_logger()
        self.robot_ip = robot_ip

        self.arm_enabled      = True
        self.gripper_closed   = False
        self.steps            = 0
        self.start_time       = None
        self.interp_remaining = np.zeros(6)  # [dx,dy,dz,drx,dry,drz] left to apply
        self.interp_steps     = 0
        self.last_step        = np.zeros(6)  # last velocity for coasting
        self.coast_steps      = 0            # remaining coast cycles

        # tracks connection state for auto reconnection after collision
        self.connected = False
        self._reconnecting = False

        # Retry startup connection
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

    # creates background thread to keep retrying reconnect without interfering with main control loop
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
        time.sleep(3.0)
        while not self.connected:
            try:
                self._init_rtde()
                self.interp_remaining = np.zeros(6)
                self.interp_steps = 0
                self.coast_steps = 0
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
            pos  = np.array(pose[:3])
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

    # ------------------------------------------------------------------
    def _queue_delta(self, delta_pos, delta_euler):
        "Add a new phone packet's delta to the interpolation queue."
        dp = np.clip(delta_pos   * LINEAR_SCALE,  -MAX_POS_DELTA, MAX_POS_DELTA)
        de = np.clip(delta_euler * ANGULAR_SCALE, -MAX_ROT_DELTA, MAX_ROT_DELTA)
        self.interp_remaining[:3] += dp
        self.interp_remaining[3:] += de
        # Cap so queue can't grow unboundedly if phone moves fast
        self.interp_remaining[:3] = np.clip(self.interp_remaining[:3], -MAX_POS_DELTA * 2, MAX_POS_DELTA * 2)
        self.interp_remaining[3:] = np.clip(self.interp_remaining[3:], -MAX_ROT_DELTA * 2, MAX_ROT_DELTA * 2)
        self.interp_steps = INTERP_N
        self.coast_steps  = 0  # new packet arrived, no need to coast

    def _stream(self):
        if not self.connected:  # skip while reconnection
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
                # No new packets — decay last velocity to coast through gap
                decay = self.coast_steps / COAST_N
                step  = self.last_step * decay
                self.coast_steps -= 1
            else:
                step = None

            if step is not None:
                target_pos = np.array(current[:3]) + step[:3]
                R_delta    = Rotation.from_euler('xyz', step[3:])
                R_target   = R_delta * Rotation.from_rotvec(current[3:])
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
            req.speed    = 255
            req.force    = 255
            req.position = 255 if close else 0
            self.gripper_client.call_async(req)
            self.gripper_closed = close

    # ------------------------------------------------------------------
    def step(self, action):
        if self.arm_enabled and self.connected and action is not None:
            right_hand = action.get('right', None)

            if right_hand is not None and len(right_hand) >= 8:
                if all(x == -2 for x in right_hand[:5]):
                    self.close_gripper(not self.gripper_closed)
                elif all(x == -1 for x in right_hand[:5]):
                    # Reset — clear queue and move to home
                    self.interp_remaining = np.zeros(6)
                    self.interp_steps = 0
                    self.rtde_c.servoStop()
                    self.rtde_c.moveJ([-3.078, -1.907, 2.141, -1.805, -1.565, -2.160], speed=0.5, acceleration=0.5)
                elif right_hand[7] == 1:
                    self._queue_delta(right_hand[:3], right_hand[3:6])

        # Always stream every cycle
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
            'left':  np.r_[self.eef_pose, 0],
            'right': np.r_[self.eef_pose, float(self.gripper_closed)]
        })