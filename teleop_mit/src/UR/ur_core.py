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


CONTROL_FREQ = 125.0

SERVO_SPEED = 0.5
SERVO_ACCEL = 0.5
SERVO_LOOKAHEAD = 0.1
SERVO_GAIN = 300

MAX_POS_SPEED = 1.0           # m/s
MAX_ROT_SPEED = 2.0           # rad/s
MAX_TARGET_JUMP_POS = 0.20    # m
MAX_TARGET_JUMP_ROT = 1.25    # rad

JOINT_LIMITS = np.array([6.28, 6.28, 3.14, 6.28, 6.28, 6.28])
JOINT_SOFT_MARGIN = 0.3
STALE_TARGET_TIMEOUT_SEC = 0.5


class UR5e:
    def __init__(self, node: Node, robot_ip: str = "192.168.0.101"):
        self.node = node
        self.logger = self.node.get_logger()
        self.robot_ip = robot_ip

        self.arm_enabled = True
        self.gripper_closed = False
        self.steps = 0
        self.start_time = None

        self.connected = False
        self._reconnecting = False

        self.rot_locked = False
        self.locked_rotvec = None
        self.locked_command_rotvec = None
        self.locked_yaw = 0.0

        self.target_pose = None
        self.command_pose = None
        self.has_target = False
        self.last_target_time = None
        self._stale_target_logged = False
        self.max_pos_speed = MAX_POS_SPEED
        self.max_rot_speed = MAX_ROT_SPEED
        self._limiter_last_log = 0.0
        self._servo_last = None
        self._servo_gaps = []
        self._servo_stats_last = time.time()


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
                self.target_pose = None
                self.command_pose = None
                self.has_target = False
                self.last_target_time = None
                self._stale_target_logged = False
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

    def _apply_rotation_lock(self, target_rotvec):
        locked = Rotation.from_rotvec(self.locked_rotvec)
        target = Rotation.from_rotvec(target_rotvec)
        delta_rotvec = (locked.inv() * target).as_rotvec()
        twist_z = np.array([0.0, 0.0, delta_rotvec[2]])
        return (locked * Rotation.from_rotvec(twist_z)).as_rotvec()

    def _set_target(self, target_pos, target_rotvec,
                    max_pos_speed=MAX_POS_SPEED, max_rot_speed=MAX_ROT_SPEED):
        if self.rot_locked and self.locked_rotvec is not None:
            target_rotvec = self._apply_rotation_lock(target_rotvec)
            self.locked_command_rotvec = target_rotvec.copy()

        current = np.array(self.rtde_r.getActualTCPPose())
        pos_jump = np.linalg.norm(target_pos - current[:3])
        rot_jump = (Rotation.from_rotvec(current[3:]).inv()
                    * Rotation.from_rotvec(target_rotvec)).magnitude()
        if pos_jump > MAX_TARGET_JUMP_POS or rot_jump > MAX_TARGET_JUMP_ROT:
            self.target_pose = None
            self.command_pose = None
            self.has_target = False
            self.last_target_time = None
            self._stale_target_logged = False
            self.logger.warn(
                "Rejected unsafe target jump; waiting for fresh Start Teleop. "
                f"pos={pos_jump:.3f}m rot={rot_jump:.3f}rad"
            )
            try:
                self.rtde_c.servoStop()
            except Exception:
                pass
            return False

        self.target_pose = np.concatenate([target_pos, target_rotvec])
        if np.isfinite(max_pos_speed) and max_pos_speed > 0:
            self.max_pos_speed = float(max_pos_speed)
        if np.isfinite(max_rot_speed) and max_rot_speed > 0:
            self.max_rot_speed = float(max_rot_speed)
        self.has_target = True
        self.last_target_time = time.time()
        self._stale_target_logged = False
        return True

    def _limited_command_pose(self, current_pose, target_pose, dt):
        base_pose = self.command_pose if self.command_pose is not None else current_pose
        command_pose = target_pose.copy()

        pos_delta = target_pose[:3] - base_pose[:3]
        pos_dist = np.linalg.norm(pos_delta)
        max_pos_step = self.max_pos_speed * dt
        pos_clipped = pos_dist > max_pos_step > 0.0
        if pos_clipped:
            command_pose[:3] = base_pose[:3] + pos_delta / pos_dist * max_pos_step

        base_rot = Rotation.from_rotvec(base_pose[3:])
        target_rot = Rotation.from_rotvec(target_pose[3:])
        rot_delta = base_rot.inv() * target_rot
        rot_dist = rot_delta.magnitude()
        max_rot_step = self.max_rot_speed * dt
        rot_clipped = rot_dist > max_rot_step > 0.0
        if rot_clipped:
            step_rotvec = rot_delta.as_rotvec() / rot_dist * max_rot_step
            command_pose[3:] = (base_rot * Rotation.from_rotvec(step_rotvec)).as_rotvec()

        if (pos_clipped or rot_clipped) and time.time() - self._limiter_last_log > 0.5:
            self.logger.info(
                "Limiter active | "
                f"pos={pos_dist * 1000:.1f}mm limit={max_pos_step * 1000:.1f}mm "
                f"rot={np.rad2deg(rot_dist):.1f}deg "
                f"limit={np.rad2deg(max_rot_step):.1f}deg"
            )
            self._limiter_last_log = time.time()

        self.command_pose = command_pose.copy()
        return command_pose

    def _stream(self):
        if not self.connected:
            return
        try:
            dt = 1.0 / CONTROL_FREQ

            if self.has_target and self.last_target_time is not None:
                age = time.time() - self.last_target_time
                if age > STALE_TARGET_TIMEOUT_SEC:
                    self.target_pose = None
                    self.command_pose = None
                    self.has_target = False
                    self.last_target_time = None
                    if not self._stale_target_logged:
                        self.logger.warn(
                            f"Target stale for {age:.3f}s; holding current TCP pose."
                        )
                        self._stale_target_logged = True

            if not self.has_target or self.target_pose is None:
                current = np.array(self.rtde_r.getActualTCPPose())
                if self.rot_locked and self.locked_command_rotvec is not None:
                    command_pose = np.concatenate([current[:3], self.locked_command_rotvec])
                else:
                    command_pose = current
                self.command_pose = command_pose.copy()
            else:
                current = np.array(self.rtde_r.getActualTCPPose())
                command_pose = self._limited_command_pose(current, self.target_pose, dt)

            ok = self.rtde_c.servoL(command_pose.tolist(), SERVO_SPEED, SERVO_ACCEL,
                                    dt, SERVO_LOOKAHEAD, SERVO_GAIN)
            if not ok:
                raise RuntimeError("servoL failed")
            self._log_servo_timing()
        except Exception as e:
            self.logger.warn(f"RTDE disconnected: {e}")
            self.connected = False
            if not self._reconnecting:
                threading.Thread(target=self._reconnect_loop, daemon=True).start()

    def _log_servo_timing(self):
        """Every 5 s, report how evenly servoL was sent; late sends make the arm step by themselves."""
        now = time.time()
        if self._servo_last is not None:
            self._servo_gaps.append(now - self._servo_last)
        self._servo_last = now
        if now - self._servo_stats_last >= 5.0 and self._servo_gaps:
            gaps = np.array(self._servo_gaps) * 1000
            self.logger.info(
                f"[LOOP] servoL every {np.median(gaps):.1f} ms | max gap {gaps.max():.1f} ms | "
                f"{int(np.sum(gaps > 2000 / CONTROL_FREQ))} sends late by 2x+"
            )
            self._servo_gaps = []
            self._servo_stats_last = now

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
                    self.target_pose = None
                    self.command_pose = None
                    self.has_target = False
                    self.last_target_time = None
                    self._stale_target_logged = False
                    self.rot_locked = False
                    self.locked_rotvec = None
                    self.locked_command_rotvec = None
                    self.locked_yaw = 0.0
                    self.rtde_c.servoStop()
                    self.rtde_c.moveJ([-3.078, -1.907, 2.141, -1.805, -1.565, -2.160], speed=0.15, acceleration=0.1)
                    self.logger.warn("Reset complete; motion disabled until fresh Start Teleop.")
                    self.steps += 1
                    return self.get_observation(), 0, False, {}
                else:
                    if len(right_hand) >= 9 and right_hand[8] == 1 and not self.rot_locked:
                        current = self.rtde_r.getActualTCPPose()
                        self.locked_rotvec = self._snap_to_nearest_90(current[3:])
                        self.locked_command_rotvec = self.locked_rotvec.copy()
                        self.locked_yaw = 0.0
                        self.rot_locked = True
                        self.logger.info(f"Rotation locked: {np.round(self.locked_rotvec, 3)}")
                    elif len(right_hand) >= 9 and right_hand[8] == 0 and self.rot_locked:
                        self.rot_locked = False
                        self.locked_rotvec = None
                        self.locked_command_rotvec = None
                        self.locked_yaw = 0.0
                        self.logger.info("Rotation unlocked")
                    if right_hand[7] == 1:
                        max_pos_speed = right_hand[9] if len(right_hand) >= 10 else MAX_POS_SPEED
                        max_rot_speed = right_hand[10] if len(right_hand) >= 11 else MAX_ROT_SPEED
                        if not self._set_target(
                                right_hand[:3], right_hand[3:6],
                                max_pos_speed=max_pos_speed,
                                max_rot_speed=max_rot_speed):
                            self.steps += 1
                            return self.get_observation(), 0, False, {}

        self._stream()

        self.end_time = time.time()
        if self.start_time is not None:
            actual_dt = self.end_time - self.start_time
            if actual_dt > (1.0 / CONTROL_FREQ):
                self.logger.debug(f"Control loop missed deadline: {actual_dt:.4f}s")
            sleep_time = (1.0 / CONTROL_FREQ) - actual_dt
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
