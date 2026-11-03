#!/usr/bin/env python3

import os
import rclpy
import threading
import time
import subprocess
import numpy as np
from pathlib import Path
from datetime import datetime
import telemoma
from ament_index_python.packages import get_package_share_directory
from telemoma.human_interface.teleop_policy import TeleopPolicy
from importlib.machinery import SourceFileLoader
from .ur_core import UR5e


class ExperimentLogger:
    def __init__(self, save_dir=None):
        if save_dir is None:
            save_dir = Path(os.environ.get('TELEOP_LOG_ROOT', '~/ros2_ws/logs')) / 'replays'
        self.save_dir = Path(save_dir).expanduser()
        self.save_dir.mkdir(parents=True, exist_ok=True)
        self._reset()

    def _reset(self):
        self.timestamps = []
        self.eef_poses = []
        self.gripper_states = []
        self.phone_positions = []
        self.joint_positions = []
        self.events = []
        self.start_time = None
        self.recording = False

    def log_event(self, event_type):
        if not self.recording:
            return
        self.events.append((time.time() - self.start_time, event_type))

    def start(self):
        self._reset()
        self.recording = True
        self.start_time = time.time()
        print('[LOGGER] Recording started')

    def log(self, eef_obs, phone_pos, joint_pos):
        if not self.recording:
            return
        self.timestamps.append(time.time() - self.start_time)
        self.eef_poses.append(eef_obs[:7].copy())
        self.gripper_states.append(float(eef_obs[7]))
        self.phone_positions.append(phone_pos.copy() if phone_pos is not None else np.zeros(3))
        self.joint_positions.append(joint_pos.copy())

    def stop(self):
        if not self.recording:
            return
        self.recording = False
        if not self.timestamps:
            print('[LOGGER] No data recorded')
            return
        ts = datetime.now().strftime('%Y%m%d_%H%M%S')
        npz_path = self.save_dir / f'experiment_{ts}.npz'
        ev = np.array(self.events, dtype=object) if self.events else np.empty((0, 2), dtype=object)
        np.savez(npz_path,
                 t=np.array(self.timestamps),
                 eef=np.array(self.eef_poses),
                 gripper=np.array(self.gripper_states),
                 phone=np.array(self.phone_positions),
                 joints=np.array(self.joint_positions),
                 events=ev)
        print(f'[LOGGER] Saved {len(self.timestamps)} samples -> {npz_path}')
        replay_script = Path(get_package_share_directory('teleop_mit')) / 'scripts' / 'replay.py'
        if replay_script.exists():
            subprocess.Popen(['python3', str(replay_script), str(npz_path)])
        else:
            print(f'[LOGGER] Replay script not found: {replay_script}')

_DEFAULT_CONFIG = str(Path(telemoma.__path__[0]) / 'configs' / 'only_mobile_phone.py')

class TelemomaController:
    def __init__(self, start_node=True, teleop_config_path=None, robot_ip="192.168.0.101", robot="ur5e"):
        if teleop_config_path is None:
            teleop_config_path = _DEFAULT_CONFIG

        if start_node:
            rclpy.init()

        self.node = rclpy.create_node('teleop_MIT')

        self.teleop_config = SourceFileLoader('conf', teleop_config_path).load_module().teleop_config
        if robot == 'franka':
            from .franka_core import FrankaPanda
            self.env = FrankaPanda(self.node, robot_ip=robot_ip)
        else:
            self.env = UR5e(self.node, robot_ip=robot_ip)
        self.teleop = None
        self.thread = None
        self.running = False

    def start(self):
        self.running = True
        self.node.get_logger().info("Teleoperation starting")
        self.obs = self.env.reset()
        self.teleop = TeleopPolicy(self.teleop_config)

        self.teleop.start()
        self.node.get_logger().info("Teleoperation started")
        self.thread = threading.Thread(target=self.run)
        self.thread.start()

    def run(self):
        spin_thread = threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True)
        spin_thread.start()

        phone_policy = self.teleop.interfaces.get('mobile_phone')
        self.logger = ExperimentLogger()
        was_recording = False
        was_connected = True
        prev_gripper = None

        while rclpy.ok() and self.running:
            try:
                action = self.teleop.get_action(self.obs)
                self.obs, _, _, _ = self.env.step(action)

                now_connected = self.env.connected
                if not now_connected and was_connected:
                    self.logger.log_event('collision')
                elif now_connected and not was_connected:
                    self.logger.log_event('reconnect')
                was_connected = now_connected

                if phone_policy is not None:
                    now_recording = phone_policy.experiment_running
                    if now_recording and not was_recording:
                        self.logger.start()
                    elif not now_recording and was_recording:
                        self.logger.stop()
                    if now_recording:
                        phone_pos = phone_policy._state['right'].get('pos')
                        self.logger.log(self.obs['right'], phone_pos, self.env.joint_positions)
                        cur_gripper = self.obs['right'][7]
                        if prev_gripper is not None and cur_gripper != prev_gripper:
                            self.logger.log_event('gripper')
                        prev_gripper = cur_gripper
                    was_recording = now_recording
            except KeyboardInterrupt:
                self.shutdown_helper()
                break

    def stop(self):
        print("Exit Detected")
        self.running = False
        if hasattr(self, 'logger'):
            self.logger.stop()
        self.env.stop()
        if self.teleop is not None:
            self.teleop.stop()
        if self.thread is not None:
            self.thread.join()
        self.node.get_logger().info("Exit Cleanly")
        self.node.destroy_node()

    def shutdown_helper(self):
        self.stop()


def main():
    controller = TelemomaController()
    controller.start()

if __name__ == "__main__":
    main()
