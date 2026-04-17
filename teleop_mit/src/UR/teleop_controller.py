#!/usr/bin/env python3

import rclpy
import threading
from pathlib import Path
from telemoma.human_interface.teleop_policy import TeleopPolicy
from importlib.machinery import SourceFileLoader
from .ur_core import UR5e

_DEFAULT_CONFIG = str(Path(__file__).parent.parent /
                      'telemoma/telemoma/configs/only_mobile_phone.py')

class TelemomaController:
    def __init__(self, start_node=True, teleop_config_path=None, robot_ip="192.168.0.101"):
        if teleop_config_path is None:
            teleop_config_path = _DEFAULT_CONFIG

        if start_node:
            rclpy.init()

        self.node = rclpy.create_node('teleop_MIT')

        self.teleop_config = SourceFileLoader('conf', teleop_config_path).load_module().teleop_config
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
        # Spin the node in a separate thread to ensure callbacks (like joint states) are processed
        spin_thread = threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True)
        spin_thread.start()

        while rclpy.ok() and self.running:
            try:
                action = self.teleop.get_action(self.obs)
                self.obs, _, _, _ = self.env.step(action)
            except KeyboardInterrupt:
                self.shutdown_helper()
                break
    def stop(self):
        print("Exit Detected")
        self.running = False
        self.env.stop()
        if self.teleop is not None:
            self.teleop.stop()
        if self.thread is not None:
            self.thread.join()  # Wait for the thread to finish
        self.node.get_logger().info("Exit Cleanly")
        self.node.destroy_node()

    def shutdown_helper(self):
        self.stop()


def main():
    controller = TelemomaController()
    controller.start()

if __name__ == "__main__":

    main()