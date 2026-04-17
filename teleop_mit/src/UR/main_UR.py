#!/usr/bin/env python3
import threading
import tkinter as tk
import queue
import rclpy
import os
import subprocess
from pathlib import Path

_DEFAULT_CONFIG = str(Path(__file__).parent.parent /
                      'telemoma/telemoma/configs/only_mobile_phone.py')

from .teleop_controller import TelemomaController

class RobotControllerApp:
    def __init__(self, root, config_path, robot_ip="192.168.0.101"):
        self.root = root
        self.root.title("Robot Controller")
        self.root.geometry("500x300")

        self.config_path = config_path
        self.robot_ip    = robot_ip

        self.gui_queue = queue.Queue()

        self.status_label = tk.Label(root, text="Standby")
        self.status_label.pack(pady=10)

        self.root.after(100, self.process_queue)
        self.root.protocol("WM_DELETE_WINDOW", self.on_closing)

        self.robot_running = False
        self.controller    = None

        self.root.after(1000, self.enable_robot)

    def enable_robot(self):
        # Connects directly to robot via ur_rtde, no ROS driver launch needed.
        self.controller = TelemomaController(
            start_node=False,
            teleop_config_path=self.config_path,
            robot_ip=self.robot_ip
        )
        self.controller.start()

    def process_queue(self):
        while not self.gui_queue.empty():
            message = self.gui_queue.get()
            if message[0] == "update_status":
                self.root.after(0, lambda m=message[1]: self.status_label.config(text=m))
            elif message[0] == "enable_robot":
                if not self.robot_running:
                    threading.Thread(target=self.enable_robot).start()
                    self.robot_running = True
        self.root.after(500, self.process_queue)

    def on_closing(self):
        print("Exit Detected")
        if self.controller is not None:
            self.controller.stop()
        if rclpy.ok():
            rclpy.shutdown()
        self.root.destroy()


def main():
    rclpy.init()
    import argparse
    parser = argparse.ArgumentParser(description='Teleoperation Controller for UR5e')
    parser.add_argument('--teleop_config', type=str, default=_DEFAULT_CONFIG)
    parser.add_argument('--robot_ip', type=str, default='192.168.0.101')
    args = parser.parse_args()

    gripper_proc = subprocess.Popen(
        ['ros2', 'launch', 'robotiq_hande_ros2_driver', 'gripper_bringup.launch.py',
         f'robot_ip:={args.robot_ip}'],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
    )

    root = tk.Tk()
    app  = RobotControllerApp(root, args.teleop_config, args.robot_ip)
    root.mainloop()

    gripper_proc.terminate()

if __name__ == "__main__":
    main()
