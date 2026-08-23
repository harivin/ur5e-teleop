#!/usr/bin/env python3

import rclpy
import threading
import time
import json
import os
import fcntl
import struct
import subprocess
import cv2
import numpy as np
from pathlib import Path
from datetime import datetime
import telemoma
from ament_index_python.packages import get_package_share_directory
from telemoma.human_interface.teleop_policy import TeleopPolicy
from importlib.machinery import SourceFileLoader
from .ur_core import UR5e


V4L2_BUF_TYPE_VIDEO_OUTPUT = 2
V4L2_FIELD_NONE = 1
V4L2_PIX_FMT_YUV420 = ord('Y') | ord('U') << 8 | ord('1') << 16 | ord('2') << 24
VIDIOC_S_FMT = 0xC0D05605


def _v4l2_model(dev):
    try:
        return Path(f'/sys/class/video4linux/video{dev}/name').read_text().strip()
    except OSError:
        return 'unknown'


def _open_mirror(dev, width, height):
    """Configure a v4l2loopback node for YUV420 output and return its fd."""
    fd = os.open(f'/dev/video{dev}', os.O_RDWR)
    fmt = bytearray(208)
    struct.pack_into('<I', fmt, 0, V4L2_BUF_TYPE_VIDEO_OUTPUT)
    struct.pack_into('<I', fmt, 8, width)
    struct.pack_into('<I', fmt, 12, height)
    struct.pack_into('<I', fmt, 16, V4L2_PIX_FMT_YUV420)
    struct.pack_into('<I', fmt, 20, V4L2_FIELD_NONE)
    struct.pack_into('<I', fmt, 24, width)
    struct.pack_into('<I', fmt, 28, width * height * 3 // 2)
    try:
        fcntl.ioctl(fd, VIDIOC_S_FMT, fmt)
    except OSError:
        os.close(fd)
        raise
    return fd


class CameraStream:
    """One camera, read continuously: always mirrored to a loopback, written to disk while recording."""

    def __init__(self, name, device, mirror=None, width=640, height=480, fps=30):
        self.name = name
        self.device = device
        self.mirror = mirror
        self.width = width
        self.height = height
        self.fps = fps
        self.cap = None
        self.mirror_fd = None
        self.size = None
        self.thread = None
        self.running = False
        self._lock = threading.Lock()
        self._writer = None
        self._times = None
        self._start_time = 0.0

    def open(self):
        cap = cv2.VideoCapture(f'/dev/video{self.device}', cv2.CAP_V4L2)
        if not cap.isOpened():
            cap.release()
            return False
        # UVC cameras default to uncompressed YUYV, which starves fps over USB.
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_FPS, self.fps)
        self.size = (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)),
                     int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        self.cap = cap
        if self.mirror is not None:
            try:
                self.mirror_fd = _open_mirror(self.mirror, *self.size)
            except OSError as e:
                print(f'[VIDEO] {self.name}: mirror /dev/video{self.mirror} failed ({e})')
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()
        return True

    def _loop(self):
        while self.running:
            ok, frame = self.cap.read()
            if not ok:
                break
            if self.mirror_fd is not None:
                try:
                    os.write(self.mirror_fd,
                             cv2.cvtColor(frame, cv2.COLOR_BGR2YUV_I420).tobytes())
                except OSError:
                    pass
            with self._lock:
                if self._writer is not None:
                    self._times.append(time.time() - self._start_time)
                    self._writer.write(frame)

    def begin_record(self, path, start_time):
        writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*'MJPG'),
                                 self.fps, self.size)
        if not writer.isOpened():
            print(f'[VIDEO] {self.name} writer failed; not recording this camera')
            return None
        with self._lock:
            self._writer = writer
            self._times = []
            self._start_time = start_time
        return True

    def end_record(self):
        with self._lock:
            writer, times = self._writer, self._times
            self._writer = self._times = None
        if writer is not None:
            writer.release()
        return times or []

    def close(self):
        self.running = False
        if self.thread is not None:
            self.thread.join(timeout=2.0)
        self.end_record()
        if self.cap is not None:
            self.cap.release()
        if self.mirror_fd is not None:
            os.close(self.mirror_fd)


class VideoRecorder:
    """Holds every camera open for the whole session so the mirror never drops."""

    def __init__(self, cameras, width=640, height=480, fps=30):
        self.requested = list(cameras)
        self.streams = [CameraStream(n, d, m, width, height, fps) for n, d, m in cameras]
        self.fps = fps
        self.info = []

    def open_all(self):
        live = []
        for s in self.streams:
            if s.open():
                extra = f' -> mirror /dev/video{s.mirror}' if s.mirror_fd is not None else ''
                print(f'[VIDEO] {s.name} live {s.size[0]}x{s.size[1]}{extra}')
                live.append(s)
            else:
                print(f'[VIDEO] {s.name} (/dev/video{s.device}) could not be opened; skipping')
        self.streams = live
        if self.requested and not live:
            print('[VIDEO] *** WARNING: no camera opened - RECORDINGS WILL HAVE NO VIDEO ***')
            print(f'[VIDEO] *** requested {[f"{n}=/dev/video{d}" for n, d, _ in self.requested]};'
                  ' odd-numbered nodes are metadata-only, and a busy node means'
                  ' another process holds it ***')

    def begin(self, save_dir, stem):
        self.info = []
        for s in self.streams:
            path = save_dir / f'{stem}_{s.name}.avi'
            if s.begin_record(path, time.time()):
                self.info.append({'name': s.name, 'device': s.device, 'model': _v4l2_model(s.device),
                                  'width': s.size[0], 'height': s.size[1],
                                  'nominal_fps': self.fps, 'file': path.name})

    def end(self):
        return {f'{s.name}_t': np.array(s.end_record()) for s in self.streams}

    def close(self):
        for s in self.streams:
            s.close()


class ExperimentLogger:
    def __init__(self, save_dir='~/ziling_ws/logs/replays', video=None, task='', robot_ip=''):
        self.save_dir = Path(save_dir).expanduser()
        self.save_dir.mkdir(parents=True, exist_ok=True)
        self.video = video
        self.task = task
        self.robot_ip = robot_ip
        self._reset()

    def _reset(self):
        self.timestamps = []
        self.eef_poses = []
        self.gripper_states = []
        self.phone_poses = []
        self.joint_positions = []
        self.commands = []
        self.events = []
        self.stem = None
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
        self.stem = f"experiment_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
        if self.video is not None:
            self.video.begin(self.save_dir, self.stem)
        print('[LOGGER] Recording started')

    def log(self, eef_obs, phone_pos, phone_quat, joint_pos, command):
        if not self.recording:
            return
        self.timestamps.append(time.time() - self.start_time)
        self.eef_poses.append(eef_obs[:7].copy())
        self.gripper_states.append(float(eef_obs[7]))
        pos = phone_pos if phone_pos is not None else np.zeros(3)
        quat = phone_quat if phone_quat is not None else np.r_[np.zeros(3), 1.0]
        self.phone_poses.append(np.r_[pos, quat])
        self.joint_positions.append(joint_pos.copy())
        # NaN marks a step where no servoL command reached the robot.
        self.commands.append(command.copy() if command is not None else np.full(6, np.nan))

    def stop(self):
        if not self.recording:
            return
        self.recording = False
        video_times = self.video.end() if self.video is not None else {}
        if not self.timestamps:
            print('[LOGGER] No data recorded')
            return
        npz_path = self.save_dir / f'{self.stem}.npz'
        meta = {
            'task': self.task,
            'robot_ip': self.robot_ip,
            'start_wall_time': self.start_time,
            'duration_s': self.timestamps[-1],
            'n_samples': len(self.timestamps),
            'cameras': self.video.info if self.video is not None else [],
        }
        np.savez(npz_path,
                 t=np.array(self.timestamps),
                 eef=np.array(self.eef_poses),
                 gripper=np.array(self.gripper_states),
                 phone=np.array(self.phone_poses),
                 joints=np.array(self.joint_positions),
                 cmd=np.array(self.commands),
                 event_t=np.array([e[0] for e in self.events], dtype=np.float64),
                 event_type=np.array([e[1] for e in self.events], dtype='U16'),
                 meta=np.array(json.dumps(meta)),
                 **video_times)
        frames = ' '.join(f'{k[:-2]}={len(v)}' for k, v in video_times.items())
        print(f'[LOGGER] Saved {len(self.timestamps)} samples {frames} -> {npz_path}')
        replay_script = Path(get_package_share_directory('teleop_mit')) / 'scripts' / 'replay.py'
        if replay_script.exists():
            subprocess.Popen(['python3', str(replay_script), str(npz_path)])
        else:
            print(f'[LOGGER] Replay script not found: {replay_script}')

_DEFAULT_CONFIG = str(Path(telemoma.__path__[0]) / 'configs' / 'only_mobile_phone.py')

class TelemomaController:
    def __init__(self, start_node=True, teleop_config_path=None, robot_ip="192.168.0.101",
                 cameras=(), task=''):
        if teleop_config_path is None:
            teleop_config_path = _DEFAULT_CONFIG

        if start_node:
            rclpy.init()

        self.node = rclpy.create_node('teleop_MIT')

        self.teleop_config = SourceFileLoader('conf', teleop_config_path).load_module().teleop_config
        self.env = UR5e(self.node, robot_ip=robot_ip)
        self.cameras = cameras
        self.task = task
        self.robot_ip = robot_ip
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
        self.video = VideoRecorder(self.cameras) if self.cameras else None
        if self.video is not None:
            self.video.open_all()
        self.logger = ExperimentLogger(video=self.video, task=self.task,
                                       robot_ip=self.robot_ip)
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
                        phone_state = phone_policy._state['right']
                        self.logger.log(self.obs['right'],
                                        phone_state.get('pos'), phone_state.get('quat'),
                                        self.env.joint_positions, self.env.last_command)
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
        if getattr(self, 'video', None) is not None:
            self.video.close()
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
