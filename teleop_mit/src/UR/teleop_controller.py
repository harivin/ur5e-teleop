#!/usr/bin/env python3

import rclpy
import threading
import queue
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

# V4L2 maps 3 to auto exposure and 1 to manual; the others are plain booleans.
V4L2_EXPOSURE_MANUAL = 1
V4L2_EXPOSURE_AUTO = 3
CAMERA_CONTROLS = (
    ('auto_exposure', cv2.CAP_PROP_AUTO_EXPOSURE),
    ('exposure', cv2.CAP_PROP_EXPOSURE),
    ('auto_wb', cv2.CAP_PROP_AUTO_WB),
    ('wb_temperature', cv2.CAP_PROP_WB_TEMPERATURE),
    ('autofocus', cv2.CAP_PROP_AUTOFOCUS),
    ('focus', cv2.CAP_PROP_FOCUS),
    ('gain', cv2.CAP_PROP_GAIN),
    ('brightness', cv2.CAP_PROP_BRIGHTNESS),
)

CONVENTIONS = {
    'time_base': 'every *_t array is monotonic seconds since meta.clock.start_monotonic',
    'units': 'metres, radians, seconds, amperes, newtons',
    'eef': 'TCP pose in the robot base frame: position then quaternion',
    'eef_quaternion_order': 'xyzw (scipy.spatial.transform.Rotation.as_quat)',
    'cmd': 'servoL argument in the robot base frame: position then rotation vector',
    'target_pre_limit': 'same frame and layout as cmd, before the speed limiter',
    'target_tcp': 'controller-side target, position then rotation vector',
    'rotation_vector': 'axis-angle, magnitude is the angle in radians (UR native)',
    'phone': 'ARKit world frame: position then quaternion',
    'phone_quaternion_order': 'xyzw after receipt; the UDP wire carries wxyz',
    'joints': 'base, shoulder, elbow, wrist1, wrist2, wrist3',
    'gripper': 'commanded state, 0 open and 1 closed',
    'invalid_samples': 'NaN with a matching *_valid flag; never a zero placeholder',
}

ROBOT_DTYPE = np.dtype([
    ('t', '<f8'),
    ('eef', '<f8', (7,)),
    ('eef_valid', '?'),
    ('joints', '<f8', (6,)),
    ('joint_vel', '<f8', (6,)),
    ('joint_current', '<f8', (6,)),
    ('tcp_speed', '<f8', (6,)),
    ('tcp_force', '<f8', (6,)),
    ('target_tcp', '<f8', (6,)),
    ('target_q', '<f8', (6,)),
    ('robot_valid', '?'),
    ('cmd', '<f8', (6,)),
    ('cmd_valid', '?'),
    ('target_pre_limit', '<f8', (6,)),
    ('target_pre_limit_valid', '?'),
    ('limiter_active', '?'),
    ('jump_rejected', '?'),
    ('stale_hold', '?'),
    ('gripper', '<f8'),
    ('phone', '<f8', (7,)),
    ('phone_valid', '?'),
])

PACKET_DTYPE = np.dtype([
    ('t', '<f8'),
    ('phone_t', '<f8'),
    ('phone_wall', '<f8'),
    ('seq', '<i8'),
    ('command', 'S24'),
    ('pos', '<f8', (3,)),
    ('quat', '<f8', (4,)),
    ('pose_valid', '?'),
    ('tracking', 'S28'),
    ('accepted', '?'),
    ('reject', 'S12'),
])


def _git_info(path):
    """Commit and dirty flag for whichever repo holds `path`, if any."""
    path = str(path)
    try:
        rev = subprocess.run(['git', '-C', path, 'rev-parse', 'HEAD'],
                             capture_output=True, text=True, timeout=5)
        if rev.returncode != 0:
            return {'repo': path, 'commit': None, 'error': rev.stderr.strip()}
        status = subprocess.run(['git', '-C', path, 'status', '--porcelain'],
                                capture_output=True, text=True, timeout=10)
        return {'repo': path, 'commit': rev.stdout.strip(),
                'dirty': bool(status.stdout.strip())}
    except (OSError, subprocess.SubprocessError) as e:
        return {'repo': path, 'commit': None, 'error': str(e)}


def _code_versions():
    return {
        'installed': _git_info(Path(__file__).resolve().parent),
        'telemoma_source': _git_info(Path(telemoma.__path__[0]).resolve()),
        'telemoma_path': telemoma.__path__[0],
    }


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

    def __init__(self, name, device, mirror=None, width=640, height=480, fps=30,
                 fix_controls=True):
        self.name = name
        self.device = device
        self.mirror = mirror
        self.width = width
        self.height = height
        self.fps = fps
        self.fix_controls = fix_controls
        self.controls = {}
        self.cap = None
        self.mirror_fd = None
        self.size = None
        self.thread = None
        self.running = False
        self._lock = threading.Lock()
        self._writer = None
        self._times = None
        self._start_time = 0.0

    def _pin_controls(self):
        """Auto exposure/WB/focus make brightness and sharpness drift mid-episode."""
        self.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, V4L2_EXPOSURE_MANUAL)
        self.cap.set(cv2.CAP_PROP_AUTO_WB, 0)
        self.cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)

    def _read_controls(self):
        return {name: self.cap.get(prop) for name, prop in CAMERA_CONTROLS}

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
        if self.fix_controls:
            self._pin_controls()
        self.controls = self._read_controls()
        if self.fix_controls and self.controls.get('auto_exposure') == V4L2_EXPOSURE_AUTO:
            print(f'[VIDEO] {self.name}: driver refused manual exposure; '
                  'brightness will drift during episodes')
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
                    self._times.append(time.monotonic() - self._start_time)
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

    def __init__(self, cameras, width=640, height=480, fps=30, fix_controls=True):
        self.requested = list(cameras)
        self.streams = [CameraStream(n, d, m, width, height, fps, fix_controls)
                        for n, d, m in cameras]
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
            if s.begin_record(path, time.monotonic()):
                self.info.append({'name': s.name, 'device': s.device, 'model': _v4l2_model(s.device),
                                  'width': s.size[0], 'height': s.size[1],
                                  'nominal_fps': self.fps, 'file': path.name,
                                  'controls_pinned': s.fix_controls, 'controls': s.controls})

    def end(self):
        return {f'{s.name}_t': np.array(s.end_record()) for s in self.streams}

    def close(self):
        for s in self.streams:
            s.close()


class _StreamWriter:
    """Append-only dump of one numpy dtype, drained by a thread off the control loop."""

    SYNC_INTERVAL_SEC = 5.0

    def __init__(self, path, dtype):
        self.path = Path(path)
        self.dtype = dtype
        self.count = 0
        self._q = queue.Queue()
        self._fh = open(self.path, 'wb')
        self._thread = threading.Thread(target=self._drain, daemon=True)
        self._thread.start()

    def append(self, record):
        row = np.zeros(1, dtype=self.dtype)
        for name in self.dtype.names:
            value = record[name]
            if self.dtype[name].kind == 'S':
                # Commands and tracking labels arrive over the network unvalidated.
                value = str(value).encode('ascii', 'replace')[:self.dtype[name].itemsize]
            row[name] = value
        self.count += 1
        self._q.put(row)

    def _drain(self):
        last_sync = time.monotonic()
        stopping = False
        while not stopping:
            rows = []
            item = self._q.get()
            if item is None:
                stopping = True
            else:
                rows.append(item)
            while True:
                try:
                    item = self._q.get_nowait()
                except queue.Empty:
                    break
                if item is None:
                    stopping = True
                else:
                    rows.append(item)
            if rows:
                self._fh.write(np.concatenate(rows).tobytes())
            self._fh.flush()
            now = time.monotonic()
            if stopping or now - last_sync > self.SYNC_INTERVAL_SEC:
                os.fsync(self._fh.fileno())
                last_sync = now
        self._fh.close()

    def close(self):
        self._q.put(None)
        self._thread.join(timeout=10.0)

    def read_back(self):
        size = self.path.stat().st_size
        return np.fromfile(self.path, dtype=self.dtype,
                           count=size // self.dtype.itemsize)


class ExperimentLogger:
    """Writes an episode to disk as it happens, then folds it into one .npz.

    The teleop node respawns on crash, so nothing may sit only in memory.
    """

    def __init__(self, save_dir='~/ziling_ws/logs/replays', video=None, task='',
                 robot_ip='', setup=None):
        self.save_dir = Path(save_dir).expanduser()
        self.save_dir.mkdir(parents=True, exist_ok=True)
        self.video = video
        self.task = task
        self.robot_ip = robot_ip
        # Callable so phone app version and control mode are read per episode,
        # not once at node start before the phone has said anything.
        self._setup = setup or {}
        self.setup = {}
        self.stem = None
        self.start_time = None
        self.recording = False
        self._robot = None
        self._packets = None
        self._events = None
        self._last_t = 0.0

    def _paths(self):
        return {
            'robot': self.save_dir / f'{self.stem}_robot.bin',
            'packets': self.save_dir / f'{self.stem}_phone.bin',
            'events': self.save_dir / f'{self.stem}_events.jsonl',
            'meta': self.save_dir / f'{self.stem}_meta.json',
            'npz': self.save_dir / f'{self.stem}.npz',
        }

    def _meta(self, **extra):
        meta = {
            'task': self.task,
            'robot_ip': self.robot_ip,
            'clock': {
                'start_monotonic': self.start_time,
                'start_wall_unix': self.start_wall,
                'start_wall_iso': datetime.fromtimestamp(self.start_wall).isoformat(),
            },
            'conventions': CONVENTIONS,
            'setup': self.setup,
            'cameras': self.video.info if self.video is not None else [],
            'schema': {'robot': [n for n in ROBOT_DTYPE.names],
                       'packets': [f'pkt_{n}' for n in PACKET_DTYPE.names]},
        }
        meta.update(extra)
        return meta

    def _new_stem(self):
        base = f"experiment_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
        stem, n = base, 1
        # Stopping and restarting inside one second must not overwrite the episode.
        while any(self.save_dir.glob(f'{stem}.npz')) or any(self.save_dir.glob(f'{stem}_*')):
            stem = f'{base}_{n}'
            n += 1
        return stem

    def start(self):
        if self.recording:
            return
        self.start_time = time.monotonic()
        self.start_wall = time.time()
        self.setup = self._setup() if callable(self._setup) else self._setup
        self.stem = self._new_stem()
        self._last_t = 0.0
        paths = self._paths()
        if self.video is not None:
            self.video.begin(self.save_dir, self.stem)
        self._robot = _StreamWriter(paths['robot'], ROBOT_DTYPE)
        self._packets = _StreamWriter(paths['packets'], PACKET_DTYPE)
        self._events = open(paths['events'], 'w')
        # Written before any sample so a crashed episode is still identifiable.
        paths['meta'].write_text(json.dumps(self._meta(complete=False), indent=2))
        self.recording = True
        print(f'[LOGGER] Recording started -> {self.stem}')

    def log_event(self, event_type):
        if not self.recording:
            return
        self._events.write(json.dumps({'t': time.monotonic() - self.start_time,
                                       'type': str(event_type)}) + '\n')
        self._events.flush()

    def log(self, snapshot, phone_pos, phone_quat):
        if not self.recording:
            return
        self._last_t = time.monotonic() - self.start_time
        valid = phone_pos is not None and phone_quat is not None
        phone = np.r_[phone_pos, phone_quat] if valid else np.full(7, np.nan)
        self._robot.append({'t': self._last_t, 'phone': phone, 'phone_valid': valid,
                            **snapshot})

    def log_packets(self, packets):
        if not self.recording:
            return
        for pkt in packets:
            # Rebased onto the episode clock; both are time.monotonic().
            self._packets.append({**pkt, 't': pkt['t'] - self.start_time})

    def stop(self):
        if not self.recording:
            return
        self.recording = False
        video_times = self.video.end() if self.video is not None else {}
        paths = self._paths()
        self._robot.close()
        self._packets.close()
        self._events.close()

        n_robot, n_packets = self._robot.count, self._packets.count
        if not n_robot and not n_packets:
            print('[LOGGER] No data recorded')
            for key in ('robot', 'packets', 'events'):
                paths[key].unlink(missing_ok=True)
            return

        meta = self._meta(complete=True, duration_s=self._last_t,
                          n_samples=n_robot, n_packets=n_packets)
        paths['meta'].write_text(json.dumps(meta, indent=2))
        npz_path = consolidate(paths, meta, video_times)
        for key in ('robot', 'packets', 'events', 'meta'):
            paths[key].unlink(missing_ok=True)

        frames = ' '.join(f'{k[:-2]}={len(v)}' for k, v in video_times.items())
        print(f'[LOGGER] Saved {n_robot} samples {n_packets} phone packets '
              f'{frames} -> {npz_path}')
        replay_script = Path(get_package_share_directory('teleop_mit')) / 'scripts' / 'replay.py'
        if replay_script.exists():
            subprocess.Popen(['python3', str(replay_script), str(npz_path)])
        else:
            print(f'[LOGGER] Replay script not found: {replay_script}')


def consolidate(paths, meta, video_times):
    """Fold the streamed episode files into one .npz. Also used by scripts/recover.py."""
    arrays = {}
    for path, dtype, prefix in ((paths['robot'], ROBOT_DTYPE, ''),
                                (paths['packets'], PACKET_DTYPE, 'pkt_')):
        size = Path(path).stat().st_size
        rows = np.fromfile(path, dtype=dtype, count=size // dtype.itemsize)
        for name in dtype.names:
            column = rows[name]
            arrays[f'{prefix}{name}'] = column.astype('U') if column.dtype.kind == 'S' else column

    events = []
    with open(paths['events']) as fh:
        for line in fh:
            line = line.strip()
            if line:
                events.append(json.loads(line))

    npz_path = Path(paths['npz'])
    np.savez(npz_path,
             event_t=np.array([e['t'] for e in events], dtype=np.float64),
             event_type=np.array([e['type'] for e in events], dtype='U24'),
             meta=np.array(json.dumps(meta)),
             **arrays,
             **video_times)
    return npz_path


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
                                       robot_ip=self.robot_ip,
                                       setup=lambda: self._setup_record(phone_policy))
        was_recording = False
        was_connected = True
        prev_gripper = None
        prev_tracking = ''
        prev_mode = getattr(phone_policy, 'control_mode', '')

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

                    # Drained every step, recording or not, so the log never backs up.
                    packets = phone_policy.drain_packets()['right']
                    tracking = phone_policy.phone_reader.tracking_state['right']
                    if tracking != prev_tracking:
                        if tracking and tracking != 'normal':
                            self.logger.log_event('tracking_lost')
                        elif tracking == 'normal' and prev_tracking:
                            self.logger.log_event('tracking_ok')
                        prev_tracking = tracking

                    mode = phone_policy.control_mode
                    if mode != prev_mode:
                        self.logger.log_event(f'mode:{mode}')
                        prev_mode = mode

                    if now_recording:
                        self.logger.log_packets(packets)
                        phone_state = phone_policy._state['right']
                        self.logger.log(self.env.record_snapshot(),
                                        phone_state.get('pos'), phone_state.get('quat'))
                        cur_gripper = self.obs['right'][7]
                        if prev_gripper is not None and cur_gripper != prev_gripper:
                            self.logger.log_event('gripper')
                        prev_gripper = cur_gripper
                    was_recording = now_recording
            except KeyboardInterrupt:
                self.shutdown_helper()
                break

    def _setup_record(self, phone_policy):
        gains = ('position_gain', 'rotation_gain', 'position_deadband',
                 'rotation_deadband', 'max_pos_speed', 'max_rot_speed')
        return {
            'code': _code_versions(),
            'phone_app_version': getattr(phone_policy, 'app_version', ''),
            'control_mode': getattr(phone_policy, 'control_mode', ''),
            # The mode name alone is not enough: it can change mid-episode, and
            # these gains are what actually map phone motion to robot motion.
            'control_gains': {k: getattr(phone_policy, k, None) for k in gains},
            'robot': self.env.setup_record(),
        }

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
