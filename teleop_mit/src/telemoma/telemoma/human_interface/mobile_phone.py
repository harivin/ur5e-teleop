import socket
import numpy as np

import time
import copy
import threading
from queue import Queue, Empty
from typing import Dict
from scipy.spatial.transform import Rotation
from telemoma.human_interface.teleop_core import BaseTeleopInterface, TeleopAction, TeleopObservation
from telemoma.utils.general_utils import run_threaded_command


BUFFER_SIZE = 4096
JITTER_QUEUE_SIZE = 1  # max buffered packets per side (~67ms at 60Hz), matches max burst size

class iPhoneReader:

    def __init__(self, address, port) -> None:
        self.ADDRESS = address
        self.PORT = port

        self.running = True

        self.socket = {
            'right': None,
            'left': None,
        }

        # One FIFO queue per side — recv threads push, get_pose pops one per call
        self._queue = {
            'right': Queue(maxsize=JITTER_QUEUE_SIZE),
            'left':  Queue(maxsize=JITTER_QUEUE_SIZE),
        }

        self.stats = {
            side: {'total': 0, 'bad': 0, 'last_recv': None, 'max_gap': 0.0,
                   'burst_count': 0, 'burst_size': 0, 'max_burst': 0}
            for side in ['right', 'left']
        }
        self._burst_window = 0.010  # packets within 10ms = burst
        self._stats_last_print = time.time()
        self.freeze_threshold = 0.5
        self.connected = {'right': False, 'left': False}
        self.disconnect_threshold = 2.0
        # <Start> can be dropped by the queue if immediately followed by <Track> bursts.
        # Latch it here so _update_internal_state never misses it.
        self._start_seen = {'right': False, 'left': False}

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
                    if time.time() - self.stats[side]['last_recv'] > self.disconnect_threshold:
                        print(f'[DISCONNECTED] {side} iPhone disconnected')
                        self.connected[side] = False
                continue

            now = time.time()
            if self.stats[side]['last_recv'] is not None:
                gap = now - self.stats[side]['last_recv']
                if gap > self.freeze_threshold:
                    print(f'[FREEZE] {side}: {gap:.3f}s gap between packets')
                if gap > self.stats[side]['max_gap']:
                    self.stats[side]['max_gap'] = gap
                # Burst detection: consecutive packets within burst window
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

            parsed = self._parse(data.decode('utf8'), side)
            if parsed is not None:
                if parsed['command'] == '<Start>':
                    self._start_seen[side] = True
                # Drop oldest if full — keeps queue fresh, prevents stale burst buildup
                if self._queue[side].full():
                    try:
                        self._queue[side].get_nowait()
                    except Empty:
                        pass
                self._queue[side].put_nowait(parsed)

            if time.time() - self._stats_last_print >= 5.0:
                for s in ['right', 'left']:
                    st = self.stats[s]
                    if st['total'] > 0:
                        print(f'[STATS] {s}: {st["total"]} pkts | {st["bad"]} bad | '
                              f'max gap {st["max_gap"]:.3f}s | '
                              f'bursts {st["burst_count"]} | max burst {st["max_burst"]}')
                self._stats_last_print = time.time()

    def _parse(self, data_strings, side):
        raw = data_strings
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
                pos=params[:3] if command in ['<Start>', '<Track>', '<End>'] else np.zeros(3),
                quat=np.r_[params[4:7], params[3]] if command in ['<Start>', '<Track>', '<End>'] else np.r_[np.zeros(3), 1],
            )
        except ValueError:
            self.stats[side]['bad'] += 1
            print(f'[BAD PKT] {side}: Failed to parse: {parts}')
        except IndexError as e:
            self.stats[side]['bad'] += 1
            print(f'[BAD PKT] {side}: IndexError: {e}')
        return None

    def get_pose(self):
        """Pop one packet per side from the jitter buffer (non-blocking)."""
        pose_dict = {'right': None, 'left': None}
        for side in ['right', 'left']:
            try:
                pose_dict[side] = self._queue[side].get_nowait()
            except Empty:
                pass
        return pose_dict, ""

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
        self.position_gain = 0.5
        self.coordinate_change = coordinate_change if coordinate_change is not None else np.eye(3)
        self.rot_matrix = rot_matrix if rot_matrix is not None else np.eye(3)

        self.target_gripper = {'right': 1, 'left': 1}
        self.experiment_running = False  # NEW

        self.phone_reader = iPhoneReader(address, port)
        self.reset_state()

    def start(self):
        run_threaded_command(self._update_internal_state)

    def stop(self):
        self.running = False
        self.phone_reader.stop()


    def reset_state(self) -> None:
        self._state = {
            'right': {
                "pos": None,
                "quat": None,
                "movement_enabled": False,
                "controller_on": True,
                "prev_gripper": False,
                "gripper_toggle": False,
                "command": None,
            },

            'left': {
                "pos": None,
                "quat": None,
                "movement_enabled": False,
                "controller_on": True,
                "prev_gripper": False,
                "gripper_toggle": False,
                "command": None,
            },
            'buttons': {}
        }



        self.reset_origin = {'right': False, 'left': False}
        self.robot_origin = {'right': None, 'left': None}
        self.phone_origin = {'right': None, 'left': None}

    def _update_internal_state(self):
        while self.running:
            time.sleep(1.0 / 60.0)
            try:
                pose, _ = self.phone_reader.get_pose()
                for side in pose:
                    if pose[side] is None:
                        self._state[side]["movement_enabled"] = False
                        self._state[side]["controller_on"] = False
                        continue
                    self._state[side]["controller_on"] = True
                    command, pos, quat = pose[side]['command'], pose[side]['pos'], pose[side]['quat']

                    if command == '<ExpStart>':  # NEW
                        if not self.experiment_running:
                            self.experiment_running = True
                            print('[EXPERIMENT] Started')
                        continue
                    if command == '<ExpStop>':  # NEW
                        if self.experiment_running:
                            self.experiment_running = False
                            print('[EXPERIMENT] Stopped')
                        continue

                    self._state[side]["movement_enabled"] = command in ['<Start>', '<Track>']
                    # Check latched flag in case <Start> was dropped from the queue
                    if self.phone_reader._start_seen[side]:
                        self.reset_origin[side] = True
                        self.phone_reader._start_seen[side] = False
                    self.reset_origin[side] = self.reset_origin[side] or (command == '<Start>')

                    new_gripper = command == '<Gripper>'
                    self._state[side]["gripper_toggle"] = new_gripper or self._state[side]["gripper_toggle"]
                    self._state[side]['command'] = command
                    if command in ['<Start>', '<Track>', '<End>']:
                        self._state[side]['pos']  = pos
                        self._state[side]['quat'] = quat
            except ValueError as e:
                print(e)
            except IndexError as e:
                print(e)


    def _calculate_action(self, robot_obs: Dict[str, np.ndarray], side: str) -> np.ndarray:
        # Read Sensor #
        phone_state = copy.deepcopy(self._state[side])
        self._state[side]["gripper_toggle"] = False

        delta_action = np.zeros(6)
        if self._state[side]['command'] is not None:
            if phone_state['movement_enabled']:
                # Read Observation
                robot_pos = np.array(robot_obs["cartesian_position"][:3])
                robot_quat = robot_obs["cartesian_position"][3:]

                # Reset Origin On Release #
                if self.reset_origin[side]:
                    if np.linalg.norm(phone_state["quat"][:3]) > 0.01 and np.linalg.norm(robot_quat) > 0.01:
                        self.robot_origin[side] = {"pos": robot_pos, "quat": robot_quat}
                        self.phone_origin[side] = {"pos": phone_state["pos"], "quat": phone_state["quat"]}

                        self.reset_origin[side] = False

                if self.robot_origin[side] is None or self.phone_origin[side] is None:
                    return None

                # Shared rotation objects
                R_p0 = Rotation.from_quat(self.phone_origin[side]["quat"])
                R_p  = Rotation.from_quat(phone_state["quat"])
                R_r0 = Rotation.from_quat(self.robot_origin[side]["quat"])
                R_r  = Rotation.from_quat(robot_quat)

                # Position: delta in ARKit world frame → rotate into phone-local frame
                # (cancels ARKit yaw so mapping is consistent across app restarts)
                delta_world = phone_state["pos"] - self.phone_origin[side]["pos"]
                delta_local = R_p0.inv().apply(delta_world)
                target_pos_offset = self.coordinate_change @ delta_local * self.position_gain
                robot_pos_offset = robot_pos - self.robot_origin[side]["pos"]
                pos_action = target_pos_offset - robot_pos_offset

                phone_euler = self.rot_matrix @ (R_p0.inv() * R_p).as_euler('xyz')
                R_desired = Rotation.from_euler('xyz', phone_euler) * R_r0
                euler_action = (R_desired * R_r.inv()).as_euler('xyz')
                delta_action = np.concatenate((pos_action, euler_action))
            elif phone_state['command'] == '<Reset>':
                delta_action = np.full(6, -1)

            if phone_state["gripper_toggle"]:
                self.target_gripper[side] = 1 - int(robot_obs["gripper_position"] > 0.5)
                delta_action = np.full(6, -2)

            self._state[side]['command'] = None

            # Prepare Return Values #
        action = np.concatenate([delta_action, [self.target_gripper[side]], [int(phone_state['movement_enabled'])]])
        action = action.clip(-2, 1)
        return action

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


if __name__=='__main__':
    pass
    # TEST BLOCK: Run this script to test the connection between Phone and Computer.
    # 1. Ensure your phone and computer are on the same Wi-Fi network.
    # 2. Input your COMPUTER'S IP address here (or "0.0.0.0" to listen on all interfaces).
    COMPUTER_IP = "0.0.0.0"
    # 3. Input the ports you set in the iPhone App (default is often 6000 for right).
    PORTS = {'right': 6789, 'left': None}

    print(f"Starting Phone Server on {COMPUTER_IP} with ports {PORTS}...")
    print("Please connect the iPhone app to this IP and Port.")

    reader = iPhoneReader(COMPUTER_IP, PORTS)

    try:
        while True:
            poses, _ = reader.get_pose()
            if poses['right'] or poses['left']:
                print(f"Received: {poses}")
            time.sleep(0.1)
    except KeyboardInterrupt:
        print("Stopping...")
        reader.stop()