#!/usr/bin/env python3
import rclpy
from pathlib import Path
import telemoma
from .teleop_controller import TelemomaController

_DEFAULT_CONFIG = str(Path(telemoma.__path__[0]) / 'configs' / 'only_mobile_phone.py')


def _parse_cameras(spec):
    """'wrist=0,scene=2:10' -> [(name, source index, mirror index or None), ...]"""
    cameras = []
    for item in spec.split(','):
        item = item.strip()
        if not item:
            continue
        name, _, dev = item.rpartition('=')
        dev = dev if name else item
        name = name.strip() or f'cam{dev.split(":")[0]}'
        src, _, mirror = dev.partition(':')
        cameras.append((name, int(src), int(mirror) if mirror else None))
    return cameras


def main():
    rclpy.init()

    tmp_node = rclpy.create_node('teleop_param_reader')
    tmp_node.declare_parameter('robot_ip', '192.168.0.101')
    tmp_node.declare_parameter('cameras', 'integrated=0,brio=2')
    tmp_node.declare_parameter('task', '')
    robot_ip = tmp_node.get_parameter('robot_ip').get_parameter_value().string_value
    cameras_str = tmp_node.get_parameter('cameras').get_parameter_value().string_value
    task = tmp_node.get_parameter('task').get_parameter_value().string_value
    tmp_node.destroy_node()

    controller = TelemomaController(
        start_node=False,
        teleop_config_path=_DEFAULT_CONFIG,
        robot_ip=robot_ip,
        cameras=_parse_cameras(cameras_str),
        task=task
    )
    controller.start()

    try:
        controller.thread.join()
    except KeyboardInterrupt:
        pass
    finally:
        controller.stop()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
