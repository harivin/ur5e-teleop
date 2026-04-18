#!/usr/bin/env python3
import rclpy
from pathlib import Path
import telemoma
from .teleop_controller import TelemomaController

_DEFAULT_CONFIG = str(Path(telemoma.__path__[0]) / 'configs' / 'only_mobile_phone.py')


def main():
    rclpy.init()

    tmp_node = rclpy.create_node('teleop_param_reader')
    tmp_node.declare_parameter('robot_ip', '192.168.0.101')
    robot_ip = tmp_node.get_parameter('robot_ip').get_parameter_value().string_value
    tmp_node.destroy_node()

    controller = TelemomaController(
        start_node=False,
        teleop_config_path=_DEFAULT_CONFIG,
        robot_ip=robot_ip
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
