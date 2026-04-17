from telemoma.configs.base_config import teleop_config

teleop_config.arm_right_controller = 'mobile_phone'
teleop_config.interface_kwargs.mobile_phone = dict(address = '0.0.0.0', port = {'right': 6789, 'left': None})
#teleop_config.interface_kwargs.mobile_phone = dict(address = '10.31.165.23', port = {'right': 6789, 'left': None})
