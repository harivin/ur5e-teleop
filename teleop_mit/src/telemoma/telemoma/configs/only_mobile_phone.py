import numpy as np
from telemoma.configs.base_config import teleop_config

teleop_config.arm_right_controller = 'mobile_phone'
teleop_config.interface_kwargs.mobile_phone = dict(
    address='0.0.0.0',
    port={'right': 6789, 'left': None},
    # Maps phone-local frame axes to robot axes (phone held portrait, screen up, camera facing ground).
    # Phone-local: X=phone right, Y=phone top (toward robot), Z=up.
    # Flip signs if an axis is inverted during testing.
    coordinate_change=np.array([[0, -1, 0],
                                 [1, 0, 0],
                                 [0, 0, 1]]),
    # Maps phone-local euler axes to robot euler axes.
    # Derived from position mapping: robot X is negative phone Y, robot Y is phone X, robot Z is phone Z.
    # Row i defines how phone euler angles contribute to robot euler[i].
    # Flip signs if an axis is still inverted after testing.
    rot_matrix=np.array([[ 0, -1,  0],   # robot roll is negative phone long axis roll
                          [ 1,  0,  0],   # robot pitch is phone tilt forward and back
                          [ 0,  0,  1]]), # robot yaw is phone yaw
)
