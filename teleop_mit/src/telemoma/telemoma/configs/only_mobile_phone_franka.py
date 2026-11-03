import numpy as np
from telemoma.configs.base_config import teleop_config

teleop_config.arm_right_controller = 'mobile_phone'
teleop_config.interface_kwargs.mobile_phone = dict(
    address='0.0.0.0',
    port={'right': 6789, 'left': None},
    # Franka Panda: its base sits turned 90 deg from the UR's relative to the operator, so the phone
    # axes map straight through: phone right -> robot +x, phone top (forward) -> robot +y, up -> +z.
    # (With the UR mapping, phone right moved the Panda forward and phone forward moved it left.)
    coordinate_change=np.eye(3),
    # Rotations use the same axes as positions (as in the UR config)
    rot_matrix=np.eye(3),
)
