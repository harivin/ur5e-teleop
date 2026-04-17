from telemoma.utils.general_utils import AttrDict

teleop_config = AttrDict(
    arm_left_controller=None,
    arm_right_controller=None,
    base_controller=None,
    torso_controller=None,
    interface_kwargs=AttrDict(
        mobile_phone={},
    )
)