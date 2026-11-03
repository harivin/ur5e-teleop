from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

DEFAULT_ROBOT_IP = {'ur5e': '192.168.0.101', 'franka': '192.168.1.1'}


def _setup(context):
    robot = LaunchConfiguration('robot').perform(context)
    if robot not in DEFAULT_ROBOT_IP:
        raise RuntimeError(f"robot:={robot} unknown; use one of {list(DEFAULT_ROBOT_IP)}")
    robot_ip = LaunchConfiguration('robot_ip').perform(context) or DEFAULT_ROBOT_IP[robot]

    actions = []
    if robot == 'ur5e':  # the Franka Hand is driven by the Franka bridge instead
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('robotiq_hande_ros2_driver'), 'launch', 'gripper_bringup.launch.py'
                ])
            ]),
            launch_arguments={'robot_ip': robot_ip}.items()
        ))

    actions.append(Node(
        package='teleop_mit',
        executable='main_ur',
        name='teleop_mit',
        parameters=[{'robot_ip': robot_ip, 'robot': robot}],
        output='screen',
        additional_env={'PYTHONUNBUFFERED': '1'},
        respawn=True,
        respawn_delay=3.0
    ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='ur5e', description='ur5e or franka'),
        DeclareLaunchArgument('robot_ip', default_value='',
                              description='defaults: ur5e 192.168.0.101, franka 192.168.1.1'),
        OpaqueFunction(function=_setup),
    ])
