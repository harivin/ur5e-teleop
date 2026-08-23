from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot_ip_arg = DeclareLaunchArgument('robot_ip', default_value='192.168.0.101')
    robot_ip = LaunchConfiguration('robot_ip')

    # 'name=index' pairs over /dev/videoN; empty string disables video recording.
    cameras_arg = DeclareLaunchArgument('cameras', default_value='integrated=0,brio=2')
    cameras = LaunchConfiguration('cameras')

    task_arg = DeclareLaunchArgument('task', default_value='')
    task = LaunchConfiguration('task')

    gripper = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('robotiq_hande_ros2_driver'), 'launch', 'gripper_bringup.launch.py'
            ])
        ]),
        launch_arguments={'robot_ip': robot_ip}.items()
    )

    teleop = Node(
        package='teleop_mit',
        executable='main_ur',
        name='teleop_mit',
        parameters=[{'robot_ip': robot_ip, 'cameras': cameras, 'task': task}],
        output='screen',
        additional_env={'PYTHONUNBUFFERED': '1'},
        respawn=True,
        respawn_delay=3.0
    )

    return LaunchDescription([robot_ip_arg, cameras_arg, task_arg, gripper, teleop])
