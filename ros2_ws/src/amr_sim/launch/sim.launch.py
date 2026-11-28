"""Gazebo Harmonic simulation launch file (Laptop Only — includes amr_robot/core.launch.py)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description() -> LaunchDescription:
    robot_share = get_package_share_directory('amr_robot')
    mode = LaunchConfiguration('mode')

    return LaunchDescription([
        DeclareLaunchArgument(
            'mode',
            default_value='safe',
            description='Control speed profile: safe or fast',
        ),
        DeclareLaunchArgument(
            'task',
            default_value='1',
            description='Simulation track world: 1 (single-lane) or 2 (two-lane obstacles)',
        ),
        # TODO(M1): Launch Gazebo Harmonic (gz sim), spawn amr_gz.urdf.xacro, and start ros_gz_bridge.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(robot_share, 'launch', 'core.launch.py')
            ),
            launch_arguments={'mode': mode}.items(),
        ),
    ])
