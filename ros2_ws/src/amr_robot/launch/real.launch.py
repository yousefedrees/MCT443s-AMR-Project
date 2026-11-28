"""Real Raspberry Pi 4 hardware launch file (includes core.launch.py + hardware drivers)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('amr_robot')
    mode = LaunchConfiguration('mode')

    return LaunchDescription([
        DeclareLaunchArgument(
            'mode',
            default_value='safe',
            description='Control speed profile: safe or fast',
        ),
        Node(
            package='amr_robot',
            executable='esp32_bridge_node',
            name='esp32_bridge_node',
            output='screen',
        ),
        # TODO(M2): Add camera_ros node (OV5647 130-deg CSI) here once built on RPi 4.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_share, 'launch', 'core.launch.py')
            ),
            launch_arguments={'mode': mode}.items(),
        ),
    ])
