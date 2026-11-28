"""Shared core autonomy launch file (used by both sim.launch.py and real.launch.py)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('amr_robot')
    mode = LaunchConfiguration('mode')

    config_file = PythonExpression([
        f"'{os.path.join(pkg_share, 'config')}/'",
        " + ('fast_mode.yaml' if '", mode, "' == 'fast' else 'safe_mode.yaml')"
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'mode',
            default_value='safe',
            description='Control speed profile: safe or fast',
        ),
        Node(
            package='amr_robot',
            executable='lane_node',
            name='lane_node',
            output='screen',
        ),
        Node(
            package='amr_robot',
            executable='obstacle_node',
            name='obstacle_node',
            output='screen',
        ),
        Node(
            package='amr_robot',
            executable='control_node',
            name='control_node',
            parameters=[config_file],
            output='screen',
        ),
        # TODO(M1, M4): Add robot_localization ekf_node and robot_state_publisher here.
    ])
