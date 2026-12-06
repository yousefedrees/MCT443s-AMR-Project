"""Shared core autonomy launch file (used by both sim.launch.py and real.launch.py)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('amr_robot')
    mode = LaunchConfiguration('mode')
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)

    lane_vision_config = os.path.join(pkg_share, 'config', 'lane_vision.yaml')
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
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock (/clock) when true',
        ),
        Node(
            package='amr_robot',
            executable='lane_node',
            name='lane_node',
            parameters=[lane_vision_config, {'use_sim_time': use_sim_time}],
            output='screen',
        ),
        Node(
            package='amr_robot',
            executable='obstacle_node',
            name='obstacle_node',
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
        ),
        Node(
            package='amr_robot',
            executable='control_node',
            name='control_node',
            parameters=[config_file, {'use_sim_time': use_sim_time}],
            output='screen',
        ),
        # TODO(M1, M4): Add robot_localization ekf_node and robot_state_publisher here.
    ])
