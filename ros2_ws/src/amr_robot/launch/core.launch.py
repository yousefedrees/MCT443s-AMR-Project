"""Shared core autonomy launch file (used by both sim.launch.py and real.launch.py)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('amr_robot')
    mode = LaunchConfiguration('mode')
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    enable_ekf = LaunchConfiguration('enable_ekf')
    enable_viz = LaunchConfiguration('enable_viz')
    enable_lane_switch = ParameterValue(LaunchConfiguration('enable_lane_switch'), value_type=bool)
    obstacle_detect_dist_m = ParameterValue(
        LaunchConfiguration('obstacle_detect_dist_m'), value_type=float
    )
    obstacle_clear_dist_m = ParameterValue(
        LaunchConfiguration('obstacle_clear_dist_m'), value_type=float
    )
    odom_topic = PythonExpression([
        "'/odometry/filtered' if '",
        enable_ekf,
        "'.strip().lower() == 'true' else '/wheel/odom_raw'",
    ])

    lane_vision_config = os.path.join(pkg_share, 'config', 'lane_vision.yaml')
    ekf_config = os.path.join(pkg_share, 'config', 'ekf.yaml')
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
        DeclareLaunchArgument(
            'enable_ekf',
            default_value='true',
            description='Launch robot_localization EKF node (owns odom -> base_footprint TF)',
        ),
        DeclareLaunchArgument(
            'enable_viz',
            default_value='false',
            description='Launch env_viz_node for RViz2 local environment markers & EKF/raw paths',
        ),
        DeclareLaunchArgument(
            'enable_lane_switch',
            default_value='false',
            description='Enable Task 2 autonomous sensor-triggered lane switching in control_node',
        ),
        DeclareLaunchArgument(
            'obstacle_detect_dist_m',
            default_value='0.60',
            description='obstacle_node ToF detection distance threshold [m] (0.60 Task 1, 0.85 Task 2)',
        ),
        DeclareLaunchArgument(
            'obstacle_clear_dist_m',
            default_value='0.80',
            description='obstacle_node ToF clear hysteresis distance [m] (0.80 Task 1, 1.00 Task 2)',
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
            parameters=[{
                'use_sim_time': use_sim_time,
                'detect_distance_m': obstacle_detect_dist_m,
                'clear_distance_m': obstacle_clear_dist_m,
            }],
            output='screen',
        ),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            condition=IfCondition(enable_ekf),
            parameters=[ekf_config, {'use_sim_time': use_sim_time}],
            output='screen',
        ),
        Node(
            package='amr_robot',
            executable='control_node',
            name='control_node',
            parameters=[
                config_file,
                {
                    'use_sim_time': use_sim_time,
                    'enable_lane_switch': enable_lane_switch,
                    'odom_topic': odom_topic,
                },
            ],
            output='screen',
        ),
        Node(
            package='amr_robot',
            executable='env_viz_node',
            name='env_viz_node',
            condition=IfCondition(enable_viz),
            parameters=[{'use_sim_time': use_sim_time, 'odom_topic': odom_topic}],
            output='screen',
        ),
    ])
