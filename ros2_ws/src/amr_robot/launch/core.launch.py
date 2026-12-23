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
    enable_lane_switch_raw = LaunchConfiguration('enable_lane_switch')
    enable_lane_switch = ParameterValue(enable_lane_switch_raw, value_type=bool)
    target_distance_m = ParameterValue(LaunchConfiguration('target_distance_m'), value_type=float)
    active_lane = ParameterValue(LaunchConfiguration('active_lane'), value_type=int)
    obstacle_detect_dist_m = ParameterValue(
        LaunchConfiguration('obstacle_detect_dist_m'), value_type=float
    )
    obstacle_clear_dist_m = ParameterValue(
        LaunchConfiguration('obstacle_clear_dist_m'), value_type=float
    )
    v_cruise_override = ParameterValue(LaunchConfiguration('v_cruise'), value_type=float)
    v_switch_override = ParameterValue(LaunchConfiguration('v_switch'), value_type=float)
    control_config_override = LaunchConfiguration('control_config_file')
    lane_track_lanes = ParameterValue(
        PythonExpression([
            "0 if '",
            enable_lane_switch_raw,
            "'.strip().lower() in ('true', '1') else 1",
        ]),
        value_type=int,
    )
    lane_bev_y_half = ParameterValue(
        PythonExpression([
            "0.42 if '",
            enable_lane_switch_raw,
            "'.strip().lower() in ('true', '1') else 0.36",
        ]),
        value_type=float,
    )
    odom_topic = PythonExpression([
        "'/odometry/filtered' if '",
        enable_ekf,
        "'.strip().lower() in ('true', '1') else '/wheel/odom_raw'",
    ])
    use_ekf_bool = ParameterValue(enable_ekf, value_type=bool)

    lane_vision_config = os.path.join(pkg_share, 'config', 'lane_vision.yaml')
    ekf_config = os.path.join(pkg_share, 'config', 'ekf.yaml')
    config_file = PythonExpression([
        "'", control_config_override, "' if '", control_config_override, "'.strip() else ",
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
            'target_distance_m',
            default_value='10.02',
            description='Course finish distance [m] (e.g., 10.02 competition, 8.00 practice track)',
        ),
        DeclareLaunchArgument(
            'active_lane',
            default_value='0',
            description='Initial starting lane (0 = auto-detect in Task 2, +1 = Right lane, -1 = Left lane)',
        ),
        DeclareLaunchArgument(
            'obstacle_detect_dist_m',
            default_value='0.60',
            description='obstacle_node ToF detection distance threshold [m] (0.60 Task 1, 1.08 Task 2 fast)',
        ),
        DeclareLaunchArgument(
            'obstacle_clear_dist_m',
            default_value='0.80',
            description='obstacle_node ToF clear hysteresis distance [m] (0.80 Task 1, 1.28 Task 2 fast)',
        ),
        DeclareLaunchArgument(
            'v_cruise',
            default_value='-1.0',
            description='Optional override for control_node cruise speed [m/s] (<=0 uses YAML mode default)',
        ),
        DeclareLaunchArgument(
            'v_switch',
            default_value='-1.0',
            description='Optional override for control_node lane-switch speed [m/s] (<=0 uses YAML mode default)',
        ),
        DeclareLaunchArgument(
            'control_config_file',
            default_value='',
            description='Optional explicit YAML path for control_node (empty = amr_robot/config/{safe,fast}_mode.yaml)',
        ),
        Node(
            package='amr_robot',
            executable='lane_node',
            name='lane_node',
            parameters=[
                lane_vision_config,
                {
                    'use_sim_time': use_sim_time,
                    'track_lanes': lane_track_lanes,
                    'bev_y_half_m': lane_bev_y_half,
                },
            ],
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
                    'target_distance_m': target_distance_m,
                    'active_lane': active_lane,
                    'v_cruise_override': v_cruise_override,
                    'v_switch_override': v_switch_override,
                    'odom_topic': odom_topic,
                    'use_ekf': use_ekf_bool,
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
