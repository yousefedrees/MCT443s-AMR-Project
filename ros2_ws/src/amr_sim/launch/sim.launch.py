"""Gazebo Harmonic simulation launch file (Laptop Only — Gazebo + ros_gz_bridge + core.launch.py + optional RViz2)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _launch_gazebo_world(context, sim_share: str, ros_gz_sim_share: str):
    task_val = LaunchConfiguration('task').perform(context).strip().lower()
    headless_val = LaunchConfiguration('headless').perform(context).strip().lower() in ('true', '1', 'yes')
    task_worlds = {
        '1': os.path.join(sim_share, 'worlds', 'task1_lane.sdf'),
        '2': os.path.join(sim_share, 'worlds', 'task2_obstacles.sdf'),
        '2_40cm': os.path.join(sim_share, 'worlds', 'task2_obstacles_40cm.sdf'),
        '2_shifted': os.path.join(sim_share, 'worlds', 'task2_obstacles_shifted.sdf'),
        'empty': os.path.join(sim_share, 'worlds', 'empty.sdf'),
    }
    if task_val not in task_worlds:
        raise ValueError(
            f"Unsupported task '{task_val}'. Expected one of: {', '.join(task_worlds)}."
        )

    world_file = task_worlds[task_val]
    gz_flags = '-r -s' if headless_val else '-r'
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
            ),
            launch_arguments={'gz_args': f'{gz_flags} {world_file}'}.items(),
        ),
    ]


def generate_launch_description() -> LaunchDescription:
    robot_share = get_package_share_directory('amr_robot')
    robot_share_parent = os.path.dirname(robot_share)
    sim_share = get_package_share_directory('amr_sim')
    sim_share_parent = os.path.dirname(sim_share)
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    xacro_file = os.path.join(sim_share, 'urdf', 'amr_gz.urdf.xacro')
    bridge_config = os.path.join(sim_share, 'config', 'gz_bridge.yaml')
    rviz_config = os.path.join(sim_share, 'rviz', 'sim_demo.rviz')

    mode = LaunchConfiguration('mode')
    profile = LaunchConfiguration('profile')
    task = LaunchConfiguration('task')
    active_lane = LaunchConfiguration('active_lane')
    target_distance_m = LaunchConfiguration('target_distance_m')
    v_cruise = LaunchConfiguration('v_cruise')
    v_switch = LaunchConfiguration('v_switch')
    enable_ekf = LaunchConfiguration('enable_ekf')
    enable_viz = LaunchConfiguration('enable_viz')
    rviz = LaunchConfiguration('rviz')
    camera_tilt_deg = LaunchConfiguration('camera_tilt_deg')
    spawn_x = LaunchConfiguration('spawn_x')
    spawn_y = LaunchConfiguration('spawn_y')
    spawn_z = LaunchConfiguration('spawn_z')
    spawn_yaw = LaunchConfiguration('spawn_yaw')

    enable_lane_switch = PythonExpression([
        "'true' if '", task, "'.strip().lower().startswith('2') else 'false'"
    ])
    obstacle_detect_dist_m = PythonExpression([
        "'1.00' if '", task, "'.strip().lower().startswith('2') else '0.60'"
    ])
    obstacle_clear_dist_m = PythonExpression([
        "'1.10' if '", task, "'.strip().lower().startswith('2') else '0.80'"
    ])
    control_config_file = PythonExpression([
        "'' if '", profile, "'.strip().lower() == 'hw' else (",
        f"'{os.path.join(sim_share, 'config')}/'",
        " + ('sim_fast_mode.yaml' if '", mode, "'.strip().lower() == 'fast' else 'sim_safe_mode.yaml'))"
    ])

    existing_gz_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    gz_paths = [p for p in [robot_share_parent, sim_share_parent, existing_gz_path] if p]
    gz_resource_path = ':'.join(dict.fromkeys(gz_paths))

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' camera_tilt_deg:=', camera_tilt_deg]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'mode',
            default_value='safe',
            description='Control speed profile: safe (0.55/0.36 m/s) or fast (0.80/0.65 m/s)',
        ),
        DeclareLaunchArgument(
            'profile',
            default_value='sim',
            description='Parameter set: sim (amr_sim/config/sim_*_mode.yaml) or hw (amr_robot/config/*_mode.yaml)',
        ),
        DeclareLaunchArgument(
            'task',
            default_value='1',
            description='Simulation track world: 1, 2 (22 cm obs), 2_40cm (40 cm HW-equivalent obs), 2_shifted (3.2/7.1 m), or empty',
        ),
        DeclareLaunchArgument(
            'active_lane',
            default_value='1',
            description='Initial starting lane (+1 = Right lane, -1 = Left lane, 0 = auto-detect in Task 2)',
        ),
        DeclareLaunchArgument(
            'target_distance_m',
            default_value='10.02',
            description='Course finish distance [m] (default 10.02 m competition track)',
        ),
        DeclareLaunchArgument(
            'v_cruise',
            default_value='-1.0',
            description='Optional override for cruise speed [m/s] (<=0 uses profile YAML default)',
        ),
        DeclareLaunchArgument(
            'v_switch',
            default_value='-1.0',
            description='Optional override for lane-switch speed [m/s] (<=0 uses profile YAML default)',
        ),
        DeclareLaunchArgument(
            'enable_ekf',
            default_value='true',
            description='Enable robot_localization EKF (sole owner of odom -> base_footprint TF)',
        ),
        DeclareLaunchArgument(
            'enable_viz',
            default_value='true',
            description='Enable env_viz_node (RViz2 environment representation markers & paths)',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='false',
            description='Launch RViz2 preconfigured with amr_sim/rviz/sim_demo.rviz',
        ),
        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description='Run Gazebo server headless (-s) without GUI (faster batch benchmarking)',
        ),
        DeclareLaunchArgument(
            'camera_tilt_deg',
            default_value='30.0',
            description='Locked camera downward tilt angle in degrees (0/15/30/45/60).',
        ),
        DeclareLaunchArgument(
            'spawn_x',
            default_value='0.0',
            description='Initial spawn X coordinate [m].',
        ),
        DeclareLaunchArgument(
            'spawn_y',
            default_value='0.0',
            description='Initial spawn Y coordinate [m].',
        ),
        DeclareLaunchArgument(
            'spawn_z',
            default_value='0.005',
            description='Initial spawn height [m].',
        ),
        DeclareLaunchArgument(
            'spawn_yaw',
            default_value='0.0',
            description='Initial spawn yaw angle [rad].',
        ),
        SetEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=gz_resource_path,
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[
                {'robot_description': robot_description},
                {'use_sim_time': True},
            ],
        ),
        OpaqueFunction(
            function=_launch_gazebo_world,
            kwargs={'sim_share': sim_share, 'ros_gz_sim_share': ros_gz_sim_share},
        ),
        Node(
            package='ros_gz_sim',
            executable='create',
            output='screen',
            arguments=[
                '-name', 'mct443s_amr',
                '-topic', 'robot_description',
                '-x', spawn_x,
                '-y', spawn_y,
                '-z', spawn_z,
                '-Y', spawn_yaw,
            ],
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='ros_gz_bridge',
            output='screen',
            parameters=[
                {'config_file': bridge_config},
                {'use_sim_time': True},
            ],
        ),
        # Bridge Gazebo DiffDrive odom -> base_footprint TF ONLY when EKF is disabled
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='ros_gz_tf_bridge',
            condition=UnlessCondition(enable_ekf),
            output='screen',
            arguments=['/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'],
            parameters=[{'use_sim_time': True}],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(robot_share, 'launch', 'core.launch.py')
            ),
            launch_arguments={
                'mode': mode,
                'use_sim_time': 'true',
                'enable_ekf': enable_ekf,
                'enable_viz': enable_viz,
                'enable_lane_switch': enable_lane_switch,
                'active_lane': active_lane,
                'target_distance_m': target_distance_m,
                'v_cruise': v_cruise,
                'v_switch': v_switch,
                'control_config_file': control_config_file,
                'obstacle_detect_dist_m': obstacle_detect_dist_m,
                'obstacle_clear_dist_m': obstacle_clear_dist_m,
            }.items(),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            condition=IfCondition(rviz),
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
    ])
