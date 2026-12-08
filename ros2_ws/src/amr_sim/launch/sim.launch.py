"""Gazebo Harmonic simulation launch file (Laptop Only — Gazebo + ros_gz_bridge + core.launch.py)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _launch_gazebo_world(context, sim_share: str, ros_gz_sim_share: str):
    task_val = LaunchConfiguration('task').perform(context).strip().lower()
    task_worlds = {
        '1': os.path.join(sim_share, 'worlds', 'task1_lane.sdf'),
        '2': os.path.join(sim_share, 'worlds', 'task2_obstacles.sdf'),
        'empty': os.path.join(sim_share, 'worlds', 'empty.sdf'),
    }
    if task_val not in task_worlds:
        raise ValueError(
            f"Unsupported task '{task_val}'. Expected one of: {', '.join(task_worlds)}."
        )

    world_file = task_worlds[task_val]
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
            ),
            launch_arguments={'gz_args': f'-r {world_file}'}.items(),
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

    mode = LaunchConfiguration('mode')
    task = LaunchConfiguration('task')
    enable_ekf = LaunchConfiguration('enable_ekf')
    camera_tilt_deg = LaunchConfiguration('camera_tilt_deg')
    spawn_z = LaunchConfiguration('spawn_z')

    enable_lane_switch = PythonExpression(["'true' if '", task, "'.strip() == '2' else 'false'"])
    obstacle_detect_dist_m = PythonExpression(["'0.85' if '", task, "'.strip() == '2' else '0.60'"])
    obstacle_clear_dist_m = PythonExpression(["'1.00' if '", task, "'.strip() == '2' else '0.80'"])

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
            description='Control speed profile: safe or fast',
        ),
        DeclareLaunchArgument(
            'task',
            default_value='1',
            description='Simulation track world: 1 (single-lane), 2 (two-lane obstacles), or empty',
        ),
        DeclareLaunchArgument(
            'enable_ekf',
            default_value='true',
            description='Enable robot_localization EKF (sole owner of odom -> base_footprint TF)',
        ),
        DeclareLaunchArgument(
            'camera_tilt_deg',
            default_value='30.0',
            description='Locked camera downward tilt angle in degrees (0/15/30/45/60).',
        ),
        DeclareLaunchArgument(
            'spawn_z',
            default_value='0.005',
            description='Initial spawn height in meters.',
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
                '-x', '0.0',
                '-y', '0.0',
                '-z', spawn_z,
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
                'enable_lane_switch': enable_lane_switch,
                'obstacle_detect_dist_m': obstacle_detect_dist_m,
                'obstacle_clear_dist_m': obstacle_clear_dist_m,
            }.items(),
        ),
    ])
