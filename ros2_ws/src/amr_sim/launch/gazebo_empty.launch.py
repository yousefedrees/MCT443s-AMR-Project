"""Launch file to spawn the MCT443s AMR in an empty Gazebo Harmonic world with ros_gz_bridge."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    robot_share = get_package_share_directory('amr_robot')
    robot_share_parent = os.path.dirname(robot_share)
    sim_share = get_package_share_directory('amr_sim')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    xacro_file = os.path.join(sim_share, 'urdf', 'amr_gz.urdf.xacro')
    empty_world = os.path.join(sim_share, 'worlds', 'empty.sdf')
    bridge_config = os.path.join(sim_share, 'config', 'gz_bridge.yaml')

    camera_tilt_arg = DeclareLaunchArgument(
        'camera_tilt_deg',
        default_value='30.0',
        description='Locked camera downward tilt angle in degrees (0/15/30/45/60).',
    )
    spawn_z_arg = DeclareLaunchArgument(
        'spawn_z',
        default_value='0.005',
        description='Initial spawn height in meters (small positive offset avoids penetration).',
    )
    enable_gz_tf_arg = DeclareLaunchArgument(
        'enable_gz_tf',
        default_value='true',
        description='Bridge Gazebo DiffDrive /tf when running empty world standalone without EKF.',
    )

    # Ensure Gazebo Harmonic resolves package://amr_robot/meshes/visual/*.stl
    existing_gz_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    gz_resource_path = (
        f'{robot_share_parent}:{existing_gz_path}' if existing_gz_path else robot_share_parent
    )
    set_gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=gz_resource_path,
    )

    robot_description = ParameterValue(
        Command([
            'xacro ', xacro_file,
            ' camera_tilt_deg:=', LaunchConfiguration('camera_tilt_deg'),
        ]),
        value_type=str,
    )

    return LaunchDescription([
        camera_tilt_arg,
        spawn_z_arg,
        enable_gz_tf_arg,
        set_gz_resource_path,
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[
                {'robot_description': robot_description},
                {'use_sim_time': True},
            ],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
            ),
            launch_arguments={'gz_args': f'-r {empty_world}'}.items(),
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
                '-z', LaunchConfiguration('spawn_z'),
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
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='ros_gz_tf_bridge',
            condition=IfCondition(LaunchConfiguration('enable_gz_tf')),
            output='screen',
            arguments=['/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'],
            parameters=[{'use_sim_time': True}],
        ),
    ])
