"""RViz2 visualization launch file for amr_robot (4WD 84 mm effective / 85 mm CAD URDF)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('amr_robot')
    xacro_file = os.path.join(pkg_share, 'urdf', 'amr.urdf.xacro')
    rviz_config = os.path.join(pkg_share, 'rviz', 'robot_description.rviz')

    camera_tilt_arg = DeclareLaunchArgument(
        'camera_tilt_deg',
        default_value='30.0',
        description='Locked camera downward tilt angle in degrees (0/15/30/45/60).',
    )
    gui_arg = DeclareLaunchArgument(
        'gui',
        default_value='true',
        description='Launch joint_state_publisher_gui to test continuous wheel joints.',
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
        gui_arg,
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            condition=IfCondition(LaunchConfiguration('gui')),
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            condition=UnlessCondition(LaunchConfiguration('gui')),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config],
        ),
    ])
