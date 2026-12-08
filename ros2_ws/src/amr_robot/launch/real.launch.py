"""Real Raspberry Pi 4 hardware launch file (includes core.launch.py + hardware drivers)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('amr_robot')
    default_calib_url = 'file://' + os.path.join(pkg_share, 'config', 'camera_calib.yaml')

    mode = LaunchConfiguration('mode')
    enable_camera = LaunchConfiguration('enable_camera')
    camera_width = ParameterValue(LaunchConfiguration('camera_width'), value_type=int)
    camera_height = ParameterValue(LaunchConfiguration('camera_height'), value_type=int)
    camera_format = LaunchConfiguration('camera_format')
    camera_info_url = LaunchConfiguration('camera_info_url')

    return LaunchDescription([
        DeclareLaunchArgument(
            'mode',
            default_value='safe',
            description='Control speed profile: safe or fast',
        ),
        DeclareLaunchArgument(
            'enable_camera',
            default_value='true',
            description='Launch camera_ros OV5647 CSI driver node',
        ),
        DeclareLaunchArgument(
            'camera_width',
            default_value='320',
            description='OV5647 CSI camera stream width [px]',
        ),
        DeclareLaunchArgument(
            'camera_height',
            default_value='240',
            description='OV5647 CSI camera stream height [px]',
        ),
        DeclareLaunchArgument(
            'camera_format',
            default_value='RGB888',
            description='libcamera pixel format (e.g., RGB888, YUYV)',
        ),
        DeclareLaunchArgument(
            'camera_info_url',
            default_value=default_calib_url,
            description='file:// URL to camera_calib.yaml intrinsics/distortion file',
        ),
        Node(
            package='amr_robot',
            executable='esp32_bridge_node',
            name='esp32_bridge_node',
            output='screen',
        ),
        Node(
            package='camera_ros',
            executable='camera_node',
            name='camera',
            condition=IfCondition(enable_camera),
            parameters=[{
                'width': camera_width,
                'height': camera_height,
                'format': camera_format,
                'FrameDurationLimits': [33333, 33333],  # 30 FPS (1e6 / 30 us)
                'camera_info_url': camera_info_url,
            }],
            remappings=[
                ('~/image_raw', '/camera/image_raw'),
                ('~/camera_info', '/camera/camera_info'),
            ],
            output='screen',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_share, 'launch', 'core.launch.py')
            ),
            launch_arguments={
                'mode': mode,
                'use_sim_time': 'false',
            }.items(),
        ),
    ])
