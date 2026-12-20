"""Real Raspberry Pi 4 hardware launch file (robot_state_publisher + ESP32 bridge + camera_ros + core.launch.py)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('amr_robot')
    default_calib_url = 'file://' + os.path.join(pkg_share, 'config', 'camera_calib.yaml')
    default_tof_calib_file = os.path.join(pkg_share, 'config', 'tof_calib.yaml')
    default_encoder_calib_file = os.path.join(pkg_share, 'config', 'encoder_calib.yaml')
    xacro_file = os.path.join(pkg_share, 'urdf', 'amr.urdf.xacro')

    mode = LaunchConfiguration('mode')
    enable_ekf = LaunchConfiguration('enable_ekf')
    enable_lane_switch = LaunchConfiguration('enable_lane_switch')
    target_distance_m = LaunchConfiguration('target_distance_m')
    active_lane = LaunchConfiguration('active_lane')
    enable_camera = LaunchConfiguration('enable_camera')
    camera_tilt_deg = LaunchConfiguration('camera_tilt_deg')
    camera_width = ParameterValue(LaunchConfiguration('camera_width'), value_type=int)
    camera_height = ParameterValue(LaunchConfiguration('camera_height'), value_type=int)
    camera_format = LaunchConfiguration('camera_format')
    camera_info_url = LaunchConfiguration('camera_info_url')
    serial_port = LaunchConfiguration('serial_port')
    baud_rate = ParameterValue(LaunchConfiguration('baud_rate'), value_type=int)
    apply_imu_calib = ParameterValue(LaunchConfiguration('apply_imu_calib'), value_type=bool)
    enable_tof_calib = LaunchConfiguration('enable_tof_calib')
    tof_calib_file = LaunchConfiguration('tof_calib_file')
    enable_encoder_filter = LaunchConfiguration('enable_encoder_filter')
    encoder_calib_file = LaunchConfiguration('encoder_calib_file')
    obstacle_detect_dist_m = LaunchConfiguration('obstacle_detect_dist_m')
    obstacle_clear_dist_m = LaunchConfiguration('obstacle_clear_dist_m')
    v_cruise = LaunchConfiguration('v_cruise')
    v_switch = LaunchConfiguration('v_switch')

    bridge_odom_topic = PythonExpression([
        "'/wheel/odom_unfiltered' if '",
        enable_encoder_filter,
        "'.strip().lower() in ('true', '1') else '/wheel/odom_raw'",
    ])
    bridge_tof_topic = PythonExpression([
        "'/tof/range_raw' if '",
        enable_tof_calib,
        "'.strip().lower() in ('true', '1') else '/tof/range'",
    ])
    # Single TF authority for odom -> base_footprint:
    #   enable_ekf=true                            -> ekf_filter_node owns TF
    #   enable_ekf=false, enable_encoder_filter=true  -> encoder_filter_node owns TF
    #   enable_ekf=false, enable_encoder_filter=false -> esp32_bridge_node owns TF
    encoder_filter_publish_tf = ParameterValue(
        PythonExpression([
            "'false' if '",
            enable_ekf,
            "'.strip().lower() in ('true', '1') else 'true'",
        ]),
        value_type=bool,
    )
    bridge_publish_tf = ParameterValue(
        PythonExpression([
            "'true' if ('",
            enable_ekf,
            "'.strip().lower() not in ('true', '1') and '",
            enable_encoder_filter,
            "'.strip().lower() not in ('true', '1')) else 'false'",
        ]),
        value_type=bool,
    )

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
            'enable_ekf',
            default_value='true',
            description='Launch robot_localization EKF node (owns odom -> base_footprint TF)',
        ),
        DeclareLaunchArgument(
            'enable_lane_switch',
            default_value='false',
            description='Enable Task 2 autonomous sensor-triggered lane switching',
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
            'enable_camera',
            default_value='true',
            description='Launch camera_ros OV5647 CSI driver node',
        ),
        DeclareLaunchArgument(
            'camera_tilt_deg',
            default_value='30.0',
            description='Physical downward camera pitch angle [deg] for URDF TF',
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
        DeclareLaunchArgument(
            'serial_port',
            default_value='/dev/ttyUSB0',
            description='ESP32 USB-UART device path (falls back to /dev/ttyUSB1, /dev/ttyACM0)',
        ),
        DeclareLaunchArgument(
            'baud_rate',
            default_value='230400',
            description='ESP32 USB-UART baud rate',
        ),
        DeclareLaunchArgument(
            'apply_imu_calib',
            default_value='true',
            description='Apply imu_calib.yaml in esp32_bridge_node (set false during raw IMU calibration)',
        ),
        DeclareLaunchArgument(
            'enable_tof_calib',
            default_value='true',
            description='Launch tof_calib_node --mode apply (/tof/range_raw -> calibrated /tof/range)',
        ),
        DeclareLaunchArgument(
            'tof_calib_file',
            default_value=default_tof_calib_file,
            description='Path to calibrated tof_calib.yaml used by tof_calib_node --mode apply',
        ),
        DeclareLaunchArgument(
            'enable_encoder_filter',
            default_value='true',
            description='Launch encoder_filter_node (/wheel/odom_unfiltered -> filtered /wheel/odom_raw)',
        ),
        DeclareLaunchArgument(
            'encoder_calib_file',
            default_value=default_encoder_calib_file,
            description='Path to encoder_calib.yaml for encoder_filter_node',
        ),
        DeclareLaunchArgument(
            'obstacle_detect_dist_m',
            default_value='0.60',
            description='ToF obstacle detection threshold [m] (e.g., 0.60 Task 1, 0.85 Task 2)',
        ),
        DeclareLaunchArgument(
            'obstacle_clear_dist_m',
            default_value='0.80',
            description='ToF obstacle clear hysteresis threshold [m] (e.g., 0.80 Task 1, 1.00 Task 2)',
        ),
        DeclareLaunchArgument(
            'v_cruise',
            default_value='-1.0',
            description='Optional cruise speed override [m/s] (<=0 keeps YAML mode default)',
        ),
        DeclareLaunchArgument(
            'v_switch',
            default_value='-1.0',
            description='Optional lane-switch speed override [m/s] (<=0 keeps YAML mode default)',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': False,
            }],
            output='screen',
        ),
        Node(
            package='amr_robot',
            executable='esp32_bridge_node',
            name='esp32_bridge_node',
            parameters=[{
                'serial_port': serial_port,
                'baud_rate': baud_rate,
                'apply_imu_calib': apply_imu_calib,
                'odom_topic': bridge_odom_topic,
                'tof_topic': bridge_tof_topic,
                'publish_tf': bridge_publish_tf,
            }],
            output='screen',
        ),
        Node(
            package='amr_robot',
            executable='encoder_filter_node',
            name='encoder_filter_node',
            condition=IfCondition(enable_encoder_filter),
            parameters=[{'publish_tf': encoder_filter_publish_tf}],
            arguments=[
                '--mode', 'filter',
                '--input-topic', '/wheel/odom_unfiltered',
                '--output-topic', '/wheel/odom_raw',
                '--yaml', encoder_calib_file,
            ],
            output='screen',
        ),
        Node(
            package='amr_robot',
            executable='tof_calib_node',
            name='tof_calib_node',
            condition=IfCondition(enable_tof_calib),
            arguments=['--mode', 'apply', '--yaml', tof_calib_file],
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
                'enable_ekf': enable_ekf,
                'enable_lane_switch': enable_lane_switch,
                'target_distance_m': target_distance_m,
                'active_lane': active_lane,
                'obstacle_detect_dist_m': obstacle_detect_dist_m,
                'obstacle_clear_dist_m': obstacle_clear_dist_m,
                'v_cruise': v_cruise,
                'v_switch': v_switch,
            }.items(),
        ),
    ])
