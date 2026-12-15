"""Regression tests verifying Gazebo Harmonic worlds, bridge contract, and RViz demo assets."""

import os
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory
import yaml


def test_task_worlds_geometry_and_obstacles():
    sim_share = get_package_share_directory('amr_sim')
    t1_path = os.path.join(sim_share, 'worlds', 'task1_lane.sdf')
    t2_path = os.path.join(sim_share, 'worlds', 'task2_obstacles.sdf')
    assert os.path.isfile(t1_path)
    assert os.path.isfile(t2_path)

    root1 = ET.parse(t1_path).getroot()
    assert root1.find('.//model[@name="task1_lane_markings"]') is not None

    root2 = ET.parse(t2_path).getroot()
    obs1 = root2.find('.//model[@name="obstacle_1_right_4m"]/pose')
    obs2 = root2.find('.//model[@name="obstacle_2_left_8m"]/pose')
    assert obs1 is not None and obs2 is not None
    p1 = [float(x) for x in obs1.text.split()]
    p2 = [float(x) for x in obs2.text.split()]
    assert abs(p1[0] - 4.0) < 1e-6 and abs(p1[1] - 0.0) < 1e-6
    assert abs(p2[0] - 8.0) < 1e-6 and abs(p2[1] - 0.40) < 1e-6


def test_gz_bridge_frozen_contract():
    sim_share = get_package_share_directory('amr_sim')
    bridge_path = os.path.join(sim_share, 'config', 'gz_bridge.yaml')
    with open(bridge_path, 'r', encoding='utf-8') as f:
        entries = yaml.safe_load(f)
    topics = {e['ros_topic_name'] for e in entries}
    required = {
        '/clock', '/cmd_vel', '/wheel/odom_raw', '/joint_states',
        '/imu/data_raw', '/camera/image_raw', '/camera/camera_info', '/tof/range',
    }
    assert required.issubset(topics)


def test_rviz_demo_config_exists():
    sim_share = get_package_share_directory('amr_sim')
    rviz_path = os.path.join(sim_share, 'rviz', 'sim_demo.rviz')
    assert os.path.isfile(rviz_path)
    with open(rviz_path, 'r', encoding='utf-8') as f:
        txt = f.read()
    assert '/viz/environment_markers' in txt
    assert '/viz/ekf_path' in txt
    assert '/perception/debug_image' in txt
