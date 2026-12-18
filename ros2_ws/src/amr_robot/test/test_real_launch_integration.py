"""Integration & unit tests for real.launch.py conditional ToF/EKF routing, TF authority, and covariance checks."""

import importlib.util
import math
import os
from typing import Any

from geometry_msgs.msg import Quaternion
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node as LaunchNode
from launch_ros.parameter_descriptions import ParameterValue
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu
from tf2_msgs.msg import TFMessage

from amr_interfaces.msg import LaneState, ObstacleState
from amr_robot.control_node import ControlNode, ControlState, validate_odom_covariance
from amr_robot.encoder_filter_node import EncoderFilterNode, build_odom_transform


# ---------------------------------------------------------------------------
# Launch Description Introspection Helper (Evaluates real.launch.py + core.launch.py)
# ---------------------------------------------------------------------------
def _load_launch_module(path: str):
    spec = importlib.util.spec_from_file_location('real_launch_under_test', path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _eval_param_val(val: Any, context: LaunchContext) -> Any:
    if isinstance(val, ParameterValue):
        return val.evaluate(context)
    if isinstance(val, (bool, int, float)):
        return val
    if isinstance(val, str):
        return val
    if isinstance(val, dict):
        return {k: _eval_param_val(v, context) for k, v in val.items()}
    if isinstance(val, list):
        try:
            return perform_substitutions(context, val)
        except Exception:
            return [_eval_param_val(item, context) for item in val]
    try:
        return perform_substitutions(context, normalize_to_list_of_substitutions(val))
    except Exception:
        return val


def _resolve_launch_nodes(launch_file: str, overrides: dict[str, str]) -> dict[str, dict[str, Any]]:
    """Evaluate a ROS 2 Python launch file (including nested Includes) and return active nodes."""
    mod = _load_launch_module(launch_file)
    ld = mod.generate_launch_description()
    context = LaunchContext()
    for k, v in overrides.items():
        context.launch_configurations[k] = str(v)

    active_nodes: dict[str, dict[str, Any]] = {}

    def _visit(entities, ctx: LaunchContext) -> None:
        for ent in entities:
            if isinstance(ent, DeclareLaunchArgument):
                if ent.name not in ctx.launch_configurations and ent.default_value is not None:
                    ctx.launch_configurations[ent.name] = perform_substitutions(
                        ctx, normalize_to_list_of_substitutions(ent.default_value)
                    )
            elif isinstance(ent, IncludeLaunchDescription):
                if ent.condition is not None and not ent.condition.evaluate(ctx):
                    continue
                child_ctx = LaunchContext()
                child_ctx.launch_configurations.update(ctx.launch_configurations)
                for arg_name, arg_val in ent.launch_arguments:
                    k_eval = perform_substitutions(ctx, normalize_to_list_of_substitutions(arg_name))
                    v_eval = perform_substitutions(ctx, normalize_to_list_of_substitutions(arg_val))
                    child_ctx.launch_configurations[k_eval] = v_eval
                sub_ld = ent.launch_description_source.get_launch_description(child_ctx)
                _visit(sub_ld.entities, child_ctx)
            elif isinstance(ent, LaunchNode):
                if ent.condition is not None and not ent.condition.evaluate(ctx):
                    continue
                name = perform_substitutions(
                    ctx, normalize_to_list_of_substitutions(ent._Node__node_name or ent._Node__node_executable)
                )
                executable = perform_substitutions(
                    ctx, normalize_to_list_of_substitutions(ent._Node__node_executable)
                )
                params: dict[str, Any] = {}
                for p_entry in (ent._Node__parameters or []):
                    if isinstance(p_entry, dict):
                        for pk, pv in p_entry.items():
                            k_str = perform_substitutions(ctx, normalize_to_list_of_substitutions(pk))
                            params[k_str] = _eval_param_val(pv, ctx)
                active_nodes[name] = {
                    'executable': executable,
                    'params': params,
                }

    _visit(ld.entities, context)
    return active_nodes


def _real_launch_path() -> str:
    return os.path.abspath(
        os.path.join(os.path.dirname(__file__), '..', 'launch', 'real.launch.py')
    )


# ---------------------------------------------------------------------------
# 1. All 4 (enable_tof_calib x enable_ekf) Launch Configurations + Filter-Off Edge Cases
# ---------------------------------------------------------------------------
@pytest.mark.parametrize(
    'enable_tof_calib,enable_ekf,enable_encoder_filter,'
    'exp_bridge_tof,exp_tof_node,exp_ekf_node,exp_ctrl_odom,exp_ctrl_use_ekf,'
    'exp_tf_owner',
    [
        # 4 primary combinations (default enable_encoder_filter=true)
        ('true',  'true',  'true', '/tof/range_raw', True,  True,  '/odometry/filtered', True,  'ekf_filter_node'),
        ('false', 'true',  'true', '/tof/range',     False, True,  '/odometry/filtered', True,  'ekf_filter_node'),
        ('true',  'false', 'true', '/tof/range_raw', True,  False, '/wheel/odom_raw',    False, 'encoder_filter_node'),
        ('false', 'false', 'true', '/tof/range',     False, False, '/wheel/odom_raw',    False, 'encoder_filter_node'),
        # Edge cases when encoder_filter_node is also disabled
        ('true',  'true',  'false', '/tof/range_raw', True,  True,  '/odometry/filtered', True,  'ekf_filter_node'),
        ('true',  'false', 'false', '/tof/range_raw', True,  False, '/wheel/odom_raw',    False, 'esp32_bridge_node'),
    ],
)
def test_real_launch_tof_ekf_and_tf_authority(
    enable_tof_calib: str,
    enable_ekf: str,
    enable_encoder_filter: str,
    exp_bridge_tof: str,
    exp_tof_node: bool,
    exp_ekf_node: bool,
    exp_ctrl_odom: str,
    exp_ctrl_use_ekf: bool,
    exp_tf_owner: str,
):
    nodes = _resolve_launch_nodes(
        _real_launch_path(),
        {
            'enable_tof_calib': enable_tof_calib,
            'enable_ekf': enable_ekf,
            'enable_encoder_filter': enable_encoder_filter,
        },
    )

    # Core required nodes always active
    assert 'esp32_bridge_node' in nodes
    assert 'obstacle_node' in nodes
    assert 'control_node' in nodes
    assert 'lane_node' in nodes

    # 1. ToF routing & single /tof/range publisher check
    assert ('tof_calib_node' in nodes) is exp_tof_node
    bridge_params = nodes['esp32_bridge_node']['params']
    assert bridge_params['tof_topic'] == exp_bridge_tof

    tof_range_publishers = []
    if 'tof_calib_node' in nodes:
        tof_range_publishers.append('tof_calib_node')
    if bridge_params['tof_topic'] == '/tof/range':
        tof_range_publishers.append('esp32_bridge_node')
    assert len(tof_range_publishers) == 1, f'Expected exactly 1 /tof/range publisher, got {tof_range_publishers}'

    # 2. Odometry & EKF wiring check
    assert ('ekf_filter_node' in nodes) is exp_ekf_node
    ctrl_params = nodes['control_node']['params']
    assert ctrl_params['odom_topic'] == exp_ctrl_odom
    assert ctrl_params['use_ekf'] is exp_ctrl_use_ekf

    # 3. Exactly ONE odom -> base_footprint TF authority
    tf_owners = []
    if 'ekf_filter_node' in nodes:
        tf_owners.append('ekf_filter_node')
    if 'encoder_filter_node' in nodes and nodes['encoder_filter_node']['params'].get('publish_tf', False):
        tf_owners.append('encoder_filter_node')
    if bridge_params.get('publish_tf', False):
        tf_owners.append('esp32_bridge_node')

    assert tf_owners == [exp_tf_owner], (
        f'Expected sole TF owner [{exp_tf_owner}], got {tf_owners}'
    )


def test_real_launch_default_behavior_unchanged():
    nodes = _resolve_launch_nodes(_real_launch_path(), {})
    assert 'tof_calib_node' in nodes
    assert 'ekf_filter_node' in nodes
    assert 'encoder_filter_node' in nodes
    assert nodes['esp32_bridge_node']['params']['tof_topic'] == '/tof/range_raw'
    assert nodes['esp32_bridge_node']['params']['odom_topic'] == '/wheel/odom_unfiltered'
    assert nodes['esp32_bridge_node']['params']['publish_tf'] is False
    assert nodes['encoder_filter_node']['params']['publish_tf'] is False
    assert nodes['control_node']['params']['odom_topic'] == '/odometry/filtered'
    assert nodes['control_node']['params']['use_ekf'] is True


# ---------------------------------------------------------------------------
# 2. Mode-Aware Odometry Covariance Validation Unit Tests
# ---------------------------------------------------------------------------
def test_validate_odom_covariance_ekf_vs_raw_modes():
    # EKF mode: strict 0.02 / 0.02 thresholds
    assert validate_odom_covariance(0.002, 0.001, True, 0.02, 0.02, 0.10, 0.25) is None
    assert validate_odom_covariance(0.002, 0.050, True, 0.02, 0.02, 0.10, 0.25) is not None
    assert validate_odom_covariance(0.030, 0.001, True, 0.02, 0.02, 0.10, 0.25) is not None

    # Raw wheel odometry mode: accepts real hardware wz_cov=0.05 and Gazebo 0.0
    assert validate_odom_covariance(0.002, 0.050, False, 0.02, 0.02, 0.10, 0.25) is None
    assert validate_odom_covariance(0.0, 0.0, False, 0.02, 0.02, 0.10, 0.25) is None

    # Raw wheel odometry mode still rejects excessive, negative, or non-finite covariances
    assert validate_odom_covariance(0.20, 0.05, False, 0.02, 0.02, 0.10, 0.25) is not None
    assert validate_odom_covariance(0.002, 0.50, False, 0.02, 0.02, 0.10, 0.25) is not None
    assert validate_odom_covariance(-0.01, 0.05, False, 0.02, 0.02, 0.10, 0.25) is not None
    assert validate_odom_covariance(float('nan'), 0.05, False, 0.02, 0.02, 0.10, 0.25) is not None
    assert validate_odom_covariance(0.002, float('inf'), False, 0.02, 0.02, 0.10, 0.25) is not None


# ---------------------------------------------------------------------------
# 3. Dynamic TF Transform Helper Unit Test
# ---------------------------------------------------------------------------
def test_build_odom_transform_preserves_frames_stamp_and_pose():
    odom = Odometry()
    odom.header.stamp.sec = 123
    odom.header.stamp.nanosec = 456000000
    odom.header.frame_id = 'odom'
    odom.child_frame_id = 'base_footprint'
    odom.pose.pose.position.x = 1.25
    odom.pose.pose.position.y = -0.35
    odom.pose.pose.orientation = Quaternion(x=0.0, y=0.0, z=math.sin(0.25), w=math.cos(0.25))

    tf_msg = build_odom_transform(odom)
    assert tf_msg.header.stamp.sec == 123
    assert tf_msg.header.stamp.nanosec == 456000000
    assert tf_msg.header.frame_id == 'odom'
    assert tf_msg.child_frame_id == 'base_footprint'
    assert math.isclose(tf_msg.transform.translation.x, 1.25)
    assert math.isclose(tf_msg.transform.translation.y, -0.35)
    assert math.isclose(tf_msg.transform.translation.z, 0.0)
    assert math.isclose(tf_msg.transform.rotation.z, math.sin(0.25))
    assert math.isclose(tf_msg.transform.rotation.w, math.cos(0.25))

    # Empty frame IDs fall back to odom -> base_footprint
    odom.header.frame_id = ''
    odom.child_frame_id = ''
    tf_fallback = build_odom_transform(odom)
    assert tf_fallback.header.frame_id == 'odom'
    assert tf_fallback.child_frame_id == 'base_footprint'


# ---------------------------------------------------------------------------
# 4. Safe In-Process ROS 2 Node Tests (No Hardware, No /cmd_vel Published)
# ---------------------------------------------------------------------------
def _make_valid_odom(vx_cov: float, wz_cov: float, x: float = 0.0) -> Odometry:
    msg = Odometry()
    msg.header.stamp.sec = 10
    msg.header.stamp.nanosec = 200000000
    msg.header.frame_id = 'odom'
    msg.child_frame_id = 'base_footprint'
    msg.pose.pose.position.x = x
    msg.pose.pose.orientation.w = 1.0
    msg.twist.twist.linear.x = 0.30
    msg.twist.twist.angular.z = 0.05
    msg.twist.covariance[0] = vx_cov
    msg.twist.covariance[35] = wz_cov
    return msg


def test_encoder_filter_node_conditional_tf_broadcast():
    rclpy.init()
    try:
        # Mode 1 (EKF enabled): publish_tf=False -> no TF broadcaster created
        node_no_tf = EncoderFilterNode('/test/odom_in_1', '/test/odom_out_1', '')
        assert node_no_tf.publish_tf is False
        assert node_no_tf._tf_broadcaster is None
        node_no_tf.destroy_node()

        # Mode 2 (EKF disabled): publish_tf=True -> broadcasts odom -> base_footprint TF
        node_with_tf = EncoderFilterNode(
            '/test/odom_in_2', '/test/odom_out_2', '', publish_tf_cli=True
        )
        assert node_with_tf.publish_tf is True
        assert node_with_tf._tf_broadcaster is not None

        received_tf: list[TFMessage] = []
        received_odom: list[Odometry] = []
        tf_sub = node_with_tf.create_subscription(TFMessage, '/tf', received_tf.append, 10)
        odom_sub = node_with_tf.create_subscription(Odometry, '/test/odom_out_2', received_odom.append, 10)

        in_odom = _make_valid_odom(0.002, 0.050)
        node_with_tf._odom_cb(in_odom)

        for _ in range(20):
            rclpy.spin_once(node_with_tf, timeout_sec=0.02)
            if received_tf and received_odom:
                break

        assert len(received_odom) >= 1
        assert len(received_tf) >= 1
        tf_item = received_tf[-1].transforms[0]
        assert tf_item.header.frame_id == 'odom'
        assert tf_item.child_frame_id == 'base_footprint'
        assert tf_item.header.stamp.sec == 10
        assert tf_item.header.stamp.nanosec == 200000000

        node_with_tf.destroy_subscription(tf_sub)
        node_with_tf.destroy_subscription(odom_sub)
        node_with_tf.destroy_node()
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def test_control_node_safety_checks_in_raw_odom_vs_ekf_mode():
    rclpy.init()
    try:
        def _feed_healthy_streams(node: ControlNode, vx_cov: float, wz_cov: float) -> float:
            odom = _make_valid_odom(vx_cov, wz_cov)
            imu = Imu()
            imu.angular_velocity.z = 0.05
            lane = LaneState()
            lane.e_y = 0.0
            lane.e_psi = 0.0
            lane.confidence = 0.95
            obs = ObstacleState()
            obs.detected = False
            obs.dist_m = 1.20
            obs.raw_m = 1.20

            node._odom_cb(odom)
            node._raw_odom_cb(odom)
            node._raw_imu_cb(imu)
            node._lane_cb(lane)
            node._obstacle_cb(obs)
            return node._now_s()

        # Case A: EKF disabled -> raw wheel odom with wz_cov=0.05 MUST PASS safety checks
        node_raw = ControlNode.__new__(ControlNode)
        rclpy.node.Node.__init__(
            node_raw,
            'control_node_test_raw',
            parameter_overrides=[
                Parameter('odom_topic', Parameter.Type.STRING, '/wheel/odom_raw'),
                Parameter('use_ekf', Parameter.Type.BOOL, False),
                Parameter('check_cmd_vel_conflicts', Parameter.Type.BOOL, False),
            ],
        )
        node_raw._declare_parameters()
        node_raw._load_parameters()
        node_raw._lane_msg = None
        node_raw._lane_rx_s = None
        node_raw._lane_valid_ever = False
        node_raw._last_good_conf_s = None
        node_raw._odom_msg = None
        node_raw._odom_rx_s = None
        node_raw._odom_valid = False
        node_raw._raw_odom_rx_s = None
        node_raw._raw_odom_valid = False
        node_raw._raw_imu_rx_s = None
        node_raw._raw_imu_valid = False
        node_raw._obs_msg = None
        node_raw._obs_rx_s = None
        node_raw._ekf_x = node_raw._ekf_y = node_raw._ekf_v = node_raw._ekf_w = node_raw._ekf_yaw = 0.0
        node_raw._ekf_vx_cov = node_raw._ekf_wz_cov = 0.0
        node_raw._conflict_check_counter = 0
        node_raw._cmd_vel_conflict = False

        assert node_raw._using_ekf_odom is False
        now_s = _feed_healthy_streams(node_raw, vx_cov=0.002, wz_cov=0.050)
        fault, reason = node_raw._check_safety(now_s)
        assert fault is None, f'Expected raw odom (wz_cov=0.05) to pass, got {fault}: {reason}'

        # Freshness check preserved in raw mode
        fault_stale, _ = node_raw._check_safety(now_s + 1.0)
        assert fault_stale == ControlState.SAFE_STOP

        # Finite-value check preserved in raw mode
        bad_odom = _make_valid_odom(0.002, 0.050)
        bad_odom.pose.pose.position.x = float('nan')
        node_raw._odom_cb(bad_odom)
        fault_nan, _ = node_raw._check_safety(node_raw._now_s())
        assert fault_nan == ControlState.SAFE_STOP

        # Emergency-stop on obstacle preserved in raw mode
        now_s = _feed_healthy_streams(node_raw, vx_cov=0.002, wz_cov=0.050)
        obs_hit = ObstacleState()
        obs_hit.detected = True
        obs_hit.dist_m = 0.45
        obs_hit.raw_m = 0.45
        node_raw._obstacle_cb(obs_hit)
        fault_obs, _ = node_raw._check_safety(node_raw._now_s())
        assert fault_obs == ControlState.EMERGENCY_STOP
        node_raw.destroy_node()

        # Case B: EKF enabled -> wz_cov=0.05 MUST STILL BE REJECTED by max_ekf_wz_cov (0.02)
        node_ekf = ControlNode.__new__(ControlNode)
        rclpy.node.Node.__init__(
            node_ekf,
            'control_node_test_ekf',
            parameter_overrides=[
                Parameter('odom_topic', Parameter.Type.STRING, '/odometry/filtered'),
                Parameter('use_ekf', Parameter.Type.BOOL, True),
                Parameter('check_cmd_vel_conflicts', Parameter.Type.BOOL, False),
            ],
        )
        node_ekf._declare_parameters()
        node_ekf._load_parameters()
        node_ekf._lane_msg = None
        node_ekf._lane_rx_s = None
        node_ekf._lane_valid_ever = False
        node_ekf._last_good_conf_s = None
        node_ekf._odom_msg = None
        node_ekf._odom_rx_s = None
        node_ekf._odom_valid = False
        node_ekf._raw_odom_rx_s = None
        node_ekf._raw_odom_valid = False
        node_ekf._raw_imu_rx_s = None
        node_ekf._raw_imu_valid = False
        node_ekf._obs_msg = None
        node_ekf._obs_rx_s = None
        node_ekf._ekf_x = node_ekf._ekf_y = node_ekf._ekf_v = node_ekf._ekf_w = node_ekf._ekf_yaw = 0.0
        node_ekf._ekf_vx_cov = node_ekf._ekf_wz_cov = 0.0
        node_ekf._conflict_check_counter = 0
        node_ekf._cmd_vel_conflict = False

        assert node_ekf._using_ekf_odom is True
        now_s = _feed_healthy_streams(node_ekf, vx_cov=0.002, wz_cov=0.050)
        fault_ekf, reason_ekf = node_ekf._check_safety(now_s)
        assert fault_ekf == ControlState.SAFE_STOP and 'EKF wz covariance' in reason_ekf
        node_ekf.destroy_node()
    finally:
        if rclpy.ok():
            rclpy.shutdown()
