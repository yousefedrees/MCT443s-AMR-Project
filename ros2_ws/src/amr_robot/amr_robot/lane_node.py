"""Unified ROS 2 + OpenCV Lane Perception Node (Subteam B).

Combines camera undistortion, metric ground-plane Bird's-Eye View (BEV)
remapping, adaptive black-tape segmentation, multi-tape 1-lane / 2-lane
tracking, and debug overlay publishing directly inside a single ROS 2 node
(no separate lane_vision_core module).

Subscribed Topics:
    /camera/image_raw   (sensor_msgs/msg/Image)       Input BGR/RGB camera stream
    /camera/camera_info (sensor_msgs/msg/CameraInfo)  Optional live intrinsics/distortion
    /task/active_lane   (std_msgs/msg/Int8)           +1 = Right lane, -1 = Left lane

Published Topics:
    /perception/lane_state  (amr_interfaces/msg/LaneState)
    /perception/debug_image (sensor_msgs/msg/Image)   Side-by-side raw + BEV overlay

Sign Convention (Robot-Centric ROS REP-103: +X forward, +Y left, +Z up):
    e_y   > 0 : active lane center is to the LEFT of the robot  (+angular.z turns left)
    e_psi > 0 : active lane direction points LEFT of robot      (+angular.z turns left)
"""

from dataclasses import dataclass
import math
import os
import time
from typing import List, Optional, Tuple

from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge
import numpy as np
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import Int8
import yaml

from amr_interfaces.msg import LaneState


@dataclass
class TapeLine:
    """Linear model Y(X) = slope * X + intercept of a detected black tape in base_footprint."""

    slope: float
    intercept: float
    y_mid: float
    y_eval: float
    n_inliers: int
    x_min: float
    x_max: float
    rmse: float

    @property
    def span(self) -> float:
        return self.x_max - self.x_min


class LaneNode(Node):
    """Unified OpenCV + ROS 2 lane detection node for Task 1 (1-lane) and Task 2 (2-lane)."""

    def __init__(self) -> None:
        super().__init__('lane_node')

        self._declare_parameters()
        self._load_parameters()
        self.add_on_set_parameters_callback(self._on_parameters_changed)

        self.bridge = CvBridge()

        # Active target lane (+1 = Right lane, -1 = Left lane)
        self.active_lane: int = 1
        self._lane_initialized: bool = False
        self._auto_detect_mode: bool = False
        self.expected_ey: float = 0.0
        self.switch_transition_active: bool = False
        self.switch_start_wall_s: float = 0.0

        # Temporal smoothing & lost-lock state
        self.filt_ey: Optional[float] = None
        self.filt_epsi: Optional[float] = None
        self.last_valid_ey: float = 0.0
        self.last_valid_epsi: float = 0.0
        self.last_valid_wall_s: float = 0.0

        # Camera intrinsics & precomputed combined Undistort+BEV remap LUT
        self.cam_matrix: Optional[np.ndarray] = None
        self.dist_coeffs: Optional[np.ndarray] = None
        self.intrinsics_from_topic: bool = False
        self.lut_img_shape: Optional[Tuple[int, int]] = None
        self.lut_dirty: bool = True
        self.map1: Optional[np.ndarray] = None
        self.map2: Optional[np.ndarray] = None
        self.valid_mask_eroded: Optional[np.ndarray] = None
        self.roi_poly_raw: Optional[np.ndarray] = None
        self.bev_w: int = 0
        self.bev_h: int = 0

        # Load optional YAML calibration fallback before first CameraInfo arrives
        self._load_calibration_yaml()

        # Frame rate measurement
        self._last_frame_wall_s: Optional[float] = None
        self._fps_ema: float = 0.0

        # BEST_EFFORT depth-1 QoS connects to both RELIABLE (ros_gz_bridge) and
        # BEST_EFFORT (camera_ros) publishers while dropping stale frames.
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.create_subscription(Image, '/camera/image_raw', self._image_cb, sensor_qos)
        self.create_subscription(CameraInfo, '/camera/camera_info', self._camera_info_cb, sensor_qos)
        self.create_subscription(Int8, '/task/active_lane', self._lane_cb, 10)

        self.lane_pub = self.create_publisher(LaneState, '/perception/lane_state', 10)
        self.detected_lane_pub = self.create_publisher(Int8, '/perception/detected_lane', 10)
        self.debug_pub = self.create_publisher(Image, '/perception/debug_image', sensor_qos)
        self.debug_compressed_pub = self.create_publisher(
            CompressedImage, '/perception/debug_image/compressed', sensor_qos
        )
        self._last_debug_pub_wall_s: float = 0.0

        self.get_logger().info(
            'Unified lane_node started '
            f'(BEV X=[{self.bev_x_min_m:.2f}, {self.bev_x_max_m:.2f}] m, '
            f'Y=[-{self.bev_y_half_m:.2f}, +{self.bev_y_half_m:.2f}] m, '
            f'res={self.bev_res:.4f} m/px, tilt={self.camera_tilt_deg:.1f} deg).'
        )

    # ------------------------------------------------------------------
    # Parameter management
    # ------------------------------------------------------------------
    def _declare_parameters(self) -> None:
        self.declare_parameter('camera_calib_file', '')
        self.declare_parameter('default_hfov_rad', 1.8326)
        self.declare_parameter('camera_x_m', 0.1764)
        self.declare_parameter('camera_y_m', 0.0004)
        self.declare_parameter('camera_z_m', 0.2038)
        self.declare_parameter('camera_tilt_deg', 30.0)

        self.declare_parameter('bev_x_min_m', 0.27)
        self.declare_parameter('bev_x_max_m', 1.47)
        self.declare_parameter('bev_y_half_m', 0.80)
        self.declare_parameter('auto_detect_bev_y_half_m', 0.78)
        self.declare_parameter('bev_resolution_m_per_px', 0.005)

        self.declare_parameter('adaptive_block_size', 31)
        self.declare_parameter('adaptive_c', 18.0)
        self.declare_parameter('max_tape_gray', 95)
        self.declare_parameter('max_tape_chroma', 35)
        self.declare_parameter('fov_border_erode_px', 5)

        self.declare_parameter('num_slices', 24)
        self.declare_parameter('min_slice_fill_ratio', 0.35)
        self.declare_parameter('min_tape_width_m', 0.008)
        self.declare_parameter('max_tape_width_m', 0.085)
        self.declare_parameter('max_track_jump_m', 0.065)
        self.declare_parameter('max_track_gap_slices', 4)
        self.declare_parameter('min_bands_per_line', 4)
        self.declare_parameter('min_line_span_m', 0.16)
        self.declare_parameter('max_line_rmse_m', 0.025)
        self.declare_parameter('max_heading_deg', 45.0)
        self.declare_parameter('line_merge_dist_m', 0.12)

        self.declare_parameter('lane_width_m', 0.40)
        self.declare_parameter('lane_width_tol_m', 0.12)
        self.declare_parameter('track_lanes', 0)
        self.declare_parameter('eval_x_m', 0.0)
        self.declare_parameter('ema_alpha', 0.75)
        self.declare_parameter('lost_timeout_s', 0.5)

        self.declare_parameter('publish_debug_image', True)
        self.declare_parameter('always_publish_debug', False)

    def _load_parameters(self) -> None:
        self.camera_calib_file = str(self.get_parameter('camera_calib_file').value)
        self.default_hfov_rad = float(self.get_parameter('default_hfov_rad').value)
        self.camera_x_m = float(self.get_parameter('camera_x_m').value)
        self.camera_y_m = float(self.get_parameter('camera_y_m').value)
        self.camera_z_m = float(self.get_parameter('camera_z_m').value)
        self.camera_tilt_deg = float(self.get_parameter('camera_tilt_deg').value)

        self.bev_x_min_m = float(self.get_parameter('bev_x_min_m').value)
        self.bev_x_max_m = float(self.get_parameter('bev_x_max_m').value)
        self.bev_y_half_m = float(self.get_parameter('bev_y_half_m').value)
        self.auto_detect_bev_y_half_m = float(self.get_parameter('auto_detect_bev_y_half_m').value)
        self.bev_res = float(self.get_parameter('bev_resolution_m_per_px').value)

        blk = int(self.get_parameter('adaptive_block_size').value)
        self.adaptive_block_size = max(3, blk if blk % 2 == 1 else blk + 1)
        self.adaptive_c = float(self.get_parameter('adaptive_c').value)
        self.max_tape_gray = int(self.get_parameter('max_tape_gray').value)
        self.max_tape_chroma = int(self.get_parameter('max_tape_chroma').value)
        self.fov_border_erode_px = max(0, int(self.get_parameter('fov_border_erode_px').value))

        self.num_slices = max(6, int(self.get_parameter('num_slices').value))
        self.min_slice_fill_ratio = float(self.get_parameter('min_slice_fill_ratio').value)
        self.min_tape_width_m = float(self.get_parameter('min_tape_width_m').value)
        self.max_tape_width_m = float(self.get_parameter('max_tape_width_m').value)
        self.max_track_jump_m = float(self.get_parameter('max_track_jump_m').value)
        self.max_track_gap_slices = max(1, int(self.get_parameter('max_track_gap_slices').value))
        self.min_bands_per_line = max(2, int(self.get_parameter('min_bands_per_line').value))
        self.min_line_span_m = float(self.get_parameter('min_line_span_m').value)
        self.max_line_rmse_m = float(self.get_parameter('max_line_rmse_m').value)
        self.max_heading_deg = float(self.get_parameter('max_heading_deg').value)
        self.line_merge_dist_m = float(self.get_parameter('line_merge_dist_m').value)

        self.lane_width_m = float(self.get_parameter('lane_width_m').value)
        self.lane_width_tol_m = float(self.get_parameter('lane_width_tol_m').value)
        self.track_lanes = int(self.get_parameter('track_lanes').value)
        self.eval_x_m = float(self.get_parameter('eval_x_m').value)
        self.ema_alpha = min(1.0, max(0.05, float(self.get_parameter('ema_alpha').value)))
        self.lost_timeout_s = max(0.05, float(self.get_parameter('lost_timeout_s').value))

        self.publish_debug_image = bool(self.get_parameter('publish_debug_image').value)
        self.always_publish_debug = bool(self.get_parameter('always_publish_debug').value)

    def _on_parameters_changed(self, params) -> SetParametersResult:
        lut_params = {
            'default_hfov_rad', 'camera_x_m', 'camera_y_m', 'camera_z_m',
            'camera_tilt_deg', 'bev_x_min_m', 'bev_x_max_m', 'bev_y_half_m',
            'bev_resolution_m_per_px', 'fov_border_erode_px',
        }
        changed_names = {p.name for p in params}
        # Apply updated values into local cache after ROS stores them
        for p in params:
            name, val = p.name, p.value
            if name == 'adaptive_block_size':
                blk = int(val)
                self.adaptive_block_size = max(3, blk if blk % 2 == 1 else blk + 1)
            elif name == 'bev_resolution_m_per_px':
                if float(val) <= 0.0:
                    return SetParametersResult(successful=False, reason='bev_resolution_m_per_px must be > 0')
                self.bev_res = float(val)
            elif name == 'ema_alpha':
                self.ema_alpha = min(1.0, max(0.05, float(val)))
            elif hasattr(self, name):
                setattr(self, name, val)

        if changed_names & lut_params:
            self.lut_dirty = True
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------------
    # Camera calibration & combined Undistort + BEV remap LUT
    # ------------------------------------------------------------------
    def _load_calibration_yaml(self) -> None:
        calib_path = self.camera_calib_file
        if not calib_path:
            try:
                pkg_share = get_package_share_directory('amr_robot')
                calib_path = os.path.join(pkg_share, 'config', 'camera_calib.yaml')
            except Exception:
                return

        if not os.path.isfile(calib_path):
            return

        try:
            with open(calib_path, 'r', encoding='utf-8') as f:
                data = yaml.safe_load(f) or {}
            cm = data.get('camera_matrix', {})
            dc = data.get('distortion_coefficients', {})
            cm_data = cm.get('data') if isinstance(cm, dict) else cm
            dc_data = dc.get('data') if isinstance(dc, dict) else dc
            if cm_data and len(cm_data) == 9:
                self.cam_matrix = np.array(cm_data, dtype=np.float64).reshape(3, 3)
                if dc_data:
                    self.dist_coeffs = np.array(dc_data, dtype=np.float64).reshape(-1, 1)
                else:
                    self.dist_coeffs = np.zeros((5, 1), dtype=np.float64)
                self.lut_dirty = True
                self.get_logger().info(f'Loaded camera intrinsics from {calib_path}')
        except Exception as exc:
            self.get_logger().warn(f'Could not parse camera calibration YAML {calib_path}: {exc}')

    def _camera_info_cb(self, msg: CameraInfo) -> None:
        k_arr = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        if k_arr[0, 0] <= 0.0 or k_arr[1, 1] <= 0.0:
            return

        d_arr = (
            np.array(msg.d, dtype=np.float64).reshape(-1, 1)
            if len(msg.d) > 0
            else np.zeros((5, 1), dtype=np.float64)
        )

        changed = (
            not self.intrinsics_from_topic
            or self.cam_matrix is None
            or not np.allclose(self.cam_matrix, k_arr, atol=1e-4)
            or self.dist_coeffs is None
            or self.dist_coeffs.shape != d_arr.shape
            or not np.allclose(self.dist_coeffs, d_arr, atol=1e-5)
        )
        if changed:
            self.cam_matrix = k_arr
            self.dist_coeffs = d_arr
            self.intrinsics_from_topic = True
            self.lut_dirty = True
            self.get_logger().info(
                f'Updated camera intrinsics from /camera/camera_info '
                f'(fx={k_arr[0, 0]:.1f}, fy={k_arr[1, 1]:.1f}, '
                f'cx={k_arr[0, 2]:.1f}, cy={k_arr[1, 2]:.1f}, D_len={len(d_arr)}).'
            )

    @property
    def _active_bev_y_half_m(self) -> float:
        if self._auto_detect_mode and self.track_lanes != 1:
            return max(self.bev_y_half_m, self.auto_detect_bev_y_half_m)
        return self.bev_y_half_m

    def _build_bev_lut(self, img_h: int, img_w: int) -> None:
        """Precompute single-pass (Undistort + Metric Ground-Plane BEV) remap tables."""
        if self.cam_matrix is None:
            fx = (img_w * 0.5) / math.tan(self.default_hfov_rad * 0.5)
            self.cam_matrix = np.array(
                [[fx, 0.0, img_w * 0.5], [0.0, fx, img_h * 0.5], [0.0, 0.0, 1.0]],
                dtype=np.float64,
            )
            self.dist_coeffs = np.zeros((5, 1), dtype=np.float64)

        k_mat = self.cam_matrix
        d_vec = self.dist_coeffs if self.dist_coeffs is not None else np.zeros((5, 1), dtype=np.float64)

        y_half = self._active_bev_y_half_m
        self.bev_w = max(32, int(round((2.0 * y_half) / self.bev_res)))
        self.bev_h = max(32, int(round((self.bev_x_max_m - self.bev_x_min_m) / self.bev_res)))

        # Metric ground-plane coordinates in base_footprint (+X forward, +Y left, Z = 0):
        #   row 0        -> X_max (top of BEV, farthest)
        #   row bev_h-1  -> X_min (bottom of BEV, nearest)
        #   col 0        -> +Y_half (left of BEV)
        #   col bev_w-1  -> -Y_half (right of BEV)
        x_coords = self.bev_x_max_m - (np.arange(self.bev_h, dtype=np.float64) + 0.5) * self.bev_res
        y_coords = y_half - (np.arange(self.bev_w, dtype=np.float64) + 0.5) * self.bev_res
        grid_x, grid_y = np.meshgrid(x_coords, y_coords, indexing='ij')

        pts_opt, z_opt = self._ground_to_optical(grid_x, grid_y)

        # Project 3D optical points through (K, D) -> distorted raw image pixels (u, v)
        rvec = np.zeros((3, 1), dtype=np.float64)
        tvec = np.zeros((3, 1), dtype=np.float64)
        proj, _ = cv2.projectPoints(pts_opt.reshape(-1, 1, 3), rvec, tvec, k_mat, d_vec)
        proj = proj.reshape(self.bev_h, self.bev_w, 2)

        map_x = proj[:, :, 0].astype(np.float32)
        map_y = proj[:, :, 1].astype(np.float32)

        valid = (
            (z_opt > 0.05)
            & (map_x >= 0.0)
            & (map_x <= float(img_w - 1))
            & (map_y >= 0.0)
            & (map_y <= float(img_h - 1))
        )
        map_x[~valid] = -1.0
        map_y[~valid] = -1.0

        # Convert to fixed-point CV_16SC2 LUT for fastest cv2.remap execution
        self.map1, self.map2 = cv2.convertMaps(map_x, map_y, cv2.CV_16SC2)

        valid_u8 = valid.astype(np.uint8) * 255
        if self.fov_border_erode_px > 0:
            k_sz = 2 * self.fov_border_erode_px + 1
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k_sz, k_sz))
            valid_u8 = cv2.erode(valid_u8, kernel)
        self.valid_mask_eroded = valid_u8 > 0

        # Precompute BEV ROI trapezoid outline on the raw image for debug visualization
        corners_x = np.array(
            [self.bev_x_min_m, self.bev_x_min_m, self.bev_x_max_m, self.bev_x_max_m],
            dtype=np.float64,
        )
        corners_y = np.array(
            [y_half, -y_half, -y_half, y_half],
            dtype=np.float64,
        )
        c_opt, _ = self._ground_to_optical(corners_x, corners_y)
        c_proj, _ = cv2.projectPoints(c_opt.reshape(-1, 1, 3), rvec, tvec, k_mat, d_vec)
        self.roi_poly_raw = np.round(c_proj.reshape(-1, 2)).astype(np.int32)

        self.lut_img_shape = (img_h, img_w)
        self.lut_dirty = False

    def _ground_to_optical(
        self, x_ground: np.ndarray, y_ground: np.ndarray
    ) -> Tuple[np.ndarray, np.ndarray]:
        """Transform ground points (X, Y, 0) in base_footprint to camera_optical_frame."""
        tilt_rad = math.radians(self.camera_tilt_deg)
        cos_t = math.cos(tilt_rad)
        sin_t = math.sin(tilt_rad)

        dx = x_ground - self.camera_x_m
        dy = y_ground - self.camera_y_m
        dz = -self.camera_z_m

        # Rotate from base_footprint into camera_link (R_y(-tilt))
        x_cam = cos_t * dx - sin_t * dz
        y_cam = dy
        z_cam = sin_t * dx + cos_t * dz

        # Convert camera_link (+X fwd, +Y left, +Z up) -> optical (+X right, +Y down, +Z fwd)
        x_opt = -y_cam
        y_opt = -z_cam
        z_opt = x_cam

        pts_opt = np.stack((x_opt, y_opt, z_opt), axis=-1)
        return pts_opt, z_opt

    # ------------------------------------------------------------------
    # ROS 2 Callbacks
    # ------------------------------------------------------------------
    def _lane_cb(self, msg: Int8) -> None:
        raw_val = int(msg.data)
        if raw_val == 0:
            # Startup auto-detect request from control_node: widen BEV until +1/-1 is locked.
            if self.track_lanes != 1 and not self._auto_detect_mode:
                self._auto_detect_mode = True
                self.lut_dirty = True
                self.get_logger().info(
                    f'Auto-detecting starting lane (wide BEV Y=+/-{self._active_bev_y_half_m:.2f} m)...'
                )
            return
        new_lane = 1 if raw_val > 0 else -1
        if self._auto_detect_mode:
            self._auto_detect_mode = False
            self.lut_dirty = True
            self.filt_ey = None
            self.filt_epsi = None
        if not self._lane_initialized:
            # First /task/active_lane message establishes initial starting lane without a fake switch shift.
            self._lane_initialized = True
            self.active_lane = new_lane
            self.get_logger().info(
                f'Initial active lane set to {"RIGHT (+1)" if new_lane > 0 else "LEFT (-1)"}.'
            )
            return
        if new_lane != self.active_lane:
            # Shift expected lateral target instantaneously by +/- lane_width_m:
            #   Right (+1) -> Left (-1): target shifts +lane_width_m (to robot's LEFT)
            #   Left  (-1) -> Right (+1): target shifts -lane_width_m (to robot's RIGHT)
            delta_y = 0.5 * float(self.active_lane - new_lane) * self.lane_width_m
            self.expected_ey += delta_y
            self.active_lane = new_lane
            self.filt_ey = None
            self.filt_epsi = None
            self.switch_transition_active = True
            self.switch_start_wall_s = time.monotonic()
            self.get_logger().info(
                f'Active lane switched to {"RIGHT (+1)" if new_lane > 0 else "LEFT (-1)"} '
                f'(expected e_y -> {self.expected_ey:+.3f} m).'
            )

    def _image_cb(self, msg: Image) -> None:
        now_wall = time.monotonic()
        if self._last_frame_wall_s is not None:
            dt = now_wall - self._last_frame_wall_s
            if dt > 1e-4:
                inst_fps = 1.0 / dt
                self._fps_ema = inst_fps if self._fps_ema == 0.0 else 0.85 * self._fps_ema + 0.15 * inst_fps
        self._last_frame_wall_s = now_wall

        try:
            bgr_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:
            self.get_logger().error(f'cv_bridge conversion failed: {exc}')
            return

        if bgr_img is None or bgr_img.size == 0:
            return

        img_h, img_w = bgr_img.shape[:2]
        if self.lut_dirty or self.lut_img_shape != (img_h, img_w):
            self._build_bev_lut(img_h, img_w)

        e_y, e_psi, confidence, bev_bgr, tape_mask, lines, active_pair = self._process_frame(
            bgr_img, now_wall
        )

        # Publish /perception/lane_state
        out = LaneState()
        out.header = msg.header
        out.e_y = float(e_y)
        out.e_psi = float(e_psi)
        out.confidence = float(confidence)
        self.lane_pub.publish(out)

        # Publish /perception/detected_lane ONLY while stationary startup auto-detect is active
        # (zero overhead during normal racing or explicit active_lane = +1/-1 runs).
        if self._auto_detect_mode and self.track_lanes != 1:
            det_msg = Int8()
            det_msg.data = self._detect_starting_lane(lines)
            self.detected_lane_pub.publish(det_msg)

        # Publish debug overlay only when enabled & observed (zero overhead in race runs)
        raw_subs = self.debug_pub.get_subscription_count()
        comp_subs = self.debug_compressed_pub.get_subscription_count()
        if self.publish_debug_image and (
            self.always_publish_debug or raw_subs > 0 or comp_subs > 0
        ):
            if (now_wall - self._last_debug_pub_wall_s) >= (1.0 / 15.0):
                self._last_debug_pub_wall_s = now_wall
                dbg = self._render_debug_image(
                    bgr_img, bev_bgr, tape_mask, lines, active_pair, e_y, e_psi, confidence
                )
                if self.always_publish_debug or raw_subs > 0:
                    dbg_msg = self.bridge.cv2_to_imgmsg(dbg, encoding='bgr8')
                    dbg_msg.header = msg.header
                    self.debug_pub.publish(dbg_msg)
                if comp_subs > 0:
                    ok, buf = cv2.imencode('.jpg', dbg, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
                    if ok:
                        cmsg = CompressedImage()
                        cmsg.header = msg.header
                        cmsg.format = 'jpeg'
                        cmsg.data = buf.tobytes()
                        self.debug_compressed_pub.publish(cmsg)

    # ------------------------------------------------------------------
    # Core OpenCV Machine-Vision Pipeline
    # ------------------------------------------------------------------
    def _process_frame(
        self, bgr_img: np.ndarray, now_wall: float
    ) -> Tuple[float, float, float, np.ndarray, np.ndarray, List[TapeLine], Tuple[Optional[TapeLine], Optional[TapeLine]]]:
        # 1. Single-pass Undistortion + Ground-Plane BEV Remap
        bev_bgr = cv2.remap(
            bgr_img,
            self.map1,
            self.map2,
            interpolation=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT,
            borderValue=(255, 255, 255),
        )

        # 2. Adaptive Black-Tape Segmentation (glare & lighting robust)
        tape_mask = self._segment_black_tape(bev_bgr)

        # 3. Horizontal Slice Run-Width Filtering + Multi-Tape Line Fitting
        lines = self._extract_tape_lines(tape_mask)

        # 4. Active Lane Selection (1-lane & 2-lane aware via /task/active_lane)
        raw_ey, raw_epsi, confidence, active_pair = self._select_active_lane(lines, now_wall)

        # 5. Temporal Smoothing & Lost-Lock Fallback
        if confidence > 0.0:
            if self.filt_ey is None or self.filt_epsi is None:
                self.filt_ey = raw_ey
                self.filt_epsi = raw_epsi
            else:
                a = self.ema_alpha
                self.filt_ey = a * raw_ey + (1.0 - a) * self.filt_ey
                self.filt_epsi = a * raw_epsi + (1.0 - a) * self.filt_epsi

            e_y = self.filt_ey
            e_psi = self.filt_epsi
            self.last_valid_ey = e_y
            self.last_valid_epsi = e_psi
            self.last_valid_wall_s = now_wall

            # Update tracking prior smoothly when locked on a real tape pair (not inferred adjacent offset)
            if confidence >= 0.70 and not (self.switch_transition_active and abs(e_y) > 0.22):
                self.expected_ey = 0.7 * e_y + 0.3 * self.expected_ey
                if self.switch_transition_active and abs(e_y) < 0.16:
                    self.switch_transition_active = False
            elif self.switch_transition_active:
                # Decay expected_ey smoothly toward 0 so target lane locks immediately once crossed
                self.expected_ey *= 0.90
        else:
            if (now_wall - self.last_valid_wall_s) > self.lost_timeout_s:
                e_y = 0.0
                e_psi = 0.0
                self.filt_ey = None
                self.filt_epsi = None
            else:
                e_y = self.last_valid_ey
                e_psi = self.last_valid_epsi

        if self.switch_transition_active and (now_wall - self.switch_start_wall_s) > 1.5:
            self.switch_transition_active = False
            self.expected_ey = 0.0

        return e_y, e_psi, confidence, bev_bgr, tape_mask, lines, active_pair

    def _segment_black_tape(self, bev_bgr: np.ndarray) -> np.ndarray:
        """Segment matte black electrical tape in BEV using adaptive threshold + dark/chroma gates."""
        bev_gray = cv2.cvtColor(bev_bgr, cv2.COLOR_BGR2GRAY)
        bev_blur = cv2.GaussianBlur(bev_gray, (3, 3), 0)

        adapt = cv2.adaptiveThreshold(
            bev_blur,
            255,
            cv2.ADAPTIVE_THRESH_MEAN_C,
            cv2.THRESH_BINARY_INV,
            self.adaptive_block_size,
            self.adaptive_c,
        )

        # Dark brightness gate rejects tile grout & tan cardboard boxes;
        # low chroma gate rejects saturated green/red start/finish markers.
        dark_mask = bev_blur <= self.max_tape_gray
        chroma = np.max(bev_bgr, axis=2).astype(np.int16) - np.min(bev_bgr, axis=2).astype(np.int16)
        chroma_mask = chroma <= self.max_tape_chroma

        tape_mask = (adapt > 0) & dark_mask & chroma_mask
        if self.valid_mask_eroded is not None:
            tape_mask &= self.valid_mask_eroded

        return tape_mask

    def _extract_tape_lines(self, tape_mask: np.ndarray) -> List[TapeLine]:
        """Extract candidate parallel black-tape lines via slice run-width filtering & tracking."""
        h, w = tape_mask.shape
        slice_edges = np.linspace(h, 0, self.num_slices + 1, dtype=np.int32)
        min_w_px = max(1, int(math.floor(self.min_tape_width_m / self.bev_res)))
        max_w_px = max(min_w_px + 1, int(math.ceil(self.max_tape_width_m / self.bev_res)))
        max_slope = math.tan(math.radians(self.max_heading_deg))

        # Active tracks: list of dicts {'pts': [(x, y), ...], 'last_slice': int}
        tracks: List[dict] = []

        for s_idx in range(self.num_slices):
            r_bot = int(slice_edges[s_idx])
            r_top = int(slice_edges[s_idx + 1])
            if r_bot <= r_top:
                continue

            band = tape_mask[r_top:r_bot, :]
            col_active = band.mean(axis=0) >= self.min_slice_fill_ratio
            if not np.any(col_active):
                continue

            # Extract contiguous horizontal runs in this slice
            padded = np.concatenate(([False], col_active, [False]))
            diffs = np.diff(padded.astype(np.int8))
            starts = np.flatnonzero(diffs == 1)
            ends = np.flatnonzero(diffs == -1) - 1

            r_mid = 0.5 * (r_top + r_bot - 1)
            x_m = self.bev_x_max_m - (r_mid + 0.5) * self.bev_res

            y_half = self._active_bev_y_half_m
            detections_y: List[float] = []
            for c0, c1 in zip(starts, ends):
                run_w = int(c1 - c0 + 1)
                if min_w_px <= run_w <= max_w_px:
                    c_mid = 0.5 * (c0 + c1)
                    y_m = y_half - (c_mid + 0.5) * self.bev_res
                    detections_y.append(float(y_m))

            if not detections_y:
                continue

            # Greedy nearest-neighbor association to active tracks
            used_tracks = set()
            unmatched_y: List[float] = []

            # Compute predicted Y for each eligible track
            eligible_tracks: List[Tuple[int, float, float]] = []
            for t_idx, trk in enumerate(tracks):
                gap = s_idx - trk['last_slice']
                if gap <= self.max_track_gap_slices:
                    pts = trk['pts']
                    if len(pts) >= 2:
                        k_back = min(len(pts), 4)
                        dx = pts[-1][0] - pts[-k_back][0]
                        dy = pts[-1][1] - pts[-k_back][1]
                        slope_est = float(np.clip(dy / dx, -max_slope, max_slope)) if abs(dx) > 1e-4 else 0.0
                        y_pred = pts[-1][1] + slope_est * (x_m - pts[-1][0])
                    else:
                        y_pred = pts[-1][1]
                    max_dist = min(2.0 * self.max_track_jump_m, self.max_track_jump_m * float(gap))
                    eligible_tracks.append((t_idx, y_pred, max_dist))

            # Build (dist, det_i, t_idx) candidate pairs and assign closest first
            cand_pairs = []
            for det_i, y_det in enumerate(detections_y):
                for t_idx, y_pred, max_dist in eligible_tracks:
                    dist = abs(y_det - y_pred)
                    if dist <= max_dist:
                        cand_pairs.append((dist, det_i, t_idx))
            cand_pairs.sort(key=lambda item: item[0])

            assigned_dets = set()
            for _, det_i, t_idx in cand_pairs:
                if det_i in assigned_dets or t_idx in used_tracks:
                    continue
                tracks[t_idx]['pts'].append((x_m, detections_y[det_i]))
                tracks[t_idx]['last_slice'] = s_idx
                assigned_dets.add(det_i)
                used_tracks.add(t_idx)

            for det_i, y_det in enumerate(detections_y):
                if det_i not in assigned_dets:
                    unmatched_y.append(y_det)

            for y_det in unmatched_y:
                tracks.append({'pts': [(x_m, y_det)], 'last_slice': s_idx})

        # Fit robust lines to valid tracks
        x_mid_bev = 0.5 * (self.bev_x_min_m + self.bev_x_max_m)
        raw_lines: List[TapeLine] = []

        for trk in tracks:
            pts = trk['pts']
            if len(pts) < self.min_bands_per_line:
                continue
            arr = np.array(pts, dtype=np.float64)
            xs = arr[:, 0]
            ys = arr[:, 1]
            if float(xs.max() - xs.min()) < self.min_line_span_m:
                continue

            # Pass 1: OLS fit
            slope, intercept = self._fit_line_ols(xs, ys)
            residuals = np.abs(ys - (slope * xs + intercept))
            inlier_thresh = max(0.02, 1.5 * self.max_line_rmse_m)
            inliers = residuals <= inlier_thresh
            if int(np.sum(inliers)) >= self.min_bands_per_line:
                xs = xs[inliers]
                ys = ys[inliers]
                slope, intercept = self._fit_line_ols(xs, ys)

            if float(xs.max() - xs.min()) < self.min_line_span_m:
                continue
            if abs(slope) > max_slope:
                continue

            rmse = float(np.sqrt(np.mean((ys - (slope * xs + intercept)) ** 2)))
            if rmse > self.max_line_rmse_m:
                continue

            raw_lines.append(
                TapeLine(
                    slope=float(slope),
                    intercept=float(intercept),
                    y_mid=float(slope * x_mid_bev + intercept),
                    y_eval=float(slope * self.eval_x_m + intercept),
                    n_inliers=int(len(xs)),
                    x_min=float(xs.min()),
                    x_max=float(xs.max()),
                    rmse=rmse,
                )
            )

        if not raw_lines:
            return []

        # Merge duplicate tracks that represent the same physical tape
        raw_lines.sort(key=lambda ln: ln.n_inliers * ln.span, reverse=True)
        merged: List[TapeLine] = []
        for cand in raw_lines:
            if all(abs(cand.y_mid - kept.y_mid) >= self.line_merge_dist_m for kept in merged):
                merged.append(cand)

        # Parallel consistency check: reject non-parallel rogue edges when >= 2 lines exist
        if len(merged) >= 2:
            angles = np.array([math.atan(ln.slope) for ln in merged], dtype=np.float64)
            weights = np.array([float(ln.n_inliers) for ln in merged], dtype=np.float64)
            best_ang = angles[int(np.argmax(weights))]
            # Keep lines within 12 deg of the strongest cluster's consensus angle
            cluster_mask = np.abs(angles - best_ang) <= math.radians(12.0)
            if int(np.sum(cluster_mask)) >= 2:
                merged = [ln for ln, keep in zip(merged, cluster_mask) if keep]

        # Sort right-to-left (ascending Y in base_footprint: -Y right -> +Y left)
        merged.sort(key=lambda ln: ln.y_mid)
        return merged

    @staticmethod
    def _fit_line_ols(xs: np.ndarray, ys: np.ndarray) -> Tuple[float, float]:
        x_mean = float(np.mean(xs))
        y_mean = float(np.mean(ys))
        dx = xs - x_mean
        denom = float(np.dot(dx, dx))
        if denom < 1e-9:
            return 0.0, y_mean
        slope = float(np.dot(dx, ys - y_mean) / denom)
        intercept = y_mean - slope * x_mean
        return slope, intercept

    def _detect_starting_lane(self, lines: List[TapeLine]) -> int:
        """Infer whether robot sits in Right (+1) or Left (-1) lane from a strict 3-tape triplet.

        Requires adjacent tapes to agree within 7.5 deg (outer tapes within 11.5 deg to tolerate
        +/-3 deg camera mount pitch fan-out) and cleanly fitted (rmse <= 0.015 m), so raised
        hallway baseboards / wall edges (which flare diagonally or noisily in BEV) are rejected.

        Returns +1 (Right lane: 3rd tape visible to the left at +lane_width_m),
                -1 (Left lane:  3rd tape visible to the right at -lane_width_m),
                 0 (uncertain / ambiguous / fewer than 3 real tapes).
        """
        if self.track_lanes == 1 or len(lines) < 3:
            return 0

        w_nom = self.lane_width_m
        w_tol = min(self.lane_width_tol_m, 0.11)
        max_adj_angle_diff = math.radians(7.0)
        max_outer_angle_diff = math.radians(11.5)
        max_triplet_rmse = 0.009
        best_by_lane: dict[int, float] = {}

        def _pair_spacing(a: TapeLine, b: TapeLine) -> float:
            x_lo = max(a.x_min, b.x_min)
            x_hi = min(a.x_max, b.x_max)
            if x_hi > x_lo + 0.05:
                x_mid = 0.5 * (x_lo + x_hi)
                return (b.slope * x_mid + b.intercept) - (a.slope * x_mid + a.intercept)
            return b.y_mid - a.y_mid

        n = len(lines)
        for i in range(n - 2):
            l_r = lines[i]
            if l_r.rmse > max_triplet_rmse:
                continue
            ang_r = math.atan(l_r.slope)
            for j in range(i + 1, n - 1):
                l_c = lines[j]
                if l_c.rmse > max_triplet_rmse:
                    continue
                d1 = _pair_spacing(l_r, l_c)
                if abs(d1 - w_nom) > w_tol:
                    continue
                ang_c = math.atan(l_c.slope)
                if abs(ang_r - ang_c) > max_adj_angle_diff:
                    continue
                for k in range(j + 1, n):
                    l_l = lines[k]
                    if l_l.rmse > max_triplet_rmse:
                        continue
                    d2 = _pair_spacing(l_c, l_l)
                    if abs(d2 - w_nom) > w_tol:
                        continue
                    ang_l = math.atan(l_l.slope)
                    if (
                        abs(ang_l - ang_c) > max_adj_angle_diff
                        or abs(ang_l - ang_r) > max_outer_angle_diff
                    ):
                        continue
                    c_right = 0.5 * (l_r.y_eval + l_c.y_eval)
                    c_left = 0.5 * (l_c.y_eval + l_l.y_eval)
                    abs_r = abs(c_right)
                    abs_l = abs(c_left)
                    center_dist = min(abs_r, abs_l)
                    if center_dist > 0.16 or abs(abs_r - abs_l) < 0.12:
                        continue
                    lane = 1 if abs_r < abs_l else -1
                    ang_spread = abs(ang_c - ang_r) + abs(ang_l - ang_c)
                    rmse_sum = l_r.rmse + l_c.rmse + l_l.rmse
                    score = (
                        center_dist
                        + 0.5 * (abs(d1 - w_nom) + abs(d2 - w_nom))
                        + 0.35 * ang_spread
                        + 4.0 * rmse_sum
                        - 0.002 * float(l_r.n_inliers + l_c.n_inliers + l_l.n_inliers)
                    )
                    if lane not in best_by_lane or score < best_by_lane[lane]:
                        best_by_lane[lane] = score

        if not best_by_lane:
            return 0
        if 1 in best_by_lane and -1 in best_by_lane:
            if abs(best_by_lane[1] - best_by_lane[-1]) < 0.04:
                return 0
            return 1 if best_by_lane[1] < best_by_lane[-1] else -1
        return next(iter(best_by_lane.keys()))

    def _select_active_lane(
        self, lines: List[TapeLine], now_wall: float
    ) -> Tuple[float, float, float, Tuple[Optional[TapeLine], Optional[TapeLine]]]:
        """Select active lane from detected tapes (handles 1-lane, 2-lane, and partial occlusions)."""
        _ = now_wall
        if not lines:
            return 0.0, 0.0, 0.0, (None, None)

        w_nom = self.lane_width_m
        w_tol = self.lane_width_tol_m

        # 1. Check for a 3-tape (2-lane) triplet: (y_R, y_C, y_L) spaced by ~W each
        if len(lines) >= 3 and self.track_lanes != 1:
            best_triplet = None
            best_err = float('inf')
            for i in range(len(lines) - 2):
                d1 = lines[i + 1].y_mid - lines[i].y_mid
                d2 = lines[i + 2].y_mid - lines[i + 1].y_mid
                if abs(d1 - w_nom) <= w_tol and abs(d2 - w_nom) <= w_tol:
                    err = abs(d1 - w_nom) + abs(d2 - w_nom)
                    if err < best_err:
                        best_err = err
                        best_triplet = (lines[i], lines[i + 1], lines[i + 2])

            if best_triplet is not None:
                l_r, l_c, l_l = best_triplet
                # Active lane: +1 = Right (l_r, l_c), -1 = Left (l_c, l_l).
                # While auto-detecting startup lane, track whichever lane the robot is currently inside.
                if self._auto_detect_mode:
                    c_r = 0.5 * (l_r.y_eval + l_c.y_eval)
                    c_l = 0.5 * (l_c.y_eval + l_l.y_eval)
                    pair = (l_r, l_c) if abs(c_r) <= abs(c_l) else (l_c, l_l)
                else:
                    pair = (l_r, l_c) if self.active_lane >= 0 else (l_c, l_l)
                e_psi = self._weighted_heading([l_r, l_c, l_l])
                e_y = 0.5 * (pair[0].y_eval + pair[1].y_eval)
                spacing_err = abs((pair[1].y_mid - pair[0].y_mid) - w_nom)
                conf = self._pair_confidence(pair[0], pair[1], spacing_err, cap=1.0)
                self.switch_transition_active = False
                return e_y, e_psi, conf, pair

        # 2. Check for 1-lane pairs (~W spacing)
        if len(lines) >= 2:
            w_pairs: List[Tuple[TapeLine, TapeLine, float]] = []
            for i in range(len(lines)):
                for j in range(i + 1, len(lines)):
                    d = lines[j].y_mid - lines[i].y_mid
                    if abs(d - w_nom) <= w_tol:
                        w_pairs.append((lines[i], lines[j], abs(d - w_nom)))

            if w_pairs:
                # Score direct pairs (and during a lane switch, inferred adjacent lane if 3rd tape is out of FOV)
                best_choice = None
                best_cost = float('inf')
                for l_a, l_b, sp_err in w_pairs:
                    c_direct = 0.5 * (l_a.y_eval + l_b.y_eval)
                    cost_direct = abs(c_direct - self.expected_ey) + 0.5 * sp_err
                    if cost_direct < best_cost:
                        best_cost = cost_direct
                        best_choice = ('direct', l_a, l_b, c_direct, sp_err)

                    if self.switch_transition_active and self.track_lanes != 1:
                        if self.active_lane < 0:
                            c_adj = l_b.y_eval + 0.5 * w_nom
                            cost_adj = abs(c_adj - self.expected_ey) + 0.08
                            if cost_adj < best_cost:
                                best_cost = cost_adj
                                best_choice = ('infer_left', l_b, None, c_adj, sp_err)
                        else:
                            c_adj = l_a.y_eval - 0.5 * w_nom
                            cost_adj = abs(c_adj - self.expected_ey) + 0.08
                            if cost_adj < best_cost:
                                best_cost = cost_adj
                                best_choice = ('infer_right', None, l_a, c_adj, sp_err)

                assert best_choice is not None
                kind, l_a, l_b, e_y, sp_err = best_choice
                if kind == 'direct' and l_a is not None and l_b is not None:
                    e_psi = self._weighted_heading([l_a, l_b])
                    conf = self._pair_confidence(l_a, l_b, sp_err, cap=0.96)
                    return e_y, e_psi, conf, (l_a, l_b)
                ref_line = l_a if l_a is not None else l_b
                assert ref_line is not None
                e_psi = math.atan(ref_line.slope)
                conf = self._single_confidence(ref_line, cap=0.72)
                return e_y, e_psi, conf, (l_a, l_b)

            # 2b. Check for 2*W outer pair (center divider tape temporarily occluded)
            if self.track_lanes != 1:
                best_outer = None
                best_outer_err = float('inf')
                for i in range(len(lines)):
                    for j in range(i + 1, len(lines)):
                        d = lines[j].y_mid - lines[i].y_mid
                        err = abs(d - 2.0 * w_nom)
                        if err <= 1.5 * w_tol and err < best_outer_err:
                            best_outer_err = err
                            best_outer = (lines[i], lines[j])

                if best_outer is not None:
                    l_r, l_l = best_outer
                    e_psi = self._weighted_heading([l_r, l_l])
                    if self.active_lane >= 0:
                        e_y = l_r.y_eval + 0.5 * w_nom
                        pair = (l_r, None)
                    else:
                        e_y = l_l.y_eval - 0.5 * w_nom
                        pair = (None, l_l)
                    conf = self._pair_confidence(l_r, l_l, best_outer_err * 0.5, cap=0.80)
                    return e_y, e_psi, conf, pair

        # 3. Single-tape fallback (use strongest tape closest to expected boundary)
        best_line = min(
            lines,
            key=lambda ln: min(
                abs((ln.y_eval + 0.5 * w_nom) - self.expected_ey),
                abs((ln.y_eval - 0.5 * w_nom) - self.expected_ey),
            )
            - 0.01 * ln.n_inliers,
        )
        e_psi = math.atan(best_line.slope)
        if best_line.y_eval > self.expected_ey:
            # Tape lies to the left of expected lane center -> left boundary
            e_y = best_line.y_eval - 0.5 * w_nom
            pair = (None, best_line)
        else:
            # Tape lies to the right of expected lane center -> right boundary
            e_y = best_line.y_eval + 0.5 * w_nom
            pair = (best_line, None)

        conf = self._single_confidence(best_line, cap=0.65)
        return e_y, e_psi, conf, pair

    @staticmethod
    def _weighted_heading(lines: List[TapeLine]) -> float:
        num = sum(ln.slope * float(ln.n_inliers) for ln in lines)
        den = sum(float(ln.n_inliers) for ln in lines)
        slope = num / den if den > 0.0 else 0.0
        return math.atan(slope)

    def _pair_confidence(
        self, l_a: TapeLine, l_b: TapeLine, spacing_err: float, cap: float
    ) -> float:
        cov_a = min(1.0, l_a.n_inliers / float(max(6, self.num_slices // 2)))
        cov_b = min(1.0, l_b.n_inliers / float(max(6, self.num_slices // 2)))
        cov = 0.5 * (cov_a + cov_b)
        sp_score = max(0.0, 1.0 - spacing_err / max(1e-3, self.lane_width_tol_m))
        return float(np.clip(cap * (0.65 * cov + 0.35 * sp_score), 0.1, cap))

    def _single_confidence(self, ln: TapeLine, cap: float) -> float:
        cov = min(1.0, ln.n_inliers / float(max(6, self.num_slices // 2)))
        return float(np.clip(cap * cov, 0.1, cap))

    # ------------------------------------------------------------------
    # Debug Visualization (/perception/debug_image)
    # ------------------------------------------------------------------
    def _metric_to_bev_px(self, x_m: float, y_m: float) -> Tuple[int, int]:
        col = int(round((self._active_bev_y_half_m - y_m) / self.bev_res - 0.5))
        row = int(round((self.bev_x_max_m - x_m) / self.bev_res - 0.5))
        return col, row

    def _render_debug_image(
        self,
        raw_bgr: np.ndarray,
        bev_bgr: np.ndarray,
        tape_mask: np.ndarray,
        lines: List[TapeLine],
        active_pair: Tuple[Optional[TapeLine], Optional[TapeLine]],
        e_y: float,
        e_psi: float,
        confidence: float,
    ) -> np.ndarray:
        raw_vis = raw_bgr.copy()
        if self.roi_poly_raw is not None:
            cv2.polylines(raw_vis, [self.roi_poly_raw], isClosed=True, color=(0, 200, 255), thickness=1)

        bev_vis = bev_bgr.copy()
        # Highlight segmented black-tape mask in cyan
        bev_vis[tape_mask] = (255, 220, 0)

        # Draw robot centerline (Y = 0) in red
        c0_bot, r0_bot = self._metric_to_bev_px(self.bev_x_min_m, 0.0)
        c0_top, r0_top = self._metric_to_bev_px(self.bev_x_max_m, 0.0)
        cv2.line(bev_vis, (c0_bot, r0_bot), (c0_top, r0_top), (40, 40, 230), 1, cv2.LINE_AA)

        # Draw all fitted tape lines (gray for non-active, bright green for active lane bounds)
        active_set = {id(ln) for ln in active_pair if ln is not None}
        for ln in lines:
            p1 = self._metric_to_bev_px(self.bev_x_min_m, ln.slope * self.bev_x_min_m + ln.intercept)
            p2 = self._metric_to_bev_px(self.bev_x_max_m, ln.slope * self.bev_x_max_m + ln.intercept)
            color = (0, 230, 0) if id(ln) in active_set else (150, 150, 150)
            thick = 2 if id(ln) in active_set else 1
            cv2.line(bev_vis, p1, p2, color, thick, cv2.LINE_AA)

        # Draw estimated active lane centerline (yellow) & lateral offset arrow
        if confidence > 0.0:
            slope = math.tan(e_psi)
            intercept = e_y - slope * self.eval_x_m
            p1 = self._metric_to_bev_px(self.bev_x_min_m, slope * self.bev_x_min_m + intercept)
            p2 = self._metric_to_bev_px(self.bev_x_max_m, slope * self.bev_x_max_m + intercept)
            cv2.line(bev_vis, p1, p2, (0, 255, 255), 2, cv2.LINE_AA)

            # Arrow at near BEV row showing lateral error direction
            x_arrow = self.bev_x_min_m + 0.15
            y_arrow = slope * x_arrow + intercept
            pa_start = self._metric_to_bev_px(x_arrow, 0.0)
            pa_end = self._metric_to_bev_px(x_arrow, y_arrow)
            cv2.arrowedLine(bev_vis, pa_start, pa_end, (0, 165, 255), 2, tipLength=0.3)

        # Resize panels to matching height and concatenate side-by-side
        target_h = raw_vis.shape[0]
        if bev_vis.shape[0] != target_h:
            scale = target_h / float(bev_vis.shape[0])
            bev_vis = cv2.resize(bev_vis, (int(round(bev_vis.shape[1] * scale)), target_h))

        combined = np.hstack((raw_vis, bev_vis))

        # HUD banner on raw panel
        lane_str = 'RIGHT (+1)' if self.active_lane >= 0 else 'LEFT (-1)'
        hud_lines = [
            f'Lane: {lane_str} | Tapes: {len(lines)} | {self._fps_ema:.1f} FPS',
            f'e_y: {e_y:+.3f} m ({e_y * 100.0:+.1f} cm)',
            f'e_psi: {e_psi:+.3f} rad ({math.degrees(e_psi):+.1f} deg)',
            f'conf: {confidence:.2f}',
        ]
        cv2.rectangle(combined, (4, 4), (312, 76), (20, 20, 20), -1)
        for idx, text in enumerate(hud_lines):
            cv2.putText(
                combined,
                text,
                (10, 20 + idx * 17),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (235, 245, 255) if idx != 3 else ((80, 255, 80) if confidence > 0.5 else (80, 80, 255)),
                1,
                cv2.LINE_AA,
            )

        cv2.putText(
            combined,
            'BEV (+X up, +Y left)',
            (raw_vis.shape[1] + 8, 18),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (20, 20, 20),
            2,
            cv2.LINE_AA,
        )
        cv2.putText(
            combined,
            'BEV (+X up, +Y left)',
            (raw_vis.shape[1] + 8, 18),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (0, 255, 255),
            1,
            cv2.LINE_AA,
        )
        return combined


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LaneNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
