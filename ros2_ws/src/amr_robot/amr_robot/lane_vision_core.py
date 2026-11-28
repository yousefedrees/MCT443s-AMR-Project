"""Pure-Python OpenCV lane detection core (Subteam B: M5).

No ROS 2 (rclpy) dependencies — can be developed and tested standalone on
recorded images/videos and imported directly by lane_node.py.
"""

from typing import Any, Tuple


def detect_lane(bgr_img: Any, active_lane: int = 1) -> Tuple[float, float, float, Any]:
    """Placeholder lane detector interface.

    Args:
        bgr_img: Input BGR image (OpenCV numpy array).
        active_lane: Target lane to track (+1 = Right lane, -1 = Left lane).

    Returns:
        (e_y, e_psi, confidence, debug_img)
    """
    # TODO(M5): Precomputed remap undistortion (130 deg OV5647), adaptive black-tape
    # thresholding, ROI/BEV, and 1-lane / 2-lane center extraction.
    _ = active_lane
    return 0.0, 0.0, 0.0, bgr_img
