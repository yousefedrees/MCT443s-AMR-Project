#!/usr/bin/env python3
"""Multi-point VL53L0X ToF host-side software calibration, validation, and runtime correction node.

Pipeline:
    ESP32 -> esp32_bridge_node -> /tof/range_raw -> tof_calib_node -> /tof/range -> obstacle_node -> control_node

Modes:
    --mode calibrate : Interactive multi-point calibration fitting Model A (offset-only)
                       and Model B (linear scale + offset) with optional immediate
                       independent validation.
    --mode validate  : Independent reference-distance validation comparing raw vs. calibrated
                       measurements and Model A vs. Model B generalization (optional CSV export).
    --mode apply     : Event-driven runtime correction publishing calibrated sensor_msgs/Range
                       messages on /tof/range without introducing additional temporal filters.

Important Scope Notes:
    - Target sensor is STMicroelectronics VL53L0X (fixed ~25 deg FOV, no SPAD ROI).
    - This performs host-side software distance calibration ONLY. It is distinct from
      STMicroelectronics internal NVM offset and optical crosstalk calibration.
    - Optical crosstalk cannot be calibrated from distance measurements alone.
    - Distance calibration does NOT narrow the fixed ~25 deg FOV or fix adjacent-lane/floor
      reflections.
"""

from __future__ import annotations

import argparse
import csv
import datetime
import math
import os
import sys
import tempfile
import threading
import time
from typing import Any

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Range
import yaml


# ---------------------------------------------------------------------------
# Defaults and engineering bounds
# ---------------------------------------------------------------------------

SENSOR_MODEL = 'VL53L0X'
CALIBRATION_TYPE = 'host_side_software_distance_calibration'

DEFAULT_INPUT_TOPIC = '/tof/range_raw'
DEFAULT_OUTPUT_TOPIC = '/tof/range'

DEFAULT_CALIBRATION_DISTANCES_M = [
    0.05, 0.10, 0.20, 0.30, 0.40, 0.60, 0.80, 1.00, 1.20, 1.50
]
DEFAULT_VALIDATION_DISTANCES_M = [
    0.15, 0.25, 0.50, 0.70, 0.85, 0.90, 1.10, 1.40
]

DEFAULT_SAMPLES = 100
DEFAULT_SETTLING_TIME_S = 1.0
DEFAULT_TIMEOUT_S = 15.0
DEFAULT_MIN_OPERATING_RANGE_M = 0.03
DEFAULT_MAX_OPERATING_RANGE_M = 1.50
DEFAULT_MAX_INVALID_PCT = 20.0
DEFAULT_MAX_STD_M = 0.05
DEFAULT_EXTRAPOLATION_POLICY = 'boundary_offset'
VALID_EXTRAPOLATION_POLICIES = ('boundary_offset', 'invalidate', 'passthrough')

# Physical sanity bounds for VL53L0X host-side distance correction
MIN_REASONABLE_SCALE = 0.80
MAX_REASONABLE_SCALE = 1.25
MAX_REASONABLE_ABS_OFFSET_M = 0.25

# Independent-validation parsimony criteria for preferring Model B (linear) over Model A (offset-only)
MIN_LINEAR_REL_RMSE_IMPROVEMENT = 0.10   # >= 10% relative validation RMSE reduction
MIN_LINEAR_ABS_RMSE_IMPROVEMENT_M = 0.002  # >= 2.0 mm absolute validation RMSE reduction
MAX_LINEAR_MAE_REGRESSION_M = 0.0005     # <= 0.5 mm MAE tolerance

INDEPENDENCE_TOLERANCE_M = 0.001         # 1 mm tolerance when checking independent validation points

STATUS_PENDING = 'PENDING_PHYSICAL_HARDWARE'
STATUS_PENDING_VALIDATION = 'CALIBRATED_PENDING_VALIDATION'
STATUS_CALIBRATED = 'CALIBRATED'

YAML_HEADER_COMMENT = """\
# Host-Side Software Multi-Point Distance Calibration Configuration — VL53L0X 1D ToF Sensor
#
# IMPORTANT DISTINCTIONS & HARDWARE NOTES:
# 1. Sensor Model: STMicroelectronics VL53L0X (NOT VL53L1X).
#    - Fixed ~25 deg (~0.436 rad) full-cone FOV; programmable SPAD ROI is NOT supported.
#    - Distance calibration does NOT fix field-of-view limitations (adjacent-lane or floor hits).
# 2. Scope of Calibration:
#    - Host-side software distance correction only (distinct from manufacturer internal NVM
#      offset and optical crosstalk calibration). Optical crosstalk is NOT calibrated here.
# 3. Synthetic calibration runs must use temporary YAML files and never overwrite real hardware config.
"""


# ---------------------------------------------------------------------------
# Utility helpers
# ---------------------------------------------------------------------------

def _stamp_ns(msg: Range) -> int:
    return int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)


def _stamp_sec(msg: Range) -> float:
    return float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9


def _utc_now_iso() -> str:
    return datetime.datetime.now(datetime.timezone.utc).isoformat()


def normalize_topic(topic: str) -> str:
    cleaned = topic.strip()
    if not cleaned:
        raise ValueError('Topic name must not be empty.')
    while '//' in cleaned:
        cleaned = cleaned.replace('//', '/')
    if not cleaned.startswith('/'):
        cleaned = '/' + cleaned
    if len(cleaned) > 1 and cleaned.endswith('/'):
        cleaned = cleaned.rstrip('/')
    return cleaned


def validate_topic_pair(input_topic: str, output_topic: str) -> tuple[str, str]:
    in_norm = normalize_topic(input_topic)
    out_norm = normalize_topic(output_topic)
    if in_norm == out_norm:
        raise ValueError(
            f'Topic feedback loop prevented: input_topic ({in_norm}) and '
            f'output_topic ({out_norm}) must be distinct.'
        )
    return in_norm, out_norm


def resolve_yaml_path(yaml_arg: str, for_write: bool, provenance: str = 'PHYSICAL_HARDWARE') -> str:
    if not yaml_arg or not yaml_arg.strip():
        raise ValueError(
            'An explicit --yaml PATH is required to avoid accidentally reading or '
            'modifying an installed package copy.'
        )
    expanded = os.path.abspath(os.path.expanduser(yaml_arg.strip()))
    real = os.path.realpath(expanded)
    norm_real = real.replace('\\', '/')

    if for_write:
        if '/install/' in norm_real and '/share/amr_robot/' in norm_real:
            raise ValueError(
                f'Refusing to modify installed package copy: {expanded}. '
                'Pass the source workspace path (e.g., ros2_ws/src/amr_robot/config/tof_calib.yaml).'
            )
        if provenance == 'SYNTHETIC_TEST':
            if (
                norm_real.endswith('/amr_robot/config/tof_calib.yaml')
                or '/src/amr_robot/config/' in norm_real
            ):
                raise ValueError(
                    f'Refusing to write SYNTHETIC_TEST calibration into hardware config path: {expanded}. '
                    'Use a temporary YAML file for synthetic tests.'
                )
    return expanded


def load_yaml_file(path: str, must_exist: bool = False) -> dict[str, Any]:
    if not os.path.exists(path):
        if must_exist:
            raise FileNotFoundError(f'Calibration YAML file not found: {path}')
        return {}
    with open(path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)
    if data is None:
        if must_exist:
            raise ValueError(f'Calibration YAML file is empty: {path}')
        return {}
    if not isinstance(data, dict):
        raise ValueError(f'Calibration YAML root must be a mapping, got {type(data).__name__}: {path}')
    return data


def atomic_write_yaml(path: str, data: dict[str, Any]) -> None:
    parent = os.path.dirname(os.path.abspath(path))
    if parent:
        os.makedirs(parent, exist_ok=True)
    tmp_path = None
    try:
        with tempfile.NamedTemporaryFile(
            mode='w',
            encoding='utf-8',
            dir=parent,
            prefix='.tof_calib_tmp_',
            suffix='.yaml',
            delete=False,
        ) as tmp:
            tmp_path = tmp.name
            tmp.write(YAML_HEADER_COMMENT)
            tmp.write('\n')
            yaml.safe_dump(data, tmp, sort_keys=False)
            tmp.flush()
            os.fsync(tmp.fileno())
        os.replace(tmp_path, path)
        tmp_path = None
    finally:
        if tmp_path is not None and os.path.exists(tmp_path):
            try:
                os.remove(tmp_path)
            except OSError:
                pass


def is_valid_raw_range(msg: Range) -> tuple[bool, str]:
    """Validate a raw sensor_msgs/Range sample consistently with REP-117 and obstacle_node."""
    r = float(msg.range)
    min_r = float(msg.min_range)
    max_r = float(msg.max_range)
    if math.isnan(r):
        return False, 'nan'
    if math.isinf(r):
        return False, '+inf' if r > 0.0 else '-inf'
    if not (math.isfinite(min_r) and math.isfinite(max_r) and 0.0 <= min_r < max_r):
        return False, 'invalid_sensor_bounds'
    if r <= 0.0:
        return False, 'non_positive'
    if r < min_r:
        return False, 'below_min_range'
    if r > max_r:
        return False, 'above_max_range'
    return True, 'ok'


def validate_reference_distances(
    distances: list[float],
    min_range_m: float,
    max_range_m: float,
    min_count: int = 2,
    label: str = 'calibration',
) -> list[float]:
    if not (math.isfinite(min_range_m) and math.isfinite(max_range_m) and 0.0 < min_range_m < max_range_m):
        raise ValueError(
            f'Invalid operating range bounds: min_range_m={min_range_m}, max_range_m={max_range_m}'
        )
    if len(distances) < min_count:
        raise ValueError(f'At least {min_count} {label} reference distance(s) required, got {len(distances)}.')

    cleaned: list[float] = []
    for d in distances:
        val = float(d)
        if not math.isfinite(val) or val <= 0.0:
            raise ValueError(f'Invalid {label} reference distance (must be finite and > 0): {d}')
        if val < min_range_m or val > max_range_m:
            raise ValueError(
                f'Reference distance {val:.4f} m is outside the configured operating range '
                f'[{min_range_m:.4f}, {max_range_m:.4f}] m. Do not assume maximum advertised '
                'sensor range is achievable under all conditions.'
            )
        for prev in cleaned:
            if abs(val - prev) < 1e-4:
                raise ValueError(f'Duplicate {label} reference distance detected: {val:.4f} m')
        cleaned.append(val)
    return cleaned


def verify_validation_independence(
    validation_distances: list[float],
    calibration_distances: list[float],
) -> None:
    overlaps = []
    for vd in validation_distances:
        for cd in calibration_distances:
            if abs(vd - cd) <= INDEPENDENCE_TOLERANCE_M:
                overlaps.append(vd)
                break
    if overlaps:
        overlap_str = ', '.join(f'{d:.3f} m' for d in overlaps)
        raise ValueError(
            f'Validation distances must be independent from calibration distances; '
            f'overlapping distance(s): {overlap_str}.'
        )


# ---------------------------------------------------------------------------
# Calibration modeling, sanity checks, and evaluation
# ---------------------------------------------------------------------------

def validate_model_coefficients(
    model_name: str,
    scale: float,
    offset_m: float,
    cal_min_m: float | None = None,
    cal_max_m: float | None = None,
) -> tuple[bool, str]:
    if model_name not in ('offset_only', 'linear'):
        return False, f'Unsupported model name: {model_name}'
    if not (math.isfinite(scale) and math.isfinite(offset_m)):
        return False, f'Non-finite coefficients: scale={scale}, offset_m={offset_m}'
    if scale <= 0.0:
        return False, f'Non-monotonic scale coefficient (scale={scale:.6f} <= 0).'
    if model_name == 'offset_only' and abs(scale - 1.0) > 1e-9:
        return False, f'offset_only model must have scale=1.0, got {scale:.6f}'
    if not (MIN_REASONABLE_SCALE <= scale <= MAX_REASONABLE_SCALE):
        return False, (
            f'Physically unreasonable scale coefficient: {scale:.6f} '
            f'(allowed [{MIN_REASONABLE_SCALE:.2f}, {MAX_REASONABLE_SCALE:.2f}]).'
        )
    if abs(offset_m) > MAX_REASONABLE_ABS_OFFSET_M:
        return False, (
            f'Physically unreasonable offset: {offset_m:+.4f} m '
            f'(allowed +/-{MAX_REASONABLE_ABS_OFFSET_M:.2f} m).'
        )
    if cal_min_m is not None and cal_max_m is not None:
        if not (math.isfinite(cal_min_m) and math.isfinite(cal_max_m) and 0.0 < cal_min_m < cal_max_m):
            return False, f'Invalid validated range [{cal_min_m}, {cal_max_m}] m.'
        y_min = scale * cal_min_m + offset_m
        y_max = scale * cal_max_m + offset_m
        if y_min <= 0.0:
            return False, (
                f'Model produces non-positive range ({y_min:.4f} m) at lower bound {cal_min_m:.4f} m.'
            )
        if y_max <= y_min:
            return False, 'Model is not strictly monotonically increasing across validated range.'
    return True, 'ok'


def apply_model_scalar(
    raw_m: float,
    scale: float,
    offset_m: float,
    cal_min_m: float,
    cal_max_m: float,
    policy: str = DEFAULT_EXTRAPOLATION_POLICY,
) -> tuple[float, bool]:
    """Apply calibration model to a valid finite raw range with explicit out-of-range handling."""
    if cal_min_m <= raw_m <= cal_max_m:
        return float(scale * raw_m + offset_m), False

    if policy == 'boundary_offset':
        if raw_m < cal_min_m:
            boundary_offset = (scale * cal_min_m + offset_m) - cal_min_m
            return float(raw_m + boundary_offset), True
        boundary_offset = (scale * cal_max_m + offset_m) - cal_max_m
        return float(raw_m + boundary_offset), True
    if policy == 'invalidate':
        return (float('-inf') if raw_m < cal_min_m else float('inf')), True
    if policy == 'passthrough':
        return float(raw_m), True
    raise ValueError(f'Unknown extrapolation policy: {policy}')


def fit_calibration_models(point_results: list[dict[str, Any]]) -> dict[str, dict[str, Any]]:
    """Fit Model A (offset-only) and Model B (linear scale + offset) via least squares."""
    if len(point_results) < 2:
        raise ValueError('Multi-point calibration requires at least 2 distinct reference distances.')

    means = np.array([p['mean_m'] for p in point_results], dtype=float)
    refs = np.array([p['reference_m'] for p in point_results], dtype=float)
    cal_min_m = float(np.min(refs))
    cal_max_m = float(np.max(refs))

    # Model A: d_corrected = d_raw + b  (least-squares optimal offset)
    offset_a = float(np.mean(refs - means))
    scale_a = 1.0
    valid_a, reason_a = validate_model_coefficients('offset_only', scale_a, offset_a, cal_min_m, cal_max_m)

    # Model B: d_corrected = a * d_raw + b  (OLS on per-distance means avoids EIV attenuation)
    x_bar = float(np.mean(means))
    y_bar = float(np.mean(refs))
    denom = float(np.sum((means - x_bar) ** 2))
    if denom <= 1e-12:
        scale_b = float('nan')
        offset_b = float('nan')
        valid_b = False
        reason_b = 'Degenerate calibration data: raw mean distances have near-zero variance.'
    else:
        scale_b = float(np.sum((means - x_bar) * (refs - y_bar)) / denom)
        offset_b = float(y_bar - scale_b * x_bar)
        valid_b, reason_b = validate_model_coefficients('linear', scale_b, offset_b, cal_min_m, cal_max_m)

    return {
        'offset_only': {
            'model': 'offset_only',
            'scale': round(scale_a, 8),
            'offset_m': round(offset_a, 8),
            'valid': valid_a,
            'validation_reason': reason_a,
        },
        'linear': {
            'model': 'linear',
            'scale': round(scale_b, 8) if math.isfinite(scale_b) else None,
            'offset_m': round(offset_b, 8) if math.isfinite(offset_b) else None,
            'valid': valid_b,
            'validation_reason': reason_b,
        },
        'validated_range_m': {
            'min_m': round(cal_min_m, 6),
            'max_m': round(cal_max_m, 6),
        },
    }


def compute_error_metrics(samples: np.ndarray, ref_m: float) -> dict[str, float]:
    errs = samples - ref_m
    abs_errs = np.abs(errs)
    std_val = float(np.std(samples, ddof=1)) if len(samples) >= 2 else 0.0
    return {
        'mean_m': round(float(np.mean(samples)), 6),
        'median_m': round(float(np.median(samples)), 6),
        'std_m': round(std_val, 6),
        'bias_m': round(float(np.mean(errs)), 6),
        'mae_m': round(float(np.mean(abs_errs)), 6),
        'rmse_m': round(float(np.sqrt(np.mean(errs ** 2))), 6),
        'max_abs_err_m': round(float(np.max(abs_errs)), 6),
    }


def evaluate_model_on_points(
    point_results: list[dict[str, Any]],
    scale: float,
    offset_m: float,
    cal_min_m: float | None = None,
    cal_max_m: float | None = None,
    extrapolation_policy: str = DEFAULT_EXTRAPOLATION_POLICY,
) -> dict[str, Any]:
    """Evaluate raw or calibrated predictions on all individual samples across collected points."""
    all_errs: list[np.ndarray] = []
    per_distance: list[dict[str, Any]] = []
    total_valid = 0
    total_invalid = 0
    extrapolated_count = 0

    for pt in point_results:
        ref_m = float(pt['reference_m'])
        raw_arr = np.asarray(pt['raw_valid_samples'], dtype=float)
        if cal_min_m is not None and cal_max_m is not None:
            preds_list = []
            for r in raw_arr:
                val, extrap = apply_model_scalar(
                    float(r), scale, offset_m, cal_min_m, cal_max_m, extrapolation_policy
                )
                if extrap:
                    extrapolated_count += 1
                preds_list.append(val)
            pred_arr = np.asarray(preds_list, dtype=float)
        else:
            pred_arr = scale * raw_arr + offset_m

        finite_mask = np.isfinite(pred_arr)
        valid_preds = pred_arr[finite_mask]
        if len(valid_preds) == 0:
            raise ValueError(f'All predicted samples became non-finite at reference distance {ref_m:.3f} m.')

        metrics = compute_error_metrics(valid_preds, ref_m)
        all_errs.append(valid_preds - ref_m)
        total_valid += int(pt['valid_samples'])
        total_invalid += int(pt['invalid_samples'])

        per_distance.append({
            'reference_m': round(ref_m, 6),
            **metrics,
            'valid_samples': int(pt['valid_samples']),
            'invalid_samples': int(pt['invalid_samples']),
            'invalid_pct': round(float(pt['invalid_pct']), 3),
            'publish_rate_hz': round(float(pt['publish_rate_hz']), 3),
        })

    concat_errs = np.concatenate(all_errs)
    abs_errs = np.abs(concat_errs)
    total_rx = total_valid + total_invalid
    overall_invalid_pct = (100.0 * total_invalid / total_rx) if total_rx > 0 else 0.0
    std_err = float(np.std(concat_errs, ddof=1)) if len(concat_errs) >= 2 else 0.0

    return {
        'mae_m': round(float(np.mean(abs_errs)), 6),
        'rmse_m': round(float(np.sqrt(np.mean(concat_errs ** 2))), 6),
        'bias_m': round(float(np.mean(concat_errs)), 6),
        'max_abs_err_m': round(float(np.max(abs_errs)), 6),
        'std_m': round(std_err, 6),
        'total_valid_samples': total_valid,
        'total_invalid_samples': total_invalid,
        'invalid_pct': round(overall_invalid_pct, 3),
        'extrapolated_samples': extrapolated_count,
        'per_distance': per_distance,
    }


def compute_improvement_pct(raw_val: float, cal_val: float) -> float | None:
    if raw_val <= 1e-12:
        return 0.0 if cal_val <= 1e-12 else None
    return round(((raw_val - cal_val) / raw_val) * 100.0, 2)


def select_model_from_validation(
    offset_candidate: dict[str, Any],
    linear_candidate: dict[str, Any],
    offset_val_stats: dict[str, Any] | None,
    linear_val_stats: dict[str, Any] | None,
) -> tuple[str, str]:
    """Prefer Model A (offset-only) unless Model B (linear) shows meaningful validation improvement."""
    offset_ok = bool(offset_candidate.get('valid', False)) and offset_val_stats is not None
    linear_ok = bool(linear_candidate.get('valid', False)) and linear_val_stats is not None

    if not offset_ok and not linear_ok:
        raise RuntimeError(
            'Both calibration models failed physical sanity or validation checks. '
            f'offset_only: {offset_candidate.get("validation_reason")}; '
            f'linear: {linear_candidate.get("validation_reason")}'
        )
    if not linear_ok:
        return (
            'offset_only',
            f'Selected offset_only (linear model rejected: {linear_candidate.get("validation_reason")}).',
        )
    if not offset_ok:
        return (
            'linear',
            f'Selected linear (offset_only rejected: {offset_candidate.get("validation_reason")}).',
        )

    rmse_a = float(offset_val_stats['rmse_m'])
    rmse_b = float(linear_val_stats['rmse_m'])
    mae_a = float(offset_val_stats['mae_m'])
    mae_b = float(linear_val_stats['mae_m'])

    abs_gain = rmse_a - rmse_b
    rel_gain = (abs_gain / rmse_a) if rmse_a > 1e-9 else 0.0
    mae_ok = mae_b <= (mae_a + MAX_LINEAR_MAE_REGRESSION_M)

    if (
        abs_gain >= MIN_LINEAR_ABS_RMSE_IMPROVEMENT_M
        and rel_gain >= MIN_LINEAR_REL_RMSE_IMPROVEMENT
        and mae_ok
    ):
        return (
            'linear',
            f'Selected linear model: independent validation RMSE improved from '
            f'{rmse_a * 1000.0:.2f} mm to {rmse_b * 1000.0:.2f} mm '
            f'({rel_gain * 100.0:.1f}% / {abs_gain * 1000.0:.2f} mm reduction, '
            f'exceeding >=10% and >=2.0 mm thresholds).',
        )

    return (
        'offset_only',
        f'Selected simpler offset_only model: linear model validation RMSE '
        f'({rmse_b * 1000.0:.2f} mm vs {rmse_a * 1000.0:.2f} mm; '
        f'{rel_gain * 100.0:+.1f}% / {abs_gain * 1000.0:+.2f} mm) did not meet '
        f'meaningful improvement threshold (>=10% and >=2.0 mm without MAE regression).',
    )


# ---------------------------------------------------------------------------
# ROS 2 Nodes
# ---------------------------------------------------------------------------

class ToFRangeCollector(Node):
    """Subscribes to raw ToF Range messages for calibration and validation data collection."""

    def __init__(self, input_topic: str, node_name: str = 'tof_calib_collector') -> None:
        super().__init__(node_name)
        self.input_topic = normalize_topic(input_topic)
        self.lock = threading.Lock()
        self.collecting = False
        self.valid_samples: list[float] = []
        self.invalid_reasons: dict[str, int] = {}
        self.invalid_count: int = 0
        self.stale_dup_count: int = 0
        self.hdr_timestamps_s: list[float] = []
        self.mono_timestamps_s: list[float] = []
        self._last_hdr_ns: int | None = None
        self.observed_frame_ids: set[str] = set()
        self.observed_min_ranges: list[float] = []
        self.observed_max_ranges: list[float] = []

        self.create_subscription(Range, self.input_topic, self._cb, qos_profile_sensor_data)

    def reset_collection(self) -> None:
        with self.lock:
            self.valid_samples.clear()
            self.invalid_reasons.clear()
            self.invalid_count = 0
            self.stale_dup_count = 0
            self.hdr_timestamps_s.clear()
            self.mono_timestamps_s.clear()
            self._last_hdr_ns = None
            self.observed_frame_ids.clear()
            self.observed_min_ranges.clear()
            self.observed_max_ranges.clear()

    def _cb(self, msg: Range) -> None:
        now_mono = time.monotonic()
        with self.lock:
            if not self.collecting:
                return

            hdr_ns = _stamp_ns(msg)
            if hdr_ns > 0:
                if self._last_hdr_ns is not None and hdr_ns <= self._last_hdr_ns:
                    self.stale_dup_count += 1
                    self.invalid_count += 1
                    self.invalid_reasons['stale_duplicate_stamp'] = (
                        self.invalid_reasons.get('stale_duplicate_stamp', 0) + 1
                    )
                    return
                self._last_hdr_ns = hdr_ns
                self.hdr_timestamps_s.append(_stamp_sec(msg))
            self.mono_timestamps_s.append(now_mono)

            if msg.header.frame_id:
                self.observed_frame_ids.add(msg.header.frame_id)
            if math.isfinite(msg.min_range):
                self.observed_min_ranges.append(float(msg.min_range))
            if math.isfinite(msg.max_range):
                self.observed_max_ranges.append(float(msg.max_range))

            ok, reason = is_valid_raw_range(msg)
            if ok:
                self.valid_samples.append(float(msg.range))
            else:
                self.invalid_count += 1
                self.invalid_reasons[reason] = self.invalid_reasons.get(reason, 0) + 1


class ToFCalibApplyNode(Node):
    """Runtime node applying saved host-side VL53L0X software distance calibration.

    Strictly event-driven (1-to-1 per raw message), introduces NO temporal filtering,
    NEVER fabricates valid clear-space readings from invalid/infinite inputs, and
    NEVER publishes motor commands.
    """

    def __init__(
        self,
        yaml_path: str,
        input_topic_override: str | None = None,
        output_topic_override: str | None = None,
        extrapolation_policy_override: str | None = None,
        allow_unvalidated: bool = False,
    ) -> None:
        super().__init__('tof_calib_node')
        cfg = self._load_and_validate_config(
            yaml_path=yaml_path,
            input_topic_override=input_topic_override,
            output_topic_override=output_topic_override,
            extrapolation_policy_override=extrapolation_policy_override,
            allow_unvalidated=allow_unvalidated,
        )

        self.yaml_path = yaml_path
        self.input_topic = cfg['input_topic']
        self.output_topic = cfg['output_topic']
        self.selected_model = cfg['selected_model']
        self.scale = cfg['scale']
        self.offset_m = cfg['offset_m']
        self.cal_min_m = cfg['cal_min_m']
        self.cal_max_m = cfg['cal_max_m']
        self.extrapolation_policy = cfg['extrapolation_policy']
        self._last_stamp_ns: int | None = None
        self._warned_zero_stamp = False
        self._warned_radiation_type = False
        self._last_extrap_warn_mono = 0.0
        self._last_stale_warn_mono = 0.0
        self._last_bounds_warn_mono = 0.0

        # Brief DDS graph discovery before checking for conflicting publishers on output_topic
        discovery_deadline = time.monotonic() + 0.20
        while rclpy.ok() and time.monotonic() < discovery_deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

        existing_pubs = self.count_publishers(self.output_topic)
        if existing_pubs > 0:
            raise RuntimeError(
                f'Duplicate calibration / topic conflict prevented: {existing_pubs} publisher(s) '
                f'already active on {self.output_topic}. Ensure esp32_bridge_node publishes to '
                f'{self.input_topic} and no second tof_calib_node is running.'
            )

        if self.input_topic == '/tof/range':
            self.get_logger().warning(
                'Input topic is /tof/range, which is normally the calibrated topic. '
                'Verify you are not double-calibrating the ToF stream.'
            )

        self.pub = self.create_publisher(Range, self.output_topic, qos_profile_sensor_data)
        self.sub = self.create_subscription(
            Range, self.input_topic, self._range_cb, qos_profile_sensor_data
        )

        self.get_logger().info(
            f'ToF calibration apply active [{SENSOR_MODEL}]: '
            f'{self.input_topic} -> {self.output_topic} | '
            f'model={self.selected_model}, scale={self.scale:.6f}, '
            f'offset_m={self.offset_m:+.6f}, validated_range=[{self.cal_min_m:.3f}, {self.cal_max_m:.3f}] m, '
            f'extrapolation_policy={self.extrapolation_policy}'
        )

    def _load_and_validate_config(
        self,
        yaml_path: str,
        input_topic_override: str | None,
        output_topic_override: str | None,
        extrapolation_policy_override: str | None,
        allow_unvalidated: bool,
    ) -> dict[str, Any]:
        doc = load_yaml_file(yaml_path, must_exist=True)
        status = str(doc.get('status', '')).strip()
        if status == STATUS_PENDING or not status:
            raise ValueError(
                f'Cannot run apply mode: calibration status in {yaml_path} is '
                f'"{status or "MISSING"}". Perform physical hardware calibration and validation first.'
            )
        if status == STATUS_PENDING_VALIDATION:
            if not allow_unvalidated:
                raise ValueError(
                    f'Cannot run apply mode: calibration in {yaml_path} has status '
                    f'"{STATUS_PENDING_VALIDATION}" (independent validation not yet completed). '
                    'Run --mode validate first (or pass --allow-unvalidated explicitly).'
                )
            self.get_logger().warning(
                'Running apply mode with unvalidated calibration (--allow-unvalidated). '
                'Run --mode validate on independent distances as soon as possible.'
            )
        elif status != STATUS_CALIBRATED:
            raise ValueError(
                f'Unrecognized calibration status "{status}" in {yaml_path}. '
                f'Expected "{STATUS_CALIBRATED}".'
            )

        section = doc.get('tof_calibration')
        if not isinstance(section, dict):
            raise ValueError(f'Missing "tof_calibration" mapping in {yaml_path}.')

        sensor_model = str(section.get('sensor_model', '')).strip()
        if sensor_model != SENSOR_MODEL:
            raise ValueError(
                f'Unsupported sensor_model "{sensor_model}" in {yaml_path}; expected "{SENSOR_MODEL}".'
            )

        selected_model = section.get('selected_model')
        if selected_model not in ('offset_only', 'linear'):
            raise ValueError(
                f'Invalid or unset selected_model ({selected_model!r}) in {yaml_path}.'
            )

        scale_raw = section.get('scale')
        offset_raw = section.get('offset_m')
        if scale_raw is None or offset_raw is None:
            raise ValueError(
                f'Missing calibration coefficients (scale={scale_raw!r}, offset_m={offset_raw!r}) in {yaml_path}.'
            )
        scale = float(scale_raw)
        offset_m = float(offset_raw)

        val_range = section.get('validated_range_m')
        if not isinstance(val_range, dict) or val_range.get('min_m') is None or val_range.get('max_m') is None:
            raise ValueError(f'Missing validated_range_m.min_m/max_m in {yaml_path}.')
        cal_min_m = float(val_range['min_m'])
        cal_max_m = float(val_range['max_m'])

        ok, reason = validate_model_coefficients(selected_model, scale, offset_m, cal_min_m, cal_max_m)
        if not ok:
            raise ValueError(f'Invalid calibration model in {yaml_path}: {reason}')

        policy = (
            extrapolation_policy_override
            if extrapolation_policy_override is not None
            else str(section.get('extrapolation_policy', DEFAULT_EXTRAPOLATION_POLICY))
        )
        if policy not in VALID_EXTRAPOLATION_POLICIES:
            raise ValueError(
                f'Invalid extrapolation_policy "{policy}" in {yaml_path}; '
                f'expected one of {VALID_EXTRAPOLATION_POLICIES}.'
            )

        topics_cfg = section.get('topics') if isinstance(section.get('topics'), dict) else {}
        in_topic = input_topic_override or topics_cfg.get('input_topic') or DEFAULT_INPUT_TOPIC
        out_topic = output_topic_override or topics_cfg.get('output_topic') or DEFAULT_OUTPUT_TOPIC
        in_topic, out_topic = validate_topic_pair(str(in_topic), str(out_topic))

        return {
            'input_topic': in_topic,
            'output_topic': out_topic,
            'selected_model': selected_model,
            'scale': scale,
            'offset_m': offset_m,
            'cal_min_m': cal_min_m,
            'cal_max_m': cal_max_m,
            'extrapolation_policy': policy,
        }

    def _range_cb(self, msg: Range) -> None:
        now_mono = time.monotonic()

        # Guard against stale or duplicate non-zero header timestamps (never republish stale data)
        stamp_ns = _stamp_ns(msg)
        if stamp_ns > 0:
            if self._last_stamp_ns is not None and stamp_ns <= self._last_stamp_ns:
                if now_mono - self._last_stale_warn_mono >= 2.0:
                    self._last_stale_warn_mono = now_mono
                    self.get_logger().warning(
                        f'Dropping stale/non-monotonic timestamp on {self.input_topic} '
                        f'(stamp_ns={stamp_ns} <= last={self._last_stamp_ns}).'
                    )
                return
            self._last_stamp_ns = stamp_ns
        elif not self._warned_zero_stamp:
            self._warned_zero_stamp = True
            self.get_logger().warning(
                f'Incoming messages on {self.input_topic} have zero header.stamp; '
                'ESP32 bridge should stamp messages with ROS time for freshness validation.'
            )

        if msg.radiation_type != Range.INFRARED and not self._warned_radiation_type:
            self._warned_radiation_type = True
            self.get_logger().warning(
                f'Expected radiation_type=INFRARED ({Range.INFRARED}) for VL53L0X, '
                f'got {msg.radiation_type}. Preserving incoming metadata.'
            )

        out = Range()
        out.header = msg.header
        out.radiation_type = msg.radiation_type
        out.field_of_view = msg.field_of_view
        out.min_range = msg.min_range
        out.max_range = msg.max_range

        r = float(msg.range)
        min_r = float(msg.min_range)
        max_r = float(msg.max_range)

        # Preserve REP-117 semantics for invalid/infinite/out-of-range measurements.
        # NEVER fabricate a valid clear-space reading from an invalid or missing measurement.
        if math.isnan(r):
            out.range = float('nan')
        elif math.isinf(r):
            out.range = r
        elif not (math.isfinite(min_r) and math.isfinite(max_r) and 0.0 <= min_r < max_r):
            out.range = float('nan')
            if now_mono - self._last_bounds_warn_mono >= 2.0:
                self._last_bounds_warn_mono = now_mono
                self.get_logger().warning(
                    f'Invalid sensor min_range/max_range ({min_r}, {max_r}) on {self.input_topic}; '
                    'publishing NaN.'
                )
        elif r <= 0.0:
            out.range = float('nan')
        elif r < min_r:
            out.range = float('-inf')
        elif r > max_r:
            out.range = float('inf')
        else:
            corr, extrapolated = apply_model_scalar(
                raw_m=r,
                scale=self.scale,
                offset_m=self.offset_m,
                cal_min_m=self.cal_min_m,
                cal_max_m=self.cal_max_m,
                policy=self.extrapolation_policy,
            )
            if extrapolated and (now_mono - self._last_extrap_warn_mono >= 5.0):
                self._last_extrap_warn_mono = now_mono
                self.get_logger().warning(
                    f'Raw range {r:.3f} m is outside validated calibration range '
                    f'[{self.cal_min_m:.3f}, {self.cal_max_m:.3f}] m; '
                    f'applied extrapolation_policy="{self.extrapolation_policy}".'
                )
            if math.isnan(corr) or math.isinf(corr):
                out.range = corr
            elif corr <= 0.0 or corr < min_r:
                out.range = float('-inf')
            elif corr > max_r:
                out.range = float('inf')
            else:
                out.range = float(corr)

        self.pub.publish(out)


# ---------------------------------------------------------------------------
# Interactive data collection helper
# ---------------------------------------------------------------------------

def collect_point_interactive(
    node: ToFRangeCollector,
    point_index: int,
    total_points: int,
    ref_dist_m: float,
    required_samples: int,
    settling_time_s: float,
    timeout_s: float,
    max_invalid_pct: float,
    max_std_m: float,
    phase_label: str,
) -> dict[str, Any]:
    print(f'\n[{phase_label} {point_index}/{total_points}] Required physical target distance: '
          f'{ref_dist_m:.3f} m ({ref_dist_m * 1000.0:.1f} mm)', flush=True)
    print('  Position a flat matte reference target perpendicular to the VL53L0X optical axis.', flush=True)
    print('  Ensure the fixed ~25 deg cone is clear of side walls, hands, and floor reflections.', flush=True)
    try:
        input(f'  Press Enter when target is positioned at {ref_dist_m:.3f} m to begin collection... ')
    except EOFError as exc:
        raise RuntimeError(
            f'Input stream closed before confirming point {point_index}/{total_points} ({ref_dist_m:.3f} m).'
        ) from exc

    # Settling period: spin while discarding any buffered/transient readings
    node.reset_collection()
    if settling_time_s > 0.0:
        print(f'  Settling for {settling_time_s:.2f} s (discarding transient readings)...', flush=True)
        settle_end = time.monotonic() + settling_time_s
        while rclpy.ok() and time.monotonic() < settle_end:
            rclpy.spin_once(node, timeout_sec=min(0.02, max(0.001, settle_end - time.monotonic())))

    # Collect fresh measurements
    print(f'  Collecting {required_samples} valid samples from {node.input_topic} '
          f'(timeout = {timeout_s:.1f} s)...', flush=True)
    node.reset_collection()
    with node.lock:
        node.collecting = True

    start_mono = time.monotonic()
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.02)
        with node.lock:
            n_valid = len(node.valid_samples)
        if n_valid >= required_samples:
            break
        if (time.monotonic() - start_mono) >= timeout_s:
            break

    elapsed_s = time.monotonic() - start_mono
    with node.lock:
        node.collecting = False
        valid_all = list(node.valid_samples)
        invalid_count = node.invalid_count
        invalid_reasons = dict(node.invalid_reasons)
        hdr_ts = list(node.hdr_timestamps_s)
        mono_ts = list(node.mono_timestamps_s)
        frame_ids = sorted(node.observed_frame_ids)

    valid_count = len(valid_all)
    total_rx = valid_count + invalid_count

    if total_rx == 0:
        raise RuntimeError(
            f'Collection timeout ({timeout_s:.1f} s) at {ref_dist_m:.3f} m: '
            f'no messages received on {node.input_topic}.'
        )
    if valid_count < required_samples:
        raise RuntimeError(
            f'Insufficient valid measurements at {ref_dist_m:.3f} m: collected '
            f'{valid_count}/{required_samples} valid samples ({invalid_count} invalid, '
            f'reasons={invalid_reasons}) before {timeout_s:.1f} s timeout. '
            'Target may be outside experimentally achievable VL53L0X range or misaligned.'
        )

    used_samples = np.asarray(valid_all[:required_samples], dtype=float)
    invalid_pct = (100.0 * invalid_count / total_rx) if total_rx > 0 else 0.0

    # Actual publishing frequency from header timestamps (fallback to monotonic arrival times)
    publish_rate_hz = 0.0
    if len(hdr_ts) >= 2 and (hdr_ts[-1] - hdr_ts[0]) > 1e-6:
        publish_rate_hz = (len(hdr_ts) - 1) / (hdr_ts[-1] - hdr_ts[0])
    elif len(mono_ts) >= 2 and (mono_ts[-1] - mono_ts[0]) > 1e-6:
        publish_rate_hz = (len(mono_ts) - 1) / (mono_ts[-1] - mono_ts[0])

    metrics = compute_error_metrics(used_samples, ref_dist_m)

    # Display per-point measurements before quality enforcement so operator sees exact numbers
    print(
        f'  Results @ {ref_dist_m:.3f} m: '
        f'mean={metrics["mean_m"]:.4f} m, median={metrics["median_m"]:.4f} m, '
        f'std={metrics["std_m"] * 1000.0:.2f} mm, bias={metrics["bias_m"] * 1000.0:+.2f} mm, '
        f'MAE={metrics["mae_m"] * 1000.0:.2f} mm, RMSE={metrics["rmse_m"] * 1000.0:.2f} mm, '
        f'max_err={metrics["max_abs_err_m"] * 1000.0:.2f} mm | '
        f'valid={required_samples}, invalid={invalid_count} ({invalid_pct:.1f}%), '
        f'rate={publish_rate_hz:.1f} Hz'
    )

    # Quality gates: do NOT silently accept noisy or high-invalid measurements
    if invalid_pct > max_invalid_pct:
        raise RuntimeError(
            f'Measurement quality check failed at {ref_dist_m:.3f} m: '
            f'invalid rate {invalid_pct:.1f}% exceeds maximum allowed {max_invalid_pct:.1f}% '
            f'(reasons={invalid_reasons}).'
        )
    if metrics['std_m'] > max_std_m:
        raise RuntimeError(
            f'Measurement stability check failed at {ref_dist_m:.3f} m: '
            f'std = {metrics["std_m"]:.4f} m exceeds maximum allowed {max_std_m:.4f} m. '
            'Check target stability, ambient IR, and FOV clearance.'
        )

    return {
        'reference_m': round(ref_dist_m, 6),
        **metrics,
        'valid_samples': required_samples,
        'invalid_samples': invalid_count,
        'invalid_pct': round(invalid_pct, 3),
        'invalid_reasons': invalid_reasons,
        'publish_rate_hz': round(publish_rate_hz, 3),
        'collection_elapsed_s': round(elapsed_s, 3),
        'frame_ids': frame_ids,
        'raw_valid_samples': used_samples,
    }


def _strip_raw_arrays(points: list[dict[str, Any]]) -> list[dict[str, Any]]:
    cleaned = []
    for p in points:
        item = {k: v for k, v in p.items() if k != 'raw_valid_samples'}
        cleaned.append(item)
    return cleaned


def _print_summary_table(title: str, raw_stats: dict[str, Any], cal_stats: dict[str, Any], model_label: str) -> None:
    print(f'\n=== {title} ===')
    print(f'  Model: {model_label}')
    print(f'  {"Metric":<22} {"Raw":>14} {"Calibrated":>14} {"Improvement":>14}')
    print('  ' + '-' * 66)

    def _fmt_mm(val: float) -> str:
        return f'{val * 1000.0:+.2f} mm' if val < 0 else f'{val * 1000.0:.2f} mm'

    def _fmt_imp(raw_v: float, cal_v: float) -> str:
        pct = compute_improvement_pct(abs(raw_v), abs(cal_v))
        return f'{pct:+.1f}%' if pct is not None else 'N/A'

    rows = [
        ('MAE', raw_stats['mae_m'], cal_stats['mae_m']),
        ('RMSE', raw_stats['rmse_m'], cal_stats['rmse_m']),
        ('Bias (mean err)', raw_stats['bias_m'], cal_stats['bias_m']),
        ('Max Abs Error', raw_stats['max_abs_err_m'], cal_stats['max_abs_err_m']),
        ('Residual Std Dev', raw_stats['std_m'], cal_stats['std_m']),
    ]
    for name, rv, cv in rows:
        print(f'  {name:<22} {_fmt_mm(rv):>14} {_fmt_mm(cv):>14} {_fmt_imp(rv, cv):>14}')
    print(
        f'  Valid / Invalid: {raw_stats["total_valid_samples"]} valid, '
        f'{raw_stats["total_invalid_samples"]} invalid ({raw_stats["invalid_pct"]:.2f}%)'
    )


def _print_per_distance_comparison(raw_stats: dict[str, Any], cal_stats: dict[str, Any]) -> None:
    print('\n  Per-Distance Breakdown:')
    print(
        f'  {"Ref [m]":>8} {"Raw Mean":>10} {"Cal Mean":>10} '
        f'{"Raw Bias":>10} {"Cal Bias":>10} {"Raw MAE":>9} {"Cal MAE":>9} '
        f'{"Raw RMSE":>9} {"Cal RMSE":>9} {"Std":>8} {"Inv%":>6}'
    )
    print('  ' + '-' * 106)
    for rp, cp in zip(raw_stats['per_distance'], cal_stats['per_distance']):
        print(
            f'  {rp["reference_m"]:8.3f} '
            f'{rp["mean_m"]:10.4f} {cp["mean_m"]:10.4f} '
            f'{rp["bias_m"] * 1000.0:+9.2f}m {cp["bias_m"] * 1000.0:+9.2f}m '
            f'{rp["mae_m"] * 1000.0:8.2f}m {cp["mae_m"] * 1000.0:8.2f}m '
            f'{rp["rmse_m"] * 1000.0:8.2f}m {cp["rmse_m"] * 1000.0:8.2f}m '
            f'{cp["std_m"] * 1000.0:7.2f}m {rp["invalid_pct"]:5.1f}%'
        )


def _export_validation_csv(
    csv_path: str,
    raw_stats: dict[str, Any],
    cal_stats: dict[str, Any],
    selected_model: str,
    scale: float,
    offset_m: float,
) -> None:
    resolved = os.path.abspath(os.path.expanduser(csv_path))
    parent = os.path.dirname(resolved)
    if parent:
        os.makedirs(parent, exist_ok=True)
    fieldnames = [
        'reference_m',
        'valid_samples',
        'invalid_samples',
        'invalid_pct',
        'publish_rate_hz',
        'raw_mean_m',
        'raw_median_m',
        'raw_std_m',
        'raw_bias_m',
        'raw_mae_m',
        'raw_rmse_m',
        'raw_max_abs_err_m',
        'selected_model',
        'scale',
        'offset_m',
        'cal_mean_m',
        'cal_median_m',
        'cal_std_m',
        'cal_bias_m',
        'cal_mae_m',
        'cal_rmse_m',
        'cal_max_abs_err_m',
    ]
    with open(resolved, 'w', encoding='utf-8', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for rp, cp in zip(raw_stats['per_distance'], cal_stats['per_distance']):
            writer.writerow({
                'reference_m': rp['reference_m'],
                'valid_samples': rp['valid_samples'],
                'invalid_samples': rp['invalid_samples'],
                'invalid_pct': rp['invalid_pct'],
                'publish_rate_hz': rp['publish_rate_hz'],
                'raw_mean_m': rp['mean_m'],
                'raw_median_m': rp['median_m'],
                'raw_std_m': rp['std_m'],
                'raw_bias_m': rp['bias_m'],
                'raw_mae_m': rp['mae_m'],
                'raw_rmse_m': rp['rmse_m'],
                'raw_max_abs_err_m': rp['max_abs_err_m'],
                'selected_model': selected_model,
                'scale': scale,
                'offset_m': offset_m,
                'cal_mean_m': cp['mean_m'],
                'cal_median_m': cp['median_m'],
                'cal_std_m': cp['std_m'],
                'cal_bias_m': cp['bias_m'],
                'cal_mae_m': cp['mae_m'],
                'cal_rmse_m': cp['rmse_m'],
                'cal_max_abs_err_m': cp['max_abs_err_m'],
            })
    print(f'\n[validate] Exported validation CSV to {resolved}')


# ---------------------------------------------------------------------------
# Mode runners: calibrate, validate, apply
# ---------------------------------------------------------------------------

def _get_operating_range(doc: dict[str, Any], min_override: float | None, max_override: float | None) -> tuple[float, float]:
    section = doc.get('tof_calibration') if isinstance(doc.get('tof_calibration'), dict) else {}
    op = section.get('operating_range_m') if isinstance(section.get('operating_range_m'), dict) else {}
    min_r = float(min_override) if min_override is not None else float(op.get('min_m', DEFAULT_MIN_OPERATING_RANGE_M))
    max_r = float(max_override) if max_override is not None else float(op.get('max_m', DEFAULT_MAX_OPERATING_RANGE_M))
    return min_r, max_r


def run_calibrate(parsed: argparse.Namespace, ros_args: list[str] | None) -> int:
    yaml_path = resolve_yaml_path(parsed.yaml, for_write=not parsed.dry_run, provenance=parsed.provenance)
    existing_doc = load_yaml_file(yaml_path, must_exist=False)
    existing_section = (
        dict(existing_doc.get('tof_calibration'))
        if isinstance(existing_doc.get('tof_calibration'), dict)
        else {}
    )

    min_op_m, max_op_m = _get_operating_range(existing_doc, parsed.min_range_m, parsed.max_range_m)
    distances = validate_reference_distances(
        parsed.distances_m if parsed.distances_m is not None else DEFAULT_CALIBRATION_DISTANCES_M,
        min_op_m,
        max_op_m,
        min_count=2,
        label='calibration',
    )
    if parsed.samples < 5:
        raise ValueError(f'--samples must be >= 5 for meaningful statistics, got {parsed.samples}.')

    val_distances: list[float] | None = None
    if parsed.validation_distances_m is not None:
        val_distances = validate_reference_distances(
            parsed.validation_distances_m,
            min_op_m,
            max_op_m,
            min_count=1,
            label='validation',
        )
        verify_validation_independence(val_distances, distances)

    topics_cfg = existing_section.get('topics') if isinstance(existing_section.get('topics'), dict) else {}
    input_topic = parsed.input_topic or topics_cfg.get('input_topic') or DEFAULT_INPUT_TOPIC
    output_topic = parsed.output_topic or topics_cfg.get('output_topic') or DEFAULT_OUTPUT_TOPIC
    input_topic, output_topic = validate_topic_pair(str(input_topic), str(output_topic))

    extrap_policy = (
        parsed.extrapolation_policy
        or existing_section.get('extrapolation_policy')
        or DEFAULT_EXTRAPOLATION_POLICY
    )
    if extrap_policy not in VALID_EXTRAPOLATION_POLICIES:
        raise ValueError(f'Invalid extrapolation_policy: {extrap_policy}')

    print('========================================================================')
    print(f'VL53L0X Multi-Point Host-Side Software Calibration ({parsed.provenance})')
    print('========================================================================')
    print(f'Input topic            : {input_topic}')
    print(f'Output topic (runtime) : {output_topic}')
    print(f'YAML target            : {yaml_path} (dry_run={parsed.dry_run})')
    print(f'Operating range        : [{min_op_m:.3f}, {max_op_m:.3f}] m')
    print(f'Calibration distances  : {distances}')
    if val_distances is not None:
        print(f'Independent validation : {val_distances}')
    print(f'Samples / distance     : {parsed.samples}')
    print(f'Settling / timeout     : {parsed.settling_time_s:.2f} s / {parsed.timeout_s:.1f} s')
    print('Safety: Motors are NOT commanded or activated by this tool.')
    print('Note  : Host-side distance correction only; optical crosstalk is NOT calibrated here.')

    rclpy.init(args=ros_args)
    node = ToFRangeCollector(input_topic, node_name='tof_calib_node')
    try:
        cal_points: list[dict[str, Any]] = []
        for idx, dist_m in enumerate(distances, start=1):
            pt = collect_point_interactive(
                node=node,
                point_index=idx,
                total_points=len(distances),
                ref_dist_m=dist_m,
                required_samples=parsed.samples,
                settling_time_s=parsed.settling_time_s,
                timeout_s=parsed.timeout_s,
                max_invalid_pct=parsed.max_invalid_pct,
                max_std_m=parsed.max_std_m,
                phase_label='CALIBRATE',
            )
            cal_points.append(pt)

        fitted = fit_calibration_models(cal_points)
        model_a = fitted['offset_only']
        model_b = fitted['linear']
        cal_min_m = float(fitted['validated_range_m']['min_m'])
        cal_max_m = float(fitted['validated_range_m']['max_m'])

        if not model_a['valid'] and not model_b['valid']:
            raise RuntimeError(
                'Calibration failed physical sanity checks for BOTH models. '
                f'Model A: {model_a["validation_reason"]} | Model B: {model_b["validation_reason"]}'
            )

        raw_train_stats = evaluate_model_on_points(cal_points, scale=1.0, offset_m=0.0)
        model_a_train_stats = (
            evaluate_model_on_points(cal_points, model_a['scale'], model_a['offset_m'])
            if model_a['valid']
            else None
        )
        model_b_train_stats = (
            evaluate_model_on_points(cal_points, model_b['scale'], model_b['offset_m'])
            if model_b['valid']
            else None
        )

        print('\n========================================================================')
        print('Calibration Fit Comparison (TRAINING SET ONLY — NOT validation evidence)')
        print('========================================================================')
        print(
            f'  Raw (uncalibrated) : MAE={raw_train_stats["mae_m"] * 1000.0:.2f} mm, '
            f'RMSE={raw_train_stats["rmse_m"] * 1000.0:.2f} mm, '
            f'Bias={raw_train_stats["bias_m"] * 1000.0:+.2f} mm, '
            f'MaxErr={raw_train_stats["max_abs_err_m"] * 1000.0:.2f} mm'
        )
        if model_a['valid'] and model_a_train_stats is not None:
            print(
                f'  Model A (offset)   : d_corr = d_raw {model_a["offset_m"]:+.6f} m | '
                f'MAE={model_a_train_stats["mae_m"] * 1000.0:.2f} mm, '
                f'RMSE={model_a_train_stats["rmse_m"] * 1000.0:.2f} mm, '
                f'Bias={model_a_train_stats["bias_m"] * 1000.0:+.2f} mm, '
                f'MaxErr={model_a_train_stats["max_abs_err_m"] * 1000.0:.2f} mm'
            )
        else:
            print(f'  Model A (offset)   : REJECTED ({model_a["validation_reason"]})')

        if model_b['valid'] and model_b_train_stats is not None:
            print(
                f'  Model B (linear)   : d_corr = {model_b["scale"]:.6f} * d_raw {model_b["offset_m"]:+.6f} m | '
                f'MAE={model_b_train_stats["mae_m"] * 1000.0:.2f} mm, '
                f'RMSE={model_b_train_stats["rmse_m"] * 1000.0:.2f} mm, '
                f'Bias={model_b_train_stats["bias_m"] * 1000.0:+.2f} mm, '
                f'MaxErr={model_b_train_stats["max_abs_err_m"] * 1000.0:.2f} mm'
            )
        else:
            print(f'  Model B (linear)   : REJECTED ({model_b["validation_reason"]})')

        # Optional immediate independent validation
        validation_block: dict[str, Any] | None = None
        validated_at: str | None = None

        if val_distances is not None:
            print('\n--- Starting Independent Validation Phase ---')
            val_points: list[dict[str, Any]] = []
            for idx, dist_m in enumerate(val_distances, start=1):
                pt = collect_point_interactive(
                    node=node,
                    point_index=idx,
                    total_points=len(val_distances),
                    ref_dist_m=dist_m,
                    required_samples=parsed.samples,
                    settling_time_s=parsed.settling_time_s,
                    timeout_s=parsed.timeout_s,
                    max_invalid_pct=parsed.max_invalid_pct,
                    max_std_m=parsed.max_std_m,
                    phase_label='VALIDATE',
                )
                val_points.append(pt)

            raw_val_stats = evaluate_model_on_points(val_points, scale=1.0, offset_m=0.0)
            val_a_stats = (
                evaluate_model_on_points(
                    val_points, model_a['scale'], model_a['offset_m'], cal_min_m, cal_max_m, extrap_policy
                )
                if model_a['valid']
                else None
            )
            val_b_stats = (
                evaluate_model_on_points(
                    val_points, model_b['scale'], model_b['offset_m'], cal_min_m, cal_max_m, extrap_policy
                )
                if model_b['valid']
                else None
            )

            selected_model, selection_reason = select_model_from_validation(
                model_a, model_b, val_a_stats, val_b_stats
            )
            selected_cand = model_a if selected_model == 'offset_only' else model_b
            selected_val_stats = val_a_stats if selected_model == 'offset_only' else val_b_stats
            assert selected_val_stats is not None

            _print_summary_table(
                'Independent Validation Results',
                raw_val_stats,
                selected_val_stats,
                f'{selected_model} (scale={selected_cand["scale"]:.6f}, offset_m={selected_cand["offset_m"]:+.6f})',
            )
            _print_per_distance_comparison(raw_val_stats, selected_val_stats)
            print(f'\nModel Selection Decision: {selection_reason}')

            new_status = STATUS_CALIBRATED
            validated_at = _utc_now_iso()
            validation_block = {
                'independent_validation_distances_m': [round(d, 6) for d in val_distances],
                'selection_reason': selection_reason,
                'raw': raw_val_stats,
                'selected_calibrated': selected_val_stats,
                'candidate_comparison': {
                    'offset_only_rmse_m': val_a_stats['rmse_m'] if val_a_stats else None,
                    'offset_only_mae_m': val_a_stats['mae_m'] if val_a_stats else None,
                    'linear_rmse_m': val_b_stats['rmse_m'] if val_b_stats else None,
                    'linear_mae_m': val_b_stats['mae_m'] if val_b_stats else None,
                },
                'improvement_pct': {
                    'mae_pct': compute_improvement_pct(raw_val_stats['mae_m'], selected_val_stats['mae_m']),
                    'rmse_pct': compute_improvement_pct(raw_val_stats['rmse_m'], selected_val_stats['rmse_m']),
                    'max_abs_err_pct': compute_improvement_pct(
                        raw_val_stats['max_abs_err_m'], selected_val_stats['max_abs_err_m']
                    ),
                },
            }
        else:
            # Never promote Model B on training error alone; keep simpler offset_only provisionally
            # until independent validation is executed via --mode validate.
            if model_a['valid']:
                selected_model = 'offset_only'
                selected_cand = model_a
                selection_reason = (
                    'Provisional selection of simpler offset_only model; independent validation '
                    'not yet run. Run --mode validate on independent distances to finalize model selection.'
                )
            else:
                selected_model = 'linear'
                selected_cand = model_b
                selection_reason = (
                    f'Provisional selection of linear model (offset_only failed sanity check: '
                    f'{model_a["validation_reason"]}); independent validation required via --mode validate.'
                )
            new_status = STATUS_PENDING_VALIDATION
            print(f'\nProvisional Model Selection: {selection_reason}')
            print(
                'IMPORTANT: Calibration training error alone is NOT evidence of improved sensor accuracy.\n'
                f'Next step: ros2 run amr_robot tof_calib_node --mode validate '
                f'--distances-m 0.15 0.25 0.50 0.70 0.85 0.90 1.10 1.40 --samples {parsed.samples} '
                f'--yaml {yaml_path}'
            )

        selected_train_stats = model_a_train_stats if selected_model == 'offset_only' else model_b_train_stats
        calibrated_at = _utc_now_iso()

        # Assemble updated YAML document preserving metadata
        doc = dict(existing_doc)
        doc['status'] = new_status

        sec = dict(existing_section)
        sec['sensor_model'] = SENSOR_MODEL
        sec['calibration_type'] = CALIBRATION_TYPE
        sec['provenance'] = parsed.provenance
        sec['manufacturer_internal_calibration_note'] = (
            'Host-side software distance correction only. Distinct from STMicroelectronics VL53L0X '
            'internal NVM offset and optical crosstalk calibration. Optical crosstalk is NOT '
            'calibrated by host-side distance measurements alone.'
        )
        sec['topics'] = {
            'input_topic': input_topic,
            'output_topic': output_topic,
        }
        sec.setdefault('sensor_metadata', {
            'frame_id': 'tof_link',
            'radiation_type': 'INFRARED',
            'fixed_fov_deg': 25.0,
            'fixed_fov_rad': 0.436332,
            'programmable_spad_roi_supported': False,
            'cover_glass_installed': False,
            'fov_limitation_note': (
                'Fixed ~25 deg cone cannot be narrowed in software. Distance calibration does not fix '
                'adjacent-lane obstacle detection or floor reflections in a 0.40 m lane.'
            ),
        })
        # Ensure VL53L1X-only keys are never present
        for forbidden_key in ('spad_roi_x', 'spad_roi_y', 'spad_roi_center', 'driver', 'distance_mode'):
            sec.pop(forbidden_key, None)

        sec['operating_range_m'] = {'min_m': round(min_op_m, 6), 'max_m': round(max_op_m, 6)}
        sec['protocol'] = {
            'calibration_distances_m': [round(d, 6) for d in distances],
            'validation_distances_m': (
                [round(d, 6) for d in val_distances]
                if val_distances is not None
                else DEFAULT_VALIDATION_DISTANCES_M
            ),
            'samples_per_distance': int(parsed.samples),
            'settling_time_s': round(float(parsed.settling_time_s), 3),
            'collection_timeout_s': round(float(parsed.timeout_s), 3),
            'max_invalid_pct': round(float(parsed.max_invalid_pct), 3),
            'max_std_m': round(float(parsed.max_std_m), 6),
        }
        sec['extrapolation_policy'] = extrap_policy
        sec['selected_model'] = selected_model
        sec['scale'] = selected_cand['scale']
        sec['offset_m'] = selected_cand['offset_m']
        sec['validated_range_m'] = fitted['validated_range_m']
        sec['candidate_models'] = {
            'offset_only': {
                'scale': model_a['scale'],
                'offset_m': model_a['offset_m'],
                'valid': model_a['valid'],
                'validation_reason': model_a['validation_reason'],
                'training_stats': (
                    {k: v for k, v in model_a_train_stats.items() if k != 'per_distance'}
                    if model_a_train_stats is not None
                    else None
                ),
            },
            'linear': {
                'scale': model_b['scale'],
                'offset_m': model_b['offset_m'],
                'valid': model_b['valid'],
                'validation_reason': model_b['validation_reason'],
                'training_stats': (
                    {k: v for k, v in model_b_train_stats.items() if k != 'per_distance'}
                    if model_b_train_stats is not None
                    else None
                ),
            },
        }
        sec['calibration_statistics'] = {
            'note': 'Training-set fit statistics only; use validation_statistics for accuracy evidence.',
            'raw': {k: v for k, v in raw_train_stats.items() if k != 'per_distance'},
            'selected_calibrated': (
                {k: v for k, v in selected_train_stats.items() if k != 'per_distance'}
                if selected_train_stats is not None
                else None
            ),
            'per_distance_raw': _strip_raw_arrays(cal_points),
        }
        sec['validation_statistics'] = validation_block
        sec['calibrated_at_utc'] = calibrated_at
        sec['validated_at_utc'] = validated_at
        doc['tof_calibration'] = sec

        if parsed.dry_run:
            print(f'\n[calibrate] --dry-run enabled: YAML file was NOT modified ({yaml_path}).')
        else:
            atomic_write_yaml(yaml_path, doc)
            print(f'\n[calibrate] Safely saved calibration results to {yaml_path} (status={new_status}).')
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def run_validate(parsed: argparse.Namespace, ros_args: list[str] | None) -> int:
    will_write = not parsed.dry_run
    yaml_path = resolve_yaml_path(parsed.yaml, for_write=will_write, provenance=parsed.provenance)
    doc = load_yaml_file(yaml_path, must_exist=True)

    status = str(doc.get('status', '')).strip()
    if status == STATUS_PENDING or not status:
        raise ValueError(
            f'Cannot validate: calibration status in {yaml_path} is "{status or "MISSING"}". '
            'Run --mode calibrate first.'
        )

    sec = doc.get('tof_calibration')
    if not isinstance(sec, dict):
        raise ValueError(f'Missing "tof_calibration" section in {yaml_path}.')

    min_op_m, max_op_m = _get_operating_range(doc, parsed.min_range_m, parsed.max_range_m)
    val_range = sec.get('validated_range_m')
    if not isinstance(val_range, dict) or val_range.get('min_m') is None or val_range.get('max_m') is None:
        raise ValueError(f'Missing validated_range_m in {yaml_path}.')
    cal_min_m = float(val_range['min_m'])
    cal_max_m = float(val_range['max_m'])

    effective_min = max(min_op_m, cal_min_m)
    effective_max = min(max_op_m, cal_max_m)
    distances = validate_reference_distances(
        parsed.distances_m if parsed.distances_m is not None else DEFAULT_VALIDATION_DISTANCES_M,
        effective_min,
        effective_max,
        min_count=1,
        label='validation',
    )

    proto = sec.get('protocol') if isinstance(sec.get('protocol'), dict) else {}
    cal_distances = proto.get('calibration_distances_m')
    if isinstance(cal_distances, list) and cal_distances:
        verify_validation_independence(distances, [float(d) for d in cal_distances])

    if parsed.samples < 5:
        raise ValueError(f'--samples must be >= 5 for meaningful statistics, got {parsed.samples}.')

    selected_model = sec.get('selected_model')
    scale_raw = sec.get('scale')
    offset_raw = sec.get('offset_m')
    if selected_model not in ('offset_only', 'linear') or scale_raw is None or offset_raw is None:
        raise ValueError(f'Calibration model/coefficients missing or invalid in {yaml_path}.')
    scale = float(scale_raw)
    offset_m = float(offset_raw)
    ok, reason = validate_model_coefficients(selected_model, scale, offset_m, cal_min_m, cal_max_m)
    if not ok:
        raise ValueError(f'Invalid saved model in {yaml_path}: {reason}')

    extrap_policy = (
        parsed.extrapolation_policy
        or sec.get('extrapolation_policy')
        or DEFAULT_EXTRAPOLATION_POLICY
    )
    topics_cfg = sec.get('topics') if isinstance(sec.get('topics'), dict) else {}
    input_topic = normalize_topic(str(parsed.input_topic or topics_cfg.get('input_topic') or DEFAULT_INPUT_TOPIC))

    print('========================================================================')
    print('VL53L0X Independent Validation Mode')
    print('========================================================================')
    print(f'Input topic          : {input_topic}')
    print(f'YAML source          : {yaml_path} (status={status}, dry_run={parsed.dry_run})')
    print(f'Validation distances : {distances}')
    print(f'Validated range      : [{cal_min_m:.3f}, {cal_max_m:.3f}] m')
    print(f'Current model        : {selected_model} (scale={scale:.6f}, offset_m={offset_m:+.6f})')
    print(f'Samples / distance   : {parsed.samples}')
    print('Safety: Motors are NOT commanded or activated by this tool.')

    rclpy.init(args=ros_args)
    node = ToFRangeCollector(input_topic, node_name='tof_calib_node')
    try:
        val_points: list[dict[str, Any]] = []
        for idx, dist_m in enumerate(distances, start=1):
            pt = collect_point_interactive(
                node=node,
                point_index=idx,
                total_points=len(distances),
                ref_dist_m=dist_m,
                required_samples=parsed.samples,
                settling_time_s=parsed.settling_time_s,
                timeout_s=parsed.timeout_s,
                max_invalid_pct=parsed.max_invalid_pct,
                max_std_m=parsed.max_std_m,
                phase_label='VALIDATE',
            )
            val_points.append(pt)

        raw_val_stats = evaluate_model_on_points(val_points, scale=1.0, offset_m=0.0)

        # Evaluate both candidate models if available for rigorous Model A vs Model B selection
        candidates = sec.get('candidate_models') if isinstance(sec.get('candidate_models'), dict) else {}
        cand_a = candidates.get('offset_only') if isinstance(candidates.get('offset_only'), dict) else None
        cand_b = candidates.get('linear') if isinstance(candidates.get('linear'), dict) else None

        val_a_stats = None
        val_b_stats = None
        if cand_a and cand_a.get('scale') is not None and cand_a.get('offset_m') is not None:
            ok_a, reason_a = validate_model_coefficients(
                'offset_only', float(cand_a['scale']), float(cand_a['offset_m']), cal_min_m, cal_max_m
            )
            cand_a = {**cand_a, 'valid': ok_a, 'validation_reason': reason_a}
            if ok_a:
                val_a_stats = evaluate_model_on_points(
                    val_points, float(cand_a['scale']), float(cand_a['offset_m']),
                    cal_min_m, cal_max_m, extrap_policy,
                )
        if cand_b and cand_b.get('scale') is not None and cand_b.get('offset_m') is not None:
            ok_b, reason_b = validate_model_coefficients(
                'linear', float(cand_b['scale']), float(cand_b['offset_m']), cal_min_m, cal_max_m
            )
            cand_b = {**cand_b, 'valid': ok_b, 'validation_reason': reason_b}
            if ok_b:
                val_b_stats = evaluate_model_on_points(
                    val_points, float(cand_b['scale']), float(cand_b['offset_m']),
                    cal_min_m, cal_max_m, extrap_policy,
                )

        selection_reason = f'Evaluated existing selected model "{selected_model}".'
        final_model = selected_model
        final_scale = scale
        final_offset = offset_m

        if cand_a is not None and cand_b is not None:
            rec_model, rec_reason = select_model_from_validation(cand_a, cand_b, val_a_stats, val_b_stats)
            print('\n--- Candidate Model Comparison on Independent Validation Data ---')
            if val_a_stats is not None:
                print(
                    f'  Model A (offset_only): MAE={val_a_stats["mae_m"] * 1000.0:.2f} mm, '
                    f'RMSE={val_a_stats["rmse_m"] * 1000.0:.2f} mm, '
                    f'Bias={val_a_stats["bias_m"] * 1000.0:+.2f} mm, '
                    f'MaxErr={val_a_stats["max_abs_err_m"] * 1000.0:.2f} mm'
                )
            if val_b_stats is not None:
                print(
                    f'  Model B (linear)     : MAE={val_b_stats["mae_m"] * 1000.0:.2f} mm, '
                    f'RMSE={val_b_stats["rmse_m"] * 1000.0:.2f} mm, '
                    f'Bias={val_b_stats["bias_m"] * 1000.0:+.2f} mm, '
                    f'MaxErr={val_b_stats["max_abs_err_m"] * 1000.0:.2f} mm'
                )
            print(f'  Recommendation: {rec_reason}')

            if status == STATUS_PENDING_VALIDATION or parsed.reselect_model:
                final_model = rec_model
                chosen_cand = cand_a if rec_model == 'offset_only' else cand_b
                final_scale = float(chosen_cand['scale'])
                final_offset = float(chosen_cand['offset_m'])
                selection_reason = rec_reason

        cal_val_stats = evaluate_model_on_points(
            val_points, final_scale, final_offset, cal_min_m, cal_max_m, extrap_policy
        )

        _print_summary_table(
            'Independent Validation Summary',
            raw_val_stats,
            cal_val_stats,
            f'{final_model} (scale={final_scale:.6f}, offset_m={final_offset:+.6f})',
        )
        _print_per_distance_comparison(raw_val_stats, cal_val_stats)

        if parsed.csv:
            _export_validation_csv(
                parsed.csv, raw_val_stats, cal_val_stats, final_model, final_scale, final_offset
            )

        if parsed.dry_run:
            print(f'\n[validate] --dry-run enabled: YAML file was NOT modified ({yaml_path}).')
        else:
            doc['status'] = STATUS_CALIBRATED
            sec['selected_model'] = final_model
            sec['scale'] = round(final_scale, 8)
            sec['offset_m'] = round(final_offset, 8)
            if isinstance(sec.get('protocol'), dict):
                sec['protocol']['validation_distances_m'] = [round(d, 6) for d in distances]
            sec['validation_statistics'] = {
                'independent_validation_distances_m': [round(d, 6) for d in distances],
                'selection_reason': selection_reason,
                'raw': raw_val_stats,
                'selected_calibrated': cal_val_stats,
                'candidate_comparison': {
                    'offset_only_rmse_m': val_a_stats['rmse_m'] if val_a_stats else None,
                    'offset_only_mae_m': val_a_stats['mae_m'] if val_a_stats else None,
                    'linear_rmse_m': val_b_stats['rmse_m'] if val_b_stats else None,
                    'linear_mae_m': val_b_stats['mae_m'] if val_b_stats else None,
                },
                'improvement_pct': {
                    'mae_pct': compute_improvement_pct(raw_val_stats['mae_m'], cal_val_stats['mae_m']),
                    'rmse_pct': compute_improvement_pct(raw_val_stats['rmse_m'], cal_val_stats['rmse_m']),
                    'max_abs_err_pct': compute_improvement_pct(
                        raw_val_stats['max_abs_err_m'], cal_val_stats['max_abs_err_m']
                    ),
                },
            }
            sec['validated_at_utc'] = _utc_now_iso()
            doc['tof_calibration'] = sec
            atomic_write_yaml(yaml_path, doc)
            print(
                f'\n[validate] Safely saved validation results to {yaml_path} '
                f'(status={STATUS_CALIBRATED}, selected_model={final_model}).'
            )
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def run_apply(parsed: argparse.Namespace, ros_args: list[str] | None) -> int:
    yaml_path = resolve_yaml_path(parsed.yaml, for_write=False)
    rclpy.init(args=ros_args)
    node: ToFCalibApplyNode | None = None
    try:
        node = ToFCalibApplyNode(
            yaml_path=yaml_path,
            input_topic_override=parsed.input_topic,
            output_topic_override=parsed.output_topic,
            extrapolation_policy_override=parsed.extrapolation_policy,
            allow_unvalidated=parsed.allow_unvalidated,
        )
        rclpy.spin(node)
        return 0
    except KeyboardInterrupt:
        return 0
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


# ---------------------------------------------------------------------------
# CLI entrypoint
# ---------------------------------------------------------------------------

def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog='tof_calib_node',
        description=(
            'Multi-point VL53L0X ToF host-side software calibration, independent validation, '
            'and runtime correction node for MCT443s-AMR-Project.'
        ),
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=(
            'Examples:\n'
            '  Calibrate (dry-run):\n'
            '    ros2 run amr_robot tof_calib_node --mode calibrate \\\n'
            '      --distances-m 0.05 0.10 0.20 0.30 0.40 0.60 0.80 1.00 1.20 1.50 \\\n'
            '      --samples 100 --yaml ros2_ws/src/amr_robot/config/tof_calib.yaml --dry-run\n\n'
            '  Validate on independent distances:\n'
            '    ros2 run amr_robot tof_calib_node --mode validate \\\n'
            '      --distances-m 0.15 0.25 0.50 0.70 0.85 0.90 1.10 1.40 \\\n'
            '      --samples 100 --yaml ros2_ws/src/amr_robot/config/tof_calib.yaml\n\n'
            '  Runtime apply mode:\n'
            '    ros2 run amr_robot tof_calib_node --mode apply \\\n'
            '      --yaml ros2_ws/src/amr_robot/config/tof_calib.yaml\n'
        ),
    )
    parser.add_argument(
        '--mode',
        choices=['calibrate', 'validate', 'apply'],
        required=True,
        help='Operating mode: calibrate, validate, or apply.',
    )
    parser.add_argument(
        '--yaml',
        required=True,
        help='Explicit path to tof_calib.yaml (required; installed share copy cannot be modified).',
    )
    parser.add_argument(
        '--distances-m',
        type=float,
        nargs='+',
        default=None,
        help='Reference distances in meters (defaults depend on mode).',
    )
    parser.add_argument(
        '--validation-distances-m',
        type=float,
        nargs='+',
        default=None,
        help='Optional independent validation distances [m] evaluated immediately during --mode calibrate.',
    )
    parser.add_argument(
        '--samples',
        type=int,
        default=DEFAULT_SAMPLES,
        help=f'Number of valid samples per distance (default: {DEFAULT_SAMPLES}).',
    )
    parser.add_argument(
        '--input-topic',
        default=None,
        help=f'Input raw ToF topic (default: from YAML or {DEFAULT_INPUT_TOPIC}).',
    )
    parser.add_argument(
        '--output-topic',
        default=None,
        help=f'Output calibrated ToF topic for apply mode (default: from YAML or {DEFAULT_OUTPUT_TOPIC}).',
    )
    parser.add_argument(
        '--settling-time-s',
        type=float,
        default=DEFAULT_SETTLING_TIME_S,
        help=f'Settling wait [s] before collecting samples at each distance (default: {DEFAULT_SETTLING_TIME_S}).',
    )
    parser.add_argument(
        '--timeout-s',
        type=float,
        default=DEFAULT_TIMEOUT_S,
        help=f'Collection timeout [s] per distance (default: {DEFAULT_TIMEOUT_S}).',
    )
    parser.add_argument(
        '--min-range-m',
        type=float,
        default=None,
        help=f'Override configured minimum operating range [m] (default: YAML or {DEFAULT_MIN_OPERATING_RANGE_M}).',
    )
    parser.add_argument(
        '--max-range-m',
        type=float,
        default=None,
        help=f'Override configured maximum operating range [m] (default: YAML or {DEFAULT_MAX_OPERATING_RANGE_M}).',
    )
    parser.add_argument(
        '--max-invalid-pct',
        type=float,
        default=DEFAULT_MAX_INVALID_PCT,
        help=f'Maximum allowed invalid sample percentage per point (default: {DEFAULT_MAX_INVALID_PCT}).',
    )
    parser.add_argument(
        '--max-std-m',
        type=float,
        default=DEFAULT_MAX_STD_M,
        help=f'Maximum allowed measurement standard deviation [m] per point (default: {DEFAULT_MAX_STD_M}).',
    )
    parser.add_argument(
        '--extrapolation-policy',
        choices=list(VALID_EXTRAPOLATION_POLICIES),
        default=None,
        help=f'Behavior outside validated calibration range (default: YAML or {DEFAULT_EXTRAPOLATION_POLICY}).',
    )
    parser.add_argument(
        '--dry-run',
        action='store_true',
        help='Display calibration/validation results without modifying the YAML file.',
    )
    parser.add_argument(
        '--csv',
        default=None,
        help='Optional CSV export path for --mode validate.',
    )
    parser.add_argument(
        '--provenance',
        choices=['PHYSICAL_HARDWARE', 'SYNTHETIC_TEST'],
        default='PHYSICAL_HARDWARE',
        help='Calibration data provenance tag (SYNTHETIC_TEST cannot overwrite hardware config).',
    )
    parser.add_argument(
        '--allow-unvalidated',
        action='store_true',
        help='In --mode apply, allow running CALIBRATED_PENDING_VALIDATION configs (never PENDING_PHYSICAL_HARDWARE).',
    )
    parser.add_argument(
        '--reselect-model',
        action='store_true',
        help='In --mode validate, allow updating selected_model even if YAML status is already CALIBRATED.',
    )
    return parser


def main(args: list[str] | None = None) -> None:
    raw_argv = sys.argv if args is None else args
    cli_argv = remove_ros_args(args=raw_argv)[1:]
    parser = build_arg_parser()
    parsed = parser.parse_args(cli_argv)

    try:
        if parsed.mode == 'calibrate':
            rc = run_calibrate(parsed, args)
        elif parsed.mode == 'validate':
            rc = run_validate(parsed, args)
        else:
            rc = run_apply(parsed, args)
    except KeyboardInterrupt:
        print('\nInterrupted by operator; exiting without modifying calibration YAML.', file=sys.stderr)
        sys.exit(130)
    except Exception as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        sys.exit(1)

    if rc != 0:
        sys.exit(rc)


if __name__ == '__main__':
    main()
