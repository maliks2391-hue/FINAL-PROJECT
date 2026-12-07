#!/usr/bin/env python3
"""Shared reactive LiDAR processing and Follow-the-Gap utilities."""
import numpy as np
from sensor_msgs.msg import LaserScan


def preprocess_scan(msg: LaserScan, fov_half_angle: float, max_range: float):
    """Clip and slice LaserScan ranges to the forward field of view."""
    ranges = np.asarray(msg.ranges, dtype=np.float32)
    ranges = np.nan_to_num(ranges, nan=0.0, posinf=max_range, neginf=0.0)
    ranges = np.clip(ranges, 0.05, max_range)

    angles = msg.angle_min + np.arange(len(ranges), dtype=np.float32) * msg.angle_increment
    mask = np.abs(angles) <= fov_half_angle
    return ranges[mask].copy(), angles[mask].copy(), abs(float(msg.angle_increment))


def extend_disparities(
    ranges: np.ndarray,
    angle_inc: float,
    disparity_thresh: float,
    car_half_width: float,
) -> np.ndarray:
    """Extend nearer obstacle edges laterally by car_half_width to prevent corner clipping."""
    extended = ranges.copy()
    if angle_inc <= 0.0 or len(ranges) < 2:
        return extended

    diffs = np.abs(np.diff(ranges))
    for i in np.where(diffs > disparity_thresh)[0]:
        if ranges[i] < ranges[i + 1]:
            near_dist, direction, start_idx = float(ranges[i]), 1, i + 1
        else:
            near_dist, direction, start_idx = float(ranges[i + 1]), -1, i

        if near_dist <= 0.05:
            continue

        half_angle = np.arcsin(min(1.0, car_half_width / near_dist))
        num_bins = int(np.ceil(half_angle / angle_inc))

        if direction == 1:
            end_idx = min(len(extended), start_idx + num_bins)
            extended[start_idx:end_idx] = np.minimum(extended[start_idx:end_idx], near_dist)
        else:
            low_idx = max(0, start_idx - num_bins + 1)
            extended[low_idx : start_idx + 1] = np.minimum(
                extended[low_idx : start_idx + 1], near_dist
            )
    return extended


def apply_forward_bubble(
    ranges: np.ndarray,
    angles: np.ndarray,
    angle_inc: float,
    bubble_radius: float,
    max_bubble_angle: float = float(np.deg2rad(65.0)),
) -> np.ndarray:
    """Zero out a safety bubble around the closest obstacle inside the forward cone."""
    bubbled = ranges.copy()
    if angle_inc <= 0.0 or len(bubbled) == 0:
        return bubbled

    cone_indices = np.where(np.abs(angles) <= max_bubble_angle)[0]
    if len(cone_indices) == 0:
        closest_idx = int(np.argmin(bubbled))
    else:
        local_idx = int(np.argmin(bubbled[cone_indices]))
        closest_idx = int(cone_indices[local_idx])

    closest_dist = max(float(bubbled[closest_idx]), 0.12)
    bubble_angle = np.arcsin(min(1.0, bubble_radius / closest_dist))
    bubble_bins = int(np.ceil(bubble_angle / angle_inc))

    left = max(0, closest_idx - bubble_bins)
    right = min(len(bubbled), closest_idx + bubble_bins + 1)
    bubbled[left:right] = 0.0
    return bubbled


def find_candidate_gaps(ranges: np.ndarray, min_gap_dist: float, min_gap_bins: int):
    """Return list of (start_idx, end_idx) contiguous free-space gaps."""
    for thresh, min_len in (
        (min_gap_dist, min_gap_bins),
        (max(0.75, min_gap_dist * 0.7), max(8, min_gap_bins // 2)),
        (0.45, 1),
    ):
        free = ranges > thresh
        if not np.any(free):
            continue
        padded = np.concatenate(([False], free, [False]))
        changes = np.diff(padded.astype(int))
        starts = np.where(changes == 1)[0]
        ends = np.where(changes == -1)[0] - 1
        gaps = [(int(s), int(e)) for s, e in zip(starts, ends) if (e - s + 1) >= min_len]
        if gaps:
            return gaps

    idx = int(np.argmax(ranges))
    return [(idx, idx)]


def choose_overtaking_target(
    ranges: np.ndarray,
    angles: np.ndarray,
    gaps,
    prev_steer: float,
    lane_bias: float = 0.0,
    hysteresis_weight: float = 0.45,
) -> int:
    """Pick the best gap target balancing depth, width, lane bias, and steering continuity."""
    best_score = -1e9
    best_target = int(np.argmax(ranges))

    for start, end in gaps:
        gap = ranges[start : end + 1]
        max_val = float(np.max(gap))
        p85_val = float(np.percentile(gap, 85))
        far_candidates = np.where(gap >= max_val * 0.90)[0]
        far_idx = start + int(np.mean(far_candidates))
        mid_idx = (start + end) // 2
        target_idx = int(round(0.65 * far_idx + 0.35 * mid_idx))

        cand_angle = float(angles[target_idx])
        width_bonus = 0.015 * float(end - start + 1)
        continuity_bonus = hysteresis_weight * float(np.cos(cand_angle - prev_steer))
        center_penalty = 0.65 * abs(cand_angle - lane_bias)

        score = p85_val + width_bonus + continuity_bonus - center_penalty
        if score > best_score:
            best_score = score
            best_target = target_idx

    return best_target


def side_clearance_guard(
    raw_ranges: np.ndarray,
    raw_angles: np.ndarray,
    steer: float,
    min_side_dist: float = 0.34,
    gain: float = 0.70,
    max_steer: float = 0.4189,
) -> float:
    """Nudge steering away from close walls or side-by-side vehicles during overtakes."""
    left_mask = (raw_angles >= np.deg2rad(40.0)) & (raw_angles <= np.deg2rad(95.0))
    right_mask = (raw_angles <= -np.deg2rad(40.0)) & (raw_angles >= -np.deg2rad(95.0))

    left_min = float(np.min(raw_ranges[left_mask])) if np.any(left_mask) else 5.0
    right_min = float(np.min(raw_ranges[right_mask])) if np.any(right_mask) else 5.0

    repulse = 0.0
    if left_min < min_side_dist:
        repulse -= gain * (min_side_dist - left_min)
    if right_min < min_side_dist:
        repulse += gain * (min_side_dist - right_min)

    return float(np.clip(steer + repulse, -max_steer, max_steer))
