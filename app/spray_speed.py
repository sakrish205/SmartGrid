"""Nominal TCP spray speed policy, not calibrated robot motion limits.

UI and native templates use mm/s; trajectory metadata and waypoint speed
maps retain mm/min for compatibility.
"""
from __future__ import annotations

import numpy as np

DEFAULT_SPRAY_SPEED_MMPS = 450.0
DEFAULT_SPRAY_SPEED_MMPM = DEFAULT_SPRAY_SPEED_MMPS * 60.0
AUTO_MIN_SPRAY_SPEED_MMPS = 400.0
AUTO_MAX_SPRAY_SPEED_MMPS = 500.0


def spray_speed_mmpm(profile=None) -> float:
    """Use the saved Robot Settings speed, or the nominal default."""
    return profile.tcp_spray_speed_mmps * 60.0 if profile is not None else DEFAULT_SPRAY_SPEED_MMPM


def compute_dynamic_speeds(points: np.ndarray) -> np.ndarray:
    """Per-waypoint speed derived from local turning angle. Straight=fast, curved=slow."""
    n = len(points)
    max_s = AUTO_MAX_SPRAY_SPEED_MMPS * 60.0
    min_s = AUTO_MIN_SPRAY_SPEED_MMPS * 60.0
    if n < 3:
        return np.full(n, max_s)

    threshold_rad = np.radians(30.0)

    v1 = points[1:-1] - points[:-2]     # (n-2, 3) — incoming vectors
    v2 = points[2:]   - points[1:-1]    # (n-2, 3) — outgoing vectors

    n1 = np.linalg.norm(v1, axis=1, keepdims=True)
    n2 = np.linalg.norm(v2, axis=1, keepdims=True)

    valid = (n1.ravel() > 1e-9) & (n2.ravel() > 1e-9)
    cos_a = np.ones(n - 2)
    cos_a[valid] = np.clip(
        np.sum((v1[valid] / n1[valid]) * (v2[valid] / n2[valid]), axis=1),
        -1.0, 1.0,
    )
    angles = np.arccos(cos_a)
    t = np.minimum(angles / threshold_rad, 1.0)
    mid_speeds = max_s - t * (max_s - min_s)

    speeds = np.empty(n)
    speeds[0]    = max_s
    speeds[-1]   = max_s
    speeds[1:-1] = mid_speeds
    return speeds

