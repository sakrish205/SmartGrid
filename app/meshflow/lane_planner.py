"""Mesh Flow Phase 3 ΓÇö lane planner (R4).

Formulas (quoted exactly from the spec, per the plan's formula-review gate):
  F11. Scan-plane equation: s_hat . (x - p0) = k*Delta
  F12. Number of planes: N = floor((s_max - s_min)/Delta) + 1
"""
from __future__ import annotations

import numpy as np
import trimesh

from app.meshflow.open_decisions import LanePitchStrategy, OpenDecisionBlocked
from app.path.path_model import MeshFlowRegion


def resolve_lane_pitch(
    explicit_mm: float | None,
    strategy: LanePitchStrategy,
    width_overlap: tuple[float, float] | None = None,
    reference_pitch_mm: float | None = None,
) -> float:
    """R4 — require explicit pitch, calibrated width/overlap or calibrated reference pitch."""
    if strategy is LanePitchStrategy.EXPLICIT_SETTING:
        value = explicit_mm
    elif strategy is LanePitchStrategy.FROM_WIDTH_OVERLAP:
        if width_overlap is None:
            raise OpenDecisionBlocked(1, "calibrated width and overlap are required")
        width, overlap = width_overlap
        if not 0 <= overlap < 1:
            raise ValueError("overlap must be a fraction in [0,1)")
        value = width * (1-overlap)
    elif strategy is LanePitchStrategy.FROM_REFERENCE:
        if reference_pitch_mm is None:
            raise OpenDecisionBlocked(1, "calibrated reference pitch is required")
        value = reference_pitch_mm
    else:
        raise ValueError(f"unknown lane pitch strategy {strategy}")
    if value is None or not np.isfinite(value) or value <= 0:
        raise ValueError("positive calibrated lane pitch required")
    return float(value)


def generate_lane_planes(
    region: MeshFlowRegion,
    mesh: trimesh.Trimesh,
    pitch_mm: float,
) -> list[tuple[np.ndarray, np.ndarray, float]]:
    """F11/F12 ΓÇö a family of parallel planes spaced pitch_mm apart along the region's
    own spacing direction (s_hat), spanning the region's extent along that direction.

    Same plane-family math as app.path.generator._build_planes_combined (lines 59-95),
    generalized from a fixed world axis to the region's own (possibly non-axis-aligned)
    direction from direction_estimator.local_scan_frame ΓÇö a new function, since the
    existing one stays axis-locked and untouched.
    """
    if region.spacing_direction is None or region.primary_direction is None:
        raise ValueError(
            f"region {region.region_id!r}: primary_direction/spacing_direction must be set "
            f"(see app.meshflow.direction_estimator.local_scan_frame) before planning lanes"
        )
    if not np.isfinite(pitch_mm) or pitch_mm <= 0:
        raise ValueError("pitch_mm must be positive")

    s_hat = region.spacing_direction
    ids=np.asarray(region.face_indices,dtype=int)
    p0=mesh.triangles_center[ids].mean(axis=0)
    s_min=float('inf');s_max=-float('inf')
    for offset in range(0,len(ids),65536):
        verts=mesh.vertices[mesh.faces[ids[offset:offset+65536]]]
        coords=np.einsum('fvi,i->fv',verts-p0,s_hat)
        s_min=min(s_min,float(coords.min()));s_max=max(s_max,float(coords.max()))
    span = s_max - s_min

    n = int(np.ceil(span / pitch_mm))   # F12
    n = max(1, n)
    if n > 100000:
        raise ValueError("Mesh Flow: lane count exceeds planning limit")
    step = span / n
    first = s_min + step / 2.0

    planes: list[tuple[np.ndarray, np.ndarray, float]] = []
    for k in range(n):
        pos = first + k * step
        origin = p0 + pos * s_hat
        planes.append((s_hat.copy(), origin, pos))
    return planes
