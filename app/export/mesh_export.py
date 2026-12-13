"""Export spray-only TCP path visualization as STL, in millimetres.

The path is represented by thin closed cylinders and faceted spherical waypoint
markers. These are visualization meshes, not a Boolean-unioned solid or a robot
program. The original workpiece and all connector geometry are excluded.
"""
from __future__ import annotations
from app.export.transactions import transactional_export

import numpy as np
import trimesh

from app.path.path_model import PaintRoute

DEFAULT_PATH_DIAMETER_MM = 3.0
DEFAULT_WAYPOINT_DIAMETER_MM = 6.0
_DEFAULT_TUBE_RADIUS_MM = DEFAULT_PATH_DIAMETER_MM / 2.0
_WAYPOINT_RADIUS_MM = DEFAULT_WAYPOINT_DIAMETER_MM / 2.0


@transactional_export()
def export_route_mesh(
    routes: list[PaintRoute],
    filepath: str,
    tube_radius_mm: float = _DEFAULT_TUBE_RADIUS_MM,
    *,
    waypoint_radius_mm: float = _WAYPOINT_RADIUS_MM,
    representation: str = "both",
) -> None:
    """Write spray passes as path tubes and markers at the original TCP points.

    Coincident waypoint positions share one visual marker. No resampling is done.
    Cylinders stop slightly inside the waypoint markers to avoid coincident cap
    surfaces at shared endpoints; the visible path still reaches each marker.
    """
    if not np.isfinite(tube_radius_mm) or tube_radius_mm <= 0:
        raise ValueError('Path tube radius must be positive and finite.')
    if not np.isfinite(waypoint_radius_mm) or waypoint_radius_mm <= 0:
        raise ValueError("Waypoint radius must be positive and finite.")
    if representation not in {"both", "path", "waypoints"}:
        raise ValueError("Invalid STL representation.")
    pieces = []
    seen_points = set()
    seen_segments = set()
    marker_template = trimesh.creation.icosphere(subdivisions=2, radius=waypoint_radius_mm)
    for route in routes:
        for p in route.passes:
            state = getattr(p, 'process_state', None)
            if state is not None and not state.gun_on:
                continue
            points = np.asarray(p.points, dtype=float)
            if points.size == 0:
                continue
            if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
                raise ValueError('Spray waypoints must be finite XYZ coordinates.')
            for point in points if representation != "path" else ():
                key = tuple(point)
                if key not in seen_points:
                    seen_points.add(key)
                    marker = marker_template.copy()
                    marker.apply_translation(point)
                    pieces.append(marker)
            for a, b in (zip(points[:-1], points[1:]) if representation != "waypoints" else ()):
                delta = b - a
                length = float(np.linalg.norm(delta))
                if length <= 1e-9:
                    continue
                key = tuple(sorted((tuple(a), tuple(b))))
                if key in seen_segments:
                    continue
                seen_segments.add(key)
                # Marker geometry covers the short trimmed ends.
                trim = min(0.25, length / 4.0) if (
                    representation == "both" and waypoint_radius_mm > tube_radius_mm
                    and np.hypot(tube_radius_mm, min(0.25, length / 4.0)) < waypoint_radius_mm
                ) else 0.0
                offset = (trim / length) * delta
                pieces.append(trimesh.creation.cylinder(
                    radius=tube_radius_mm, sections=16,
                    segment=np.array([a + offset, b - offset]),
                ))
    if not pieces:
        raise ValueError('No spray path geometry to export — generate a path first.')
    trimesh.util.concatenate(pieces).export(filepath)
