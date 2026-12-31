"""Export PaintRoute list to neutral JSON for OLP software.

Structure:
  root
  ├── version
  ├── olp_convention        — tool frame mapping guide for any OLP
  ├── generation_params     — software, timestamp, source file, all path settings
  ├── summary               — spray, connector and total travel lengths across routes
  └── routes[]
      ├── region_id, spacing_mm, spray_normal (representative; use pass normals)
      ├── execution_sequence[]  — ordered [{type, id}] for robot program
      ├── passes[]
      │   ├── id, region_id, is_forward, length_mm
      │   ├── start / end      [X, Y, Z]
      │   ├── tcp_waypoints[]  [[X,Y,Z], …]  — positions (raw or resampled)
      │   ├── normals[]        [[NX,NY,NZ], …]  — per-waypoint outward surface normal
      │   └── tangents[]       [[TX,TY,TZ], …]  — TCP X-axis (omitted if not computed)
      └── connections[]
          ├── id, from_pass_id, to_pass_id, length_mm
          ├── start / end
          └── tcp_waypoints[]  [[X,Y,Z], …]

OLP mapping:
  NX/NY/NZ = outward surface normal; gun approach = -N; OLP computes W/P/R.
  TX/TY/TZ = corrected path tangent (TCP X-axis, Noether createTransform).
  passes     → Trigger ON  (spray gun firing)
  connections → Trigger OFF (air travel)
"""
from __future__ import annotations

import json

import numpy as np

from app.export.neutral_geometry import pass_normal
from app.export.transactions import transactional_export
from app.path.path_model import GenerationParams, PaintRoute
from app.spray_speed import DEFAULT_SPRAY_SPEED_MMPM

_OLP_CONVENTION = {
    "unit":              "mm",
    "normal_convention": "outward surface normal — gun approach direction = -NX/-NY/-NZ",
    "tool_frame": (
        "Z = -NX/-NY/-NZ (into surface)  |  "
        "X = TX/TY/TZ (corrected path tangent, Noether createTransform)  |  "
        "Y = cross(Z, X)"
    ),
    "Trigger_ON":  "spray gun firing (pass moves)",
    "Trigger_OFF": "air travel (connection moves)",
    "mapping": {
        "RoboDK_drag_drop": "X Y Z NX NY NZ  (6-col curve import, Utilities > Import Curve)",
        "VisualComponents": "seq_id + X Y Z NX NY NZ TX TY TZ + Trigger + speed_mmpm",
        "DELMIA_APT":       "GOTO/X,Y,Z,-NX,-NY,-NZ with $$ TX= comment per waypoint",
    },
}


class _NumpyEncoder(json.JSONEncoder):
    def default(self, obj):
        if isinstance(obj, np.ndarray):
            return obj.tolist()
        if isinstance(obj, np.integer):
            return int(obj)
        if isinstance(obj, np.floating):
            return float(obj)
        return super().default(obj)


@transactional_export()
def export_route_json(
    routes: list[PaintRoute],
    filepath: str,
    params: GenerationParams | None = None,
) -> None:
    """Export routes to neutral JSON. Always includes all tcp_waypoints."""
    route_data = [_route_to_dict(r, idx, params) for idx, r in enumerate(routes)]
    total_passes = sum(len(r["passes"]) for r in route_data)
    total_connections = sum(len(r["connections"]) for r in route_data)
    spray_length = round(sum(r["spray_length_mm"] for r in route_data), 3)
    connector_length = round(sum(r["connector_length_mm"] for r in route_data), 3)
    regions = sorted({p.region_id for r in routes for p in r.passes})

    gen_block: dict = {}
    if params is not None:
        gen_block = {
            "software":             params.software,
            "source_file":          params.source_file,
            "generated_at":         params.generated_at,
            "path_mode":            params.path_mode,
            "regions":              params.regions,
            "up_axis":              params.up_axis,
            "spray_width_mm":       params.spray_width_mm,
            "standoff_mm":          params.standoff_mm if params.standoff_mm else "off",
            "waypoint_interval_mm": (
                params.waypoint_spacing_mm
                if params.waypoint_spacing_mm
                else "automatic (geometry-based)"
            ),
            "direction":            params.direction,
            "sweep":                params.sweep,
            "paint_speed_mmpm":     params.paint_speed_mmpm or DEFAULT_SPRAY_SPEED_MMPM,
        }

    data = {
        "version":           "2.0",
        "olp_convention":    _OLP_CONVENTION,
        "generation_params": gen_block,
        "summary": {
            "total_routes":      len(routes),
            "total_passes":      total_passes,
            "total_connections": total_connections,
            "total_length_mm":   round(spray_length + connector_length, 3),
            "spray_length_mm":   spray_length,
            "connector_length_mm": connector_length,
            "regions":           regions,
        },
        "routes": route_data,
    }

    with open(filepath, 'w', encoding='utf-8') as f:
        json.dump(data, f, cls=_NumpyEncoder, indent=2)


def _route_to_dict(route: PaintRoute, route_index: int, params=None) -> dict:
    conn_by_from = {c.from_pass_id: c for c in route.connections}

    execution_sequence = []
    for p in route.passes:
        execution_sequence.append({"type": "pass", "id": p.id, "Trigger": "ON"})
        conn = conn_by_from.get(p.id)
        if conn is not None:
            execution_sequence.append({"type": "connection", "id": conn.id, "Trigger": "OFF"})

    sn = route.spray_normal
    spray_normal = [round(float(sn[0]), 6), round(float(sn[1]), 6), round(float(sn[2]), 6)]

    passes = [_pass_to_dict(p, route, params) for p in route.passes]
    connections = [_conn_to_dict(c) for c in route.connections]
    spray_length = round(sum(p["length_mm"] for p in passes), 3)
    connector_length = round(sum(c["length_mm"] for c in connections), 3)

    return {
        "route_index":        route_index,
        "region_id":          route.region_id,
        "unit":               route.unit,
        "spacing_mm":         route.spacing_mm,
        "total_passes":       len(passes),
        "total_length_mm":    round(spray_length + connector_length, 3),
        "spray_length_mm":    spray_length,
        "connector_length_mm": connector_length,
        "spray_normal":       spray_normal,
        "execution_sequence": execution_sequence,
        "passes":             passes,
        "connections":        connections,
    }


def _pass_to_dict(p, route, params) -> dict:
    length = float(np.sum(np.linalg.norm(np.diff(p.points, axis=0), axis=1))) if len(p.points) >= 2 else 0.0
    pts = [[round(v, 4) for v in row] for row in p.points.tolist()]
    normals = [[round(float(v), 6) for v in pass_normal(p, route, params, i)]
               for i in range(len(pts))]
    d = {
        "id":            p.id,
        "Trigger":       "ON",
        "region_id":     p.region_id,
        "is_forward":    p.is_forward,
        "length_mm":     round(length, 3),
        "start":         pts[0] if pts else [],
        "end":           pts[-1] if pts else [],
        "tcp_waypoints": pts,
        "normals":       normals,
    }
    if p.tangent is not None and len(p.tangent) == len(p.points):
        d["tangents"] = [[round(float(v), 6) for v in row] for row in p.tangent.tolist()]
    return d


def _conn_to_dict(c) -> dict:
    length = float(np.sum(np.linalg.norm(np.diff(c.points, axis=0), axis=1))) if len(c.points) >= 2 else 0.0
    pts = [[round(v, 4) for v in row] for row in c.points.tolist()]
    return {
        "id":           c.id,
        "Trigger":      "OFF",
        "from_pass_id": c.from_pass_id,
        "to_pass_id":   c.to_pass_id,
        "length_mm":    round(length, 3),
        "start":        pts[0],
        "end":          pts[-1],
        "tcp_waypoints": pts,
    }
