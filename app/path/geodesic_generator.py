"""Geodesic iso-contour toolpath generation for Mesh Surface mode.

Replaces the slice-plane approach for Mesh Surface mode when a robot profile
is active. Uses potpourri3d heat-method distance field to guarantee even
surface-distance pitch regardless of face angle.

Pipeline:
  submesh → seed verts → geodesic dist field → iso-contour segments
  → stitch_segments (reused) → resample → per-point normals → PaintRoute
"""
from __future__ import annotations

import logging

import numpy as np
import trimesh

from app.mesh.preprocessor import MeshData
from app.path import connector as _connector
from app.path import stitcher as _stitcher
from app.path.path_model import PaintPass, PaintRoute
from app.path.resampler import prune_collinear, rdp_simplify, resample_arc
from app.robot.robot_profile import RobotProfile

_log = logging.getLogger(__name__)
_RDP_EPSILON = 0.3


def _find_seed_vertices(
    sub_mesh: trimesh.Trimesh,
    sweep_axis: int,
    step: float,
) -> np.ndarray:
    """Vertices within step/4 of each connected component's own minimum
    coordinate along sweep_axis.

    A region's sub-mesh is often fragmented into many disconnected pieces
    (ribs, separate panels the classifier grouped together). Heat can't
    propagate across a disconnection, so seeding only near the mesh's
    global minimum leaves every other component with no seed at all —
    those pieces never reach the target iso-distance and are silently
    missing from the output. Seeding every component near its own local
    minimum guarantees each one gets a valid distance field.
    compute_distance_multisource already accepts an arbitrary-length seed
    list, so this is a drop-in replacement.
    """
    coords = sub_mesh.vertices[:, sweep_axis]
    labels = trimesh.graph.connected_component_labels(
        sub_mesh.edges_unique, node_count=len(sub_mesh.vertices))

    seeds = []
    for label in np.unique(labels):
        comp_idx = np.where(labels == label)[0]
        comp_coords = coords[comp_idx]
        threshold = comp_coords.min() + step * 0.25
        local = comp_idx[comp_coords <= threshold]
        if len(local) == 0:
            local = comp_idx[[int(np.argmin(comp_coords))]]
        seeds.append(local)
    return np.concatenate(seeds)


def _isocontour(
    mesh: trimesh.Trimesh,
    dist: np.ndarray,          # per-vertex scalar (geodesic distance)
    level: float,
) -> np.ndarray | None:
    """Marching-triangles iso-contour at `level`.

    Returns (K, 2, 3) segments or None if no crossing found.
    Identical output shape to slice_region() so stitch_segments() is reused.
    """
    faces = mesh.faces            # (F, 3)
    verts = mesh.vertices         # (V, 3)
    d = dist[faces]               # (F, 3) — scalar at each face vertex

    # Which faces cross the level? At least one vertex above AND one below.
    above = d > level             # (F, 3)
    n_above = above.sum(axis=1)   # (F,)
    crossing = (n_above > 0) & (n_above < 3)

    if not crossing.any():
        return None

    cf = faces[crossing]          # (K, 3)
    cd = d[crossing]              # (K, 3)

    segments = []
    for tri, scalars in zip(cf, cd):
        pts_on_edge = []
        for i in range(3):
            j = (i + 1) % 3
            a, b = scalars[i], scalars[j]
            if (a - level) * (b - level) < 0:
                t = (level - a) / (b - a)
                pt = verts[tri[i]] + t * (verts[tri[j]] - verts[tri[i]])
                pts_on_edge.append(pt)
        if len(pts_on_edge) == 2:
            segments.append(pts_on_edge)

    if not segments:
        return None
    return np.array(segments, dtype=float)   # (K, 2, 3)



def _per_point_normals(
    sub_mesh: trimesh.Trimesh,
    region_face_indices: np.ndarray,
    mesh_data: MeshData,
    pts: np.ndarray,
) -> np.ndarray:
    """Per-waypoint surface normal via nearest face on the submesh.

    sub_mesh.faces[i] corresponds to mesh_data face region_face_indices[i],
    so we can look up the original face normal for correct orientation.
    """
    if len(pts) == 0:
        return np.zeros((0, 3), dtype=float)
    _, _, face_ids = trimesh.proximity.closest_point(sub_mesh, pts)
    # face_ids are indices into sub_mesh.faces; map back to original mesh
    original_ids = region_face_indices[face_ids]
    normals = mesh_data.face_normals[original_ids].copy()
    # Normalise (face_normals should already be unit, but be safe)
    norms = np.linalg.norm(normals, axis=1, keepdims=True)
    norms = np.where(norms < 1e-9, 1.0, norms)
    return normals / norms


def generate_geodesic_route(
    mesh_data: MeshData,
    region_face_indices: np.ndarray,
    region_id: str,
    spray_width_mm: float,
    robot_profile: RobotProfile,
    waypoint_spacing_mm: float = 0.0,
    direction: str = 'horizontal',
) -> PaintRoute:
    """Generate a geodesic iso-contour toolpath for the given region."""
    try:
        import potpourri3d as pp3d
    except ImportError as exc:
        raise ImportError(
            'potpourri3d is required for geodesic path generation. '
            'Install it with: pip install potpourri3d'
        ) from exc

    if len(region_face_indices) == 0:
        raise ValueError(f"Region '{region_id}' has no classified triangles.")

    # Geodesic solver is impractical on very large regions — fall back to slicer.
    # ponytail: 200k face cap; lower if solver is still slow on target hardware.
    _MAX_GEODESIC_FACES = 200_000
    if len(region_face_indices) > _MAX_GEODESIC_FACES:
        _log.info('geodesic: region %s has %d faces > %d cap, using slicer fallback',
                  region_id, len(region_face_indices), _MAX_GEODESIC_FACES)
        from app.path import generator as _gen
        return _gen.generate_route(
            mesh_data, region_id, region_face_indices,
            spray_width_mm, waypoint_spacing_mm, direction,
        )

    # Build submesh — compact to referenced vertices only.
    # potpourri3d requires no unreferenced vertices; full.vertices with a face
    # subset crashes with GC_SAFETY_ASSERT.
    full = mesh_data.trimesh_mesh
    region_faces  = full.faces[region_face_indices]
    used_verts    = np.unique(region_faces)
    vert_map      = np.full(len(full.vertices), -1, dtype=np.int64)
    vert_map[used_verts] = np.arange(len(used_verts), dtype=np.int64)
    sub_mesh = trimesh.Trimesh(
        vertices=full.vertices[used_verts],
        faces=vert_map[region_faces],
        process=False,
    )

    # Determine sweep axis — same logic as slicer.compute_slice_config
    up = mesh_data.up_axis
    fwd = (up + 1) % 3
    mean_n = np.abs(mesh_data.face_normals[region_face_indices]).mean(axis=0)
    if region_id in ('TOP', 'BOTTOM'):
        sweep_axis = fwd
    elif region_id in ('FRONT', 'REAR', 'LEFT', 'RIGHT'):
        sweep_axis = up
    else:
        dominant = int(np.argmax(mean_n))
        sweep_axis = fwd if dominant == up else up
    if direction == 'vertical':
        fn_axis = int(np.argmax(mean_n))
        sweep_axis = 3 - fn_axis - sweep_axis

    # Step = spray width × 0.85 × (1 - overlap%)
    step = spray_width_mm * 0.85 * (1.0 - robot_profile.overlap_factor_pct / 100.0)
    step = max(step, 1.0)  # guard against zero/negative

    # Geodesic distance field from seed edge
    seed_verts = _find_seed_vertices(sub_mesh, sweep_axis, step)
    _log.debug('geodesic: region=%s  seed_verts=%d', region_id, len(seed_verts))

    solver = pp3d.MeshHeatMethodDistanceSolver(sub_mesh.vertices, sub_mesh.faces)
    dist = solver.compute_distance_multisource(seed_verts.tolist())

    finite = dist[np.isfinite(dist)]
    d_max = float(finite.max()) if len(finite) else 0.0
    dist = np.where(np.isfinite(dist), dist, d_max)

    if d_max < step / 2.0:
        pass_levels = np.array([max(d_max / 2.0, 1e-3)])
    else:
        pass_levels = np.arange(step / 2.0, d_max, step)
    _log.debug('geodesic: %d pass levels over %.1f mm', len(pass_levels), d_max)

    all_passes: list[PaintPass] = []
    pass_id = 0

    for i, level in enumerate(pass_levels):
        segments = _isocontour(sub_mesh, dist, float(level))
        if segments is None:
            continue
        polylines = _stitcher.stitch_segments(segments)
        if not polylines:
            continue

        # Sort by arc length — longest first (reuse _filter_polylines concept)
        lengths = [float(np.sum(np.linalg.norm(np.diff(np.asarray(p), axis=0), axis=1))) for p in polylines]
        order = sorted(range(len(polylines)), key=lambda k: lengths[k], reverse=True)
        polylines = [polylines[k] for k in order]

        is_forward = (i % 2 == 0)

        for sub_idx, poly in enumerate(polylines):
            if len(poly) < 2:
                continue
            pts = np.asarray(poly, dtype=float)
            if not is_forward:
                pts = pts[::-1].copy()
            pts = rdp_simplify(pts, _RDP_EPSILON)
            if waypoint_spacing_mm > 0 and len(pts) >= 2:
                pts = resample_arc(pts, waypoint_spacing_mm)
            pts = prune_collinear(pts)
            if len(pts) < 2:
                continue
            normals = _per_point_normals(sub_mesh, region_face_indices, mesh_data, pts)
            all_passes.append(PaintPass(
                id=pass_id,
                region_id=region_id,
                direction=direction,
                points=pts,
                is_forward=is_forward,
                sub_index=sub_idx,
                slice_position=float(level),
                normals=normals,
            ))
            pass_id += 1

    if not all_passes:
        _log.warning('geodesic: region %s produced 0 passes', region_id)

    connections = _connector.connect_passes(
        all_passes,
        spray_width_mm=spray_width_mm,
        waypoint_spacing_mm=waypoint_spacing_mm,
    )

    total_length = sum(
        float(np.sum(np.linalg.norm(np.diff(p.points, axis=0), axis=1)))
        for p in all_passes if len(p.points) >= 2
    )

    spray_normal = mesh_data.face_normals[region_face_indices].mean(axis=0)
    n = np.linalg.norm(spray_normal)
    spray_normal = spray_normal / n if n > 1e-9 else spray_normal

    return PaintRoute(
        region_id=region_id,
        passes=all_passes,
        connections=connections,
        unit='mm',
        spacing_mm=spray_width_mm,
        total_passes=len(all_passes),
        total_length_mm=total_length,
        spray_normal=spray_normal,
    )
