"""Generate spray-paint passes on a named mesh region face.

Public API
----------
generate_adaptive_grid_route(...)  Adaptive H×V intersection-grid route
generate_face_grid_route(...)      Adaptive shadow-projection (single direction)
generate_conform_route(...)        Conform: tilted-basis planes + trimesh intersection
get_face_grid_plane_corners(...)   4 corners of the tilted spray plane for visualisation
"""
from __future__ import annotations

import numpy as np
import trimesh

from app.path import connector as _connector
from app.path.local_normals import _query_for as _prox_query
from app.path.local_normals import build_tcp_frames, interpolate_normals
from app.path.path_model import Connection, PaintPass, PaintRoute
from app.path.resampler import prune_collinear, rdp_simplify, resample_arc
from app.path.stitcher import stitch_segments as _stitch_segs


def _batch_normals_tangents(passes: list, mesh, mean_n: np.ndarray) -> None:
    """One BVH call for all waypoints; assign normals + tangent back per pass."""
    if not passes:
        return
    counts  = [len(p.points) for p in passes]
    all_pts = np.vstack([p.points for p in passes])
    all_n   = interpolate_normals(all_pts, mesh)
    flip    = all_n @ mean_n < 0
    all_n[flip] = -all_n[flip]
    idx = 0
    for p, n_pts in zip(passes, counts):
        local_n   = all_n[idx:idx + n_pts]
        p.normals = local_n
        p.tangent = build_tcp_frames(p.points, local_n)
        idx += n_pts


def compute_route_normals(route, mesh) -> None:
    """Compute per-waypoint normals on demand; no-op if already computed or no passes."""
    passes = [p for p in route.passes if p.normals is None and len(p.points) > 0]
    if passes:
        _batch_normals_tangents(passes, mesh, route.spray_normal)


def _clip_inside(passes: list, mesh, mean_n: np.ndarray, standoff_mm: float) -> None:
    """Push any waypoint that penetrates the mesh outward to surface + standoff."""
    if not passes:
        return
    counts  = [len(p.points) for p in passes]
    all_pts = np.vstack([p.points for p in passes])
    closest, _, tri_ids = _prox_query(mesh).on_surface(all_pts)
    face_n  = mesh.face_normals[tri_ids]
    # signed distance along local face normal: negative → inside mesh
    signed  = np.einsum('ij,ij->i', all_pts - closest, face_n)
    inside  = signed < 0
    if inside.any():
        all_pts[inside] = closest[inside] + standoff_mm * mean_n
    idx = 0
    for p, n in zip(passes, counts):
        p.points = all_pts[idx:idx + n].copy()
        idx += n


def _axes(up_axis: int) -> tuple[int, int, int]:
    fwd   = (up_axis + 1) % 3
    right = (up_axis + 2) % 3
    return up_axis, fwd, right


def _resolve_face_map(up_axis: int) -> dict[str, tuple[int, int]]:
    up, fwd, right = _axes(up_axis)
    return {
        'TOP':    (up,    +1),
        'BOTTOM': (up,    -1),
        'FRONT':  (fwd,  +1),
        'REAR':   (fwd,  -1),
        'RIGHT':  (right, +1),
        'LEFT':   (right, -1),
    }


def _get_basis_faces(region: str, face_indices: np.ndarray,
                     mesh, up_axis: int, *, normal_field=None) -> np.ndarray:
    """Return forward-facing subset of face_indices for basis computation.

    For named regions, prefers well-aligned faces (dot > 0.5, within 60° of
    canonical) so the mean normal isn't diluted by boundary faces whose
    normals point mostly in an adjacent direction.  Falls back progressively
    to any forward-facing face, then to all face_indices.
    """
    normal_field = mesh.face_normals if normal_field is None else normal_field
    face_map = _resolve_face_map(up_axis)
    if region in face_map:
        face_axis, face_sign = face_map[region]
        proj = normal_field[face_indices, face_axis] * face_sign
        for threshold in (0.5, 0.0):
            result = face_indices[proj > threshold]
            if len(result) > 0:
                return result
        return face_indices
    # Combined region — hemisphere filter from mean normal
    mean_n = normal_field[face_indices].mean(axis=0)
    n = np.linalg.norm(mean_n)
    if n > 1e-9:
        mask = normal_field[face_indices] @ (mean_n / n) >= 0.0
        result = face_indices[mask]
        return result if mask.any() else face_indices
    return face_indices



# ---------------------------------------------------------------------------
# Surface-tilt basis
# ---------------------------------------------------------------------------

def _compute_surface_basis(
    face_indices: np.ndarray,
    mesh: trimesh.Trimesh,
    up_axis: int,
    *, normal_field=None,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return (mean_normal, pass_vec, step_vec) orthonormal basis.

    mean_normal — outward unit normal of the surface (plane tilts to match it)
    pass_vec    — left-right direction across the spray plane (along passes)
    step_vec    — step direction (advances between rows)
    """
    normal_field = mesh.face_normals if normal_field is None else normal_field
    normals = normal_field[face_indices]
    mean_n = normals.mean(axis=0)
    n_len = np.linalg.norm(mean_n)
    if n_len < 1e-9:
        mean_n = np.zeros(3, dtype=float)
        mean_n[up_axis] = 1.0
    else:
        mean_n = mean_n / n_len

    # pass_vec: horizontal direction in the spray plane, derived from global up
    up_vec = np.zeros(3, dtype=float)
    up_vec[up_axis] = 1.0
    pass_vec = np.cross(mean_n, up_vec)
    pv_len = np.linalg.norm(pass_vec)
    if pv_len < 1e-9:
        # Normal is nearly parallel to up — try forward axis
        fwd_vec = np.zeros(3, dtype=float)
        fwd_vec[(up_axis + 1) % 3] = 1.0
        pass_vec = np.cross(mean_n, fwd_vec)
        pv_len = np.linalg.norm(pass_vec)
        if pv_len < 1e-9:
            # Completely degenerate — use lateral axis as final fallback
            pass_vec = np.zeros(3, dtype=float)
            pass_vec[(up_axis + 2) % 3] = 1.0
            pv_len = 1.0
    pass_vec = pass_vec / pv_len

    # step_vec: perpendicular to both normal and pass_vec (the step direction)
    step_vec = np.cross(pass_vec, mean_n)
    step_vec = step_vec / np.linalg.norm(step_vec)

    return mean_n, pass_vec, step_vec


# ---------------------------------------------------------------------------
# Public API
# ---------------------------------------------------------------------------

def generate_face_grid_route(
    region: str,
    face_indices: np.ndarray,
    mesh: trimesh.Trimesh,
    up_axis: int,
    spray_width_mm: float,
    direction_offset: int = 0,
    waypoint_spacing_mm: float = 0.0,
    standoff_mm: float = 0.0,
    direction: str = 'horizontal',
) -> PaintRoute:
    """Return a PaintRoute of surface-tilted parallel passes.

    Computes the mean face normal of face_indices, builds an orthonormal
    spray-plane basis (mean_normal, pass_vec, step_vec), then for each row
    shadow-projects the outermost vertex depth along mean_normal so paths sit
    on the actual tilted surface.  Standoff lifts paths outward from there.
    """
    basis_faces = _get_basis_faces(region, face_indices, mesh, up_axis)
    mean_n, pass_vec, step_vec = _compute_surface_basis(basis_faces, mesh, up_axis)
    if direction == 'vertical':
        pass_vec, step_vec = step_vec, pass_vec

    verts      = mesh.vertices[mesh.faces[basis_faces].ravel()]
    all_verts  = mesh.vertices[mesh.faces[face_indices].ravel()]
    # Extent from all assigned faces; depth sampling from forward-facing basis_faces only.
    step_min        = float((all_verts @ step_vec).min())
    step_max        = float((all_verts @ step_vec).max())
    global_pass_min = float((all_verts @ pass_vec).min())
    global_pass_max = float((all_verts @ pass_vec).max())
    global_depth    = float((verts @ mean_n).max())

    band_half = spray_width_mm * 2.0
    step_proj = verts @ step_vec   # basis_faces only — for depth band sampling

    span      = step_max - step_min
    n_passes  = max(1, round(span / spray_width_mm))
    _step     = span / n_passes
    first     = step_min + _step / 2.0
    step_positions = [float(first + i * _step) for i in range(n_passes)]

    all_passes: list[PaintPass] = []
    for local_idx, step_pos in enumerate(step_positions):
        pass_id    = local_idx
        is_forward = ((pass_id + direction_offset) % 2 == 0)

        in_band    = np.abs(step_proj - step_pos) <= band_half
        band_verts = verts[in_band]
        row_depth  = float((band_verts @ mean_n).max()) if len(band_verts) > 0 else global_depth

        row_face_pos = row_depth + standoff_mm
        pt_a = row_face_pos * mean_n + global_pass_min * pass_vec + step_pos * step_vec
        pt_b = row_face_pos * mean_n + global_pass_max * pass_vec + step_pos * step_vec

        pts = np.array([pt_a, pt_b], dtype=float)
        if not is_forward:
            pts = pts[::-1].copy()

        if waypoint_spacing_mm > 0:
            pts = resample_arc(pts, waypoint_spacing_mm)

        all_passes.append(PaintPass(
            id=pass_id,
            region_id=region,
            direction=direction,
            points=pts,
            is_forward=is_forward,
            sub_index=0,
            slice_position=float(step_pos),
        ))

    connections: list[Connection] = []
    for i in range(len(all_passes) - 1):
        conn_pts = np.array([
            all_passes[i].points[-1].copy(),
            all_passes[i + 1].points[0].copy(),
        ], dtype=float)
        if waypoint_spacing_mm > 0:
            conn_pts = resample_arc(conn_pts, waypoint_spacing_mm)
        connections.append(Connection(
            id=i,
            from_pass_id=all_passes[i].id,
            to_pass_id=all_passes[i + 1].id,
            points=conn_pts,
            is_air_move=False,
        ))

    total_length = sum(
        float(np.sum(np.linalg.norm(np.diff(p.points, axis=0), axis=1)))
        for p in all_passes if len(p.points) >= 2
    )

    return PaintRoute(
        region_id=region,
        passes=all_passes,
        connections=connections,
        unit='mm',
        spacing_mm=spray_width_mm,
        total_passes=len(all_passes),
        total_length_mm=total_length,
        spray_normal=mean_n.copy(),
    )


# ---------------------------------------------------------------------------
# Conform route — tilted-basis planes + trimesh intersection + uniform standoff
# ---------------------------------------------------------------------------

_RDP_EPS        = 0.3    # mm — same as generator.py
_MIN_PASS_FRAC  = 0.10
_MIN_PASS_ABS   = 5.0    # mm
_MAX_ANGLE_DEV  = 65.0   # degrees
_MAX_SUB_LEVEL  = 6


def _filter_chains(chains: list[np.ndarray], spray_width_mm: float) -> list[np.ndarray]:
    if not chains:
        return chains
    lengths = [float(np.sum(np.linalg.norm(np.diff(c, axis=0), axis=1))) for c in chains]
    order = sorted(range(len(chains)), key=lambda i: lengths[i], reverse=True)
    chains = [chains[i] for i in order]
    lengths = [lengths[i] for i in order]
    min_len = max(spray_width_mm * _MIN_PASS_FRAC, _MIN_PASS_ABS)
    cos_lim = np.cos(np.radians(_MAX_ANGLE_DEV))
    pdir = chains[0][-1] - chains[0][0]
    pn = np.linalg.norm(pdir)
    primary_dir = pdir / pn if pn > 1e-9 else np.array([1., 0., 0.])
    kept = [chains[0]]
    for c, arc in zip(chains[1:], lengths[1:]):
        if arc < min_len:
            continue
        d = c[-1] - c[0]
        dn = np.linalg.norm(d)
        if dn > 1e-9 and abs(np.dot(d / dn, primary_dir)) < cos_lim:
            continue
        kept.append(c)
    return kept[:_MAX_SUB_LEVEL]


def generate_conform_route(
    region: str,
    face_indices: np.ndarray,
    mesh: trimesh.Trimesh,
    up_axis: int,
    spray_width_mm: float,
    direction_offset: int = 0,
    waypoint_spacing_mm: float = 0.0,
    standoff_mm: float = 0.0,
    direction: str = 'horizontal',
) -> PaintRoute:
    """Conform toolpath: tilted-basis cutting planes + trimesh intersection.

    Uses Adaptive's mean-normal basis so planes are perpendicular to the
    surface step direction (correct arc-length spacing on tilted surfaces).
    Intersects the actual mesh for exact surface-following geometry.
    Standoff applied uniformly via mean_n — no per-waypoint nearest-face snap.
    """
    if len(face_indices) == 0:
        raise ValueError(f"Conform: region '{region}' has no faces.")

    basis_faces = _get_basis_faces(region, face_indices, mesh, up_axis)
    mean_n, pass_vec, step_vec = _compute_surface_basis(basis_faces, mesh, up_axis)
    if direction == 'vertical':
        pass_vec, step_vec = step_vec, pass_vec

    all_verts = mesh.vertices[mesh.faces[face_indices].ravel()]
    step_min = float((all_verts @ step_vec).min()) - 0.001
    step_max = float((all_verts @ step_vec).max()) + 0.001
    span = step_max - step_min
    n_planes = max(1, round(span / spray_width_mm))
    _step = span / n_planes
    first = step_min + _step / 2.0
    step_positions = [float(first + i * _step) for i in range(n_planes)]

    _fmap = _resolve_face_map(up_axis)
    _seg_filter: tuple[int, int] | None = _fmap.get(region)  # (axis, sign) or None

    all_passes: list[PaintPass] = []
    pass_id = 0
    visible_count = 0  # drives boustrophedon; skipped planes don't count

    for step_pos in step_positions:
        result = trimesh.intersections.mesh_plane(
            mesh,
            plane_normal=step_vec,
            plane_origin=step_pos * step_vec,
            return_faces=True,
        )
        if result is None:
            continue
        segments, seg_face_ids = result
        if segments is None or len(segments) == 0:
            continue

        if _seg_filter is not None:
            _fa, _fs = _seg_filter
            mask = mesh.face_normals[seg_face_ids, _fa] * _fs > 0.0
        else:
            mask = mesh.face_normals[seg_face_ids] @ mean_n >= 0.0
        segments = segments[mask]
        if len(segments) == 0:
            continue

        lens = np.linalg.norm(segments[:, 1, :] - segments[:, 0, :], axis=1)
        segments = segments[lens > 1e-12]
        if len(segments) == 0:
            continue

        chains = _stitch_segs(segments)
        chains = _filter_chains(chains, spray_width_mm)

        is_forward = (visible_count + direction_offset) % 2 == 0
        visible_count += 1

        for sub_idx, chain in enumerate(chains):
            pts = chain if is_forward else chain[::-1].copy()
            pts = rdp_simplify(pts, _RDP_EPS)
            if len(pts) < 2:
                continue
            if standoff_mm > 0.0:
                pts = pts + standoff_mm * mean_n
            if waypoint_spacing_mm > 0 and len(pts) >= 2:
                pts = resample_arc(pts, waypoint_spacing_mm)
            pts = prune_collinear(pts)
            all_passes.append(PaintPass(
                id=pass_id, region_id=region, direction=direction,
                points=pts, is_forward=is_forward, sub_index=sub_idx,
                slice_position=float(step_pos),
            ))
            pass_id += 1

    connections: list[Connection] = []
    for i in range(len(all_passes) - 1):
        conn_pts = np.array([
            all_passes[i].points[-1].copy(),
            all_passes[i + 1].points[0].copy(),
        ], dtype=float)
        if waypoint_spacing_mm > 0:
            conn_pts = resample_arc(conn_pts, waypoint_spacing_mm)
        connections.append(Connection(
            id=i, from_pass_id=all_passes[i].id,
            to_pass_id=all_passes[i + 1].id,
            points=conn_pts, is_air_move=False,
        ))

    total_length = sum(
        float(np.sum(np.linalg.norm(np.diff(p.points, axis=0), axis=1)))
        for p in all_passes if len(p.points) >= 2
    )
    return PaintRoute(
        region_id=region, passes=all_passes, connections=connections,
        unit='mm', spacing_mm=spray_width_mm,
        total_passes=len(all_passes), total_length_mm=total_length,
        spray_normal=mean_n.copy(),
    )


def generate_adaptive_grid_route(
    region: str,
    face_indices: np.ndarray,
    mesh: trimesh.Trimesh,
    up_axis: int,
    spray_width_mm: float,
    direction_offset: int = 0,
    waypoint_spacing_mm: float = 0.0,
    standoff_mm: float = 0.0,
    direction: str = 'horizontal',
) -> tuple[PaintRoute, np.ndarray]:
    """H×V intersection-grid adaptive route.

    Runs H and V grids internally, samples actual surface depth at every
    (row, col) intersection, and builds passes as polylines through those
    waypoints.  Returns (route, grid_pts) where grid_pts shape is (n_h, n_v, 3)
    — used by the viewer for the curved red grid replacing the flat spray plane.
    """
    basis_faces = _get_basis_faces(region, face_indices, mesh, up_axis)
    mean_n, pass_vec, step_vec = _compute_surface_basis(basis_faces, mesh, up_axis)
    # Always build in H-basis; direction swap handled when emitting passes.

    # Include boundary faces the classifier assigned to adjacent regions
    # (e.g. FRONT-leaning faces on the LEFT surface) so the grid extent
    # covers the full visible surface.  Use the canonical axis for named
    # regions — hemisphere around mean_n lets opposite-side faces through
    # when mean_n is tilted by surface curvature.
    _fmap_adp = _resolve_face_map(up_axis)
    if region in _fmap_adp:
        _fa_adp, _fs_adp = _fmap_adp[region]
        fwd_face_ids = np.where(mesh.face_normals[:, _fa_adp] * _fs_adp > 0.0)[0]
    else:
        fwd_face_ids = np.where(mesh.face_normals @ mean_n >= 0.0)[0]
    fwd_verts    = mesh.vertices[mesh.faces[fwd_face_ids].ravel()]
    verts        = mesh.vertices[mesh.faces[basis_faces].ravel()]
    global_depth = float((fwd_verts @ mean_n).max())

    # Extent and depth sampling from all forward-hemisphere faces.
    pass_min = float((fwd_verts @ pass_vec).min())
    pass_max = float((fwd_verts @ pass_vec).max())
    step_min = float((fwd_verts @ step_vec).min())
    step_max = float((fwd_verts @ step_vec).max())

    # Projections for per-cell depth sampling — forward-hemisphere faces.
    pass_proj = fwd_verts @ pass_vec
    step_proj = fwd_verts @ step_vec

    band_half = spray_width_mm * 2.0

    def _positions(lo, hi):
        span = hi - lo
        n = max(1, round(span / spray_width_mm))
        step = span / n
        first = lo + step / 2.0
        return [float(first + i * step) for i in range(n)]

    h_steps = _positions(step_min, step_max)   # rows  — along step_vec
    v_steps = _positions(pass_min, pass_max)   # cols  — along pass_vec
    n_h, n_v = len(h_steps), len(v_steps)

    # Sample surface depth at every (row i, col j) grid intersection.
    # Precompute the row mask once per H row to avoid O(N*M*V) fully recomputed work.
    fwd_n     = fwd_verts @ mean_n   # depth projection for all forward-hemisphere verts
    grid_pts = np.empty((n_h, n_v, 3), dtype=float)
    for i, s in enumerate(h_steps):
        in_row    = np.abs(step_proj - s) <= band_half
        row_pass  = pass_proj[in_row]
        row_n     = fwd_n[in_row] if in_row.any() else None
        row_depth = float(row_n.max()) if row_n is not None else global_depth
        for j, p in enumerate(v_steps):
            if row_n is not None:
                in_col = np.abs(row_pass - p) <= band_half
                depth  = float(row_n[in_col].max()) if in_col.any() else row_depth
            else:
                depth = global_depth
            grid_pts[i, j] = (depth + standoff_mm) * mean_n + p * pass_vec + s * step_vec

    def _resample_anchored(pts: np.ndarray, spacing: float) -> np.ndarray:
        """Resample between each consecutive pair of grid intersection points,
        preserving the intersections themselves as mandatory waypoints."""
        if spacing <= 0 or len(pts) < 2:
            return pts
        out = [pts[0]]
        for k in range(len(pts) - 1):
            seg = resample_arc(pts[k:k + 2], spacing)
            out.extend(seg[1:])   # seg[0] already in out; seg[-1] = pts[k+1]
        return np.array(out, dtype=float)

    # Build toolpath passes for the selected direction.
    all_passes: list[PaintPass] = []
    if direction == 'horizontal':
        for i, s in enumerate(h_steps):
            is_forward = ((i + direction_offset) % 2 == 0)
            pts = grid_pts[i].copy()
            if not is_forward:
                pts = pts[::-1].copy()
            pts = _resample_anchored(pts, waypoint_spacing_mm)
            all_passes.append(PaintPass(
                id=i, region_id=region, direction=direction,
                points=pts, is_forward=is_forward, sub_index=0,
                slice_position=float(s),
            ))
    else:  # vertical
        for j, p in enumerate(v_steps):
            is_forward = ((j + direction_offset) % 2 == 0)
            pts = grid_pts[:, j].copy()
            if not is_forward:
                pts = pts[::-1].copy()
            pts = _resample_anchored(pts, waypoint_spacing_mm)
            all_passes.append(PaintPass(
                id=j, region_id=region, direction=direction,
                points=pts, is_forward=is_forward, sub_index=0,
                slice_position=float(p),
            ))

    connections: list[Connection] = []
    for i in range(len(all_passes) - 1):
        conn_pts = np.array([
            all_passes[i].points[-1].copy(),
            all_passes[i + 1].points[0].copy(),
        ], dtype=float)
        if waypoint_spacing_mm > 0:
            conn_pts = resample_arc(conn_pts, waypoint_spacing_mm)
        connections.append(Connection(
            id=i, from_pass_id=all_passes[i].id,
            to_pass_id=all_passes[i + 1].id,
            points=conn_pts, is_air_move=False,
        ))

    total_length = sum(
        float(np.sum(np.linalg.norm(np.diff(p.points, axis=0), axis=1)))
        for p in all_passes if len(p.points) >= 2
    )

    return PaintRoute(
        region_id=region, passes=all_passes, connections=connections,
        unit='mm', spacing_mm=spray_width_mm, total_passes=len(all_passes),
        total_length_mm=total_length, spray_normal=mean_n.copy(),
    ), grid_pts


def get_face_grid_plane_corners(
    region: str,
    face_indices: np.ndarray,
    mesh: trimesh.Trimesh,
    up_axis: int,
    standoff_mm: float = 0.0,
) -> np.ndarray:
    """Return (4, 3) corners of the tilted spray plane for visualization.

    The plane normal is derived from the mean face normal of face_indices so
    the visualised plane automatically tilts to match the actual surface.
    Depth is the outermost vertex projected along mean_normal, then lifted by
    standoff_mm.  Extent comes from face_indices vertices.
    """
    basis_faces = _get_basis_faces(region, face_indices, mesh, up_axis)
    mean_n, pass_vec, step_vec = _compute_surface_basis(basis_faces, mesh, up_axis)

    verts     = mesh.vertices[mesh.faces[basis_faces].ravel()]
    all_verts = mesh.vertices[mesh.faces[face_indices].ravel()]

    # For named regions: flat canonical quad (same axis logic as the bbox
    # face highlight) guarantees the plane sits on the correct side even
    # when mean_n is tilted.  Tilted corners via pass_vec/step_vec place
    # corners on the opposite side of the model when mean_n leans far from
    # the canonical direction — don't use them for positioning here.
    _fmap = _resolve_face_map(up_axis)
    if region in _fmap:
        face_axis, face_sign = _fmap[region]
        other_a, other_b = [i for i in range(3) if i != face_axis]
        outer = float((verts[:, face_axis] * face_sign).max()) + standoff_mm
        depth_coord = outer * face_sign
        corners = np.zeros((4, 3), dtype=float)
        corners[:, face_axis] = depth_coord
        corners[0, other_a] = float(all_verts[:, other_a].min())
        corners[0, other_b] = float(all_verts[:, other_b].min())
        corners[1, other_a] = float(all_verts[:, other_a].max())
        corners[1, other_b] = float(all_verts[:, other_b].min())
        corners[2, other_a] = float(all_verts[:, other_a].max())
        corners[2, other_b] = float(all_verts[:, other_b].max())
        corners[3, other_a] = float(all_verts[:, other_a].min())
        corners[3, other_b] = float(all_verts[:, other_b].max())
        return corners

    # Combined region: use tilted basis (mean_n may be reliable here)
    pass_min = float((all_verts @ pass_vec).min())
    pass_max = float((all_verts @ pass_vec).max())
    step_min = float((all_verts @ step_vec).min())
    step_max = float((all_verts @ step_vec).max())
    face_depth = float((verts @ mean_n).max()) + standoff_mm
    pc = (pass_min + pass_max) / 2.0
    sc = (step_min + step_max) / 2.0
    centre = face_depth * mean_n + pc * pass_vec + sc * step_vec
    dp = (pass_max - pass_min) / 2.0
    ds = (step_max - step_min) / 2.0
    return np.array([
        centre - dp * pass_vec - ds * step_vec,
        centre + dp * pass_vec - ds * step_vec,
        centre + dp * pass_vec + ds * step_vec,
        centre - dp * pass_vec + ds * step_vec,
    ], dtype=float)

