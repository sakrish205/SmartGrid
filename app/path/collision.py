"""Collision detection for paint routes.

detect_collisions() returns {pass_id: 'collision' | 'near_miss'} using
trimesh.proximity (already installed — no new dep).

Hard collision  — point inside the mesh (mesh.contains, ray-cast) — watertight only
Near miss       — closest surface point < (standoff - nozzle_radius) — sphere model
Open meshes     — auto-detected via mesh.is_watertight; falls back to closest_point only

# ponytail: mesh.contains uses per-point ray casting — O(N*faces).
#           Replace with signed-distance field if performance matters on dense meshes.
"""
from __future__ import annotations

import logging

import numpy as np
import trimesh.proximity as _prox
from trimesh import Trimesh

from app.path.path_model import PaintRoute

_log = logging.getLogger(__name__)



class _RobustDistances:
    """Full-mesh distance query with collapsed faces retained as obstacles.

    Nearest referenced vertex supplies a conservative candidate radius. For
    poorly conditioned triangles, distance to edges minus the altitude is a
    conservative lower bound, not an exact penetration-depth measurement.
    No global monkey-patching of Trimesh or warning suppression.
    """
    def __init__(self, mesh, geometry=None):
        from scipy.spatial import cKDTree

        from app.meshflow.geometry import Geometry
        self.g = geometry if geometry is not None else Geometry(mesh)
        vertices = np.asarray(mesh.vertices, float)[np.unique(mesh.faces)]
        if not len(vertices) or not np.isfinite(vertices).all():
            raise ValueError('Collision check: invalid referenced vertices')
        self.tree = cKDTree(vertices)

    def query(self, points):
        points = np.asarray(points, float)
        if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
            raise ValueError('Collision check: non-finite or invalid waypoints')
        radii = self.tree.query(points)[0]
        result = np.empty(len(points))
        for k,(p,r) in enumerate(zip(points,radii)):
            r = float(r) + self.g.eps*4
            if not np.isfinite(r):
                raise ValueError('Collision check: invalid vertex-distance bound')
            ids = self.g.index.box(p-r,p+r)
            if not len(ids):
                raise ValueError('Collision check: no distance candidates')
            tri = self.g.tri[ids]
            e1,e2 = tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]
            normal = np.cross(e1,e2)
            area2 = np.linalg.norm(normal,axis=1)
            longest = np.sqrt(np.maximum.reduce([np.sum(e1*e1,axis=1),
                np.sum(e2*e2,axis=1),np.sum((e2-e1)**2,axis=1)]))
            regular = (longest>0)&(area2>1e-10*longest**2)
            edge_sq = np.minimum.reduce([self.g._point_segment_sq(p,tri[:,i],tri[:,j])
                                         for i,j in ((0,1),(1,2),(2,0))])
            altitude = np.divide(area2,longest,out=np.zeros_like(area2),where=longest>0)
            dist = np.maximum(0.,np.sqrt(edge_sq)-np.where(regular,0.,altitude))
            if regular.any():
                tr = tri[regular]; nn = normal[regular]/area2[regular,None]
                h = np.einsum('ij,ij->i',p-tr[:,0],nn)
                q = p-h[:,None]*nn
                inside = np.ones(len(tr),dtype=bool)
                for i,j in ((0,1),(1,2),(2,0)):
                    edge = tr[:,j]-tr[:,i]
                    side = np.einsum('ij,ij->i',np.cross(edge,q-tr[:,i]),nn)
                    inside &= side >= -self.g.eps*np.linalg.norm(edge,axis=1)
                dist[regular] = np.minimum(dist[regular],np.where(inside,np.abs(h),np.inf))
            if not np.isfinite(dist).all():
                raise ValueError('Collision check: non-finite triangle distance')
            result[k] = dist.min()
        return result


def _meshflow_geometry_check(routes, mesh, standoff_mm, nozzle_radius_mm):
    """Continuous center-line/clearance check for the Mesh Flow preview.

    The planner's directional exterior certificate is separate. Open shells
    do not support solid inside/outside classification. This is not robot
    link, tool-envelope, orientation, reachability or controller validation.
    Connector warnings are attributed to their preceding pass, as the host
    warning dictionary is keyed by pass ID.
    """
    from app.meshflow.geometry import Geometry
    g = Geometry(mesh)
    flagged = {}; max_depth = 0.; distances = None
    # Legacy process near-miss is a strict less-than test. Do not flag a
    # nominally exact standoff merely because the segment predicate is
    # inclusive. Never reduce the physical nozzle-radius threshold.
    paint_clearance = max(0., standoff_mm-nozzle_radius_mm-g.eps, nozzle_radius_mm)
    def point_dist(pts):
        nonlocal distances
        if distances is None:
            distances = _RobustDistances(mesh,g)
        return distances.query(pts)
    def mark(pid, kind):
        if flagged.get(pid) != 'collision':
            flagged[pid] = kind
    for route in routes:
        for record in [*route.passes,*route.connections]:
            connector = hasattr(record,'from_pass_id')
            pid = record.from_pass_id if connector else record.id
            pts = np.asarray(record.points,float)
            if pts.ndim!=2 or pts.shape[1]!=3 or not len(pts) or not np.isfinite(pts).all():
                raise ValueError('Collision check: invalid motion points')
            threshold = nozzle_radius_mm if connector else paint_clearance
            # With a closed mesh, a polyline can be entirely inside without
            # crossing a face. Once the start is outside, continuous segment
            # checks catch any later penetration. Ambiguity fails closed.
            if g._watertight:
                inside = g.inside(pts[0])
                if inside is None:
                    raise ValueError('Collision check: ambiguous inside/outside classification')
                if inside:
                    mark(pid,'collision')
                    max_depth=max(max_depth,float(point_dist(pts[:1])[0]))
            if len(pts)==1:
                distance = float(point_dist(pts)[0])
                if distance<=g.eps: mark(pid,'collision')
                elif threshold>0 and distance<=threshold: mark(pid,'near_miss')
            for a,b in zip(pts[:-1],pts[1:]):
                length = float(np.linalg.norm(b-a))
                if length<=g.eps:
                    distance=float(point_dist(np.asarray([a,b])).min())
                    # Account conservatively for the short segment interior.
                    distance=max(0.,distance-length)
                    if distance<=g.eps: mark(pid,'collision')
                    elif threshold>0 and distance<=threshold: mark(pid,'near_miss')
                    continue
                if g.segment_clear(a,b,threshold):
                    continue
                if threshold<=g.eps or not g.segment_clear(a,b,0.):
                    mark(pid,'collision')
                else:
                    mark(pid,'near_miss')
    return flagged,max_depth


def detect_collisions(
    routes: list[PaintRoute],
    mesh: Trimesh,
    standoff_mm: float,
    nozzle_radius_mm: float = 0.0,
) -> tuple[dict[int, str], float]:
    """Return ({pass_id: 'collision'|'near_miss'}, max_penetration_mm).

    max_penetration_mm is the deepest inside-point distance to the surface —
    used by the caller to suggest a minimum standoff correction.
    Near-miss threshold = standoff_mm - nozzle_radius_mm (sphere model).
    Hard collision uses mesh.contains — only valid on watertight meshes.
    Open meshes fall back to closest_point-only with the same threshold.
    Mesh Flow previews additionally use continuous segment checks, including
    connectors; other modes retain the legacy waypoint check.
    """
    if not np.isfinite([standoff_mm,nozzle_radius_mm]).all() or min(standoff_mm,nozzle_radius_mm)<0:
        raise ValueError('Collision check: invalid standoff or nozzle radius')
    if any(getattr(r,'_meshflow_diagnostics',None) is not None for r in routes):
        return _meshflow_geometry_check(routes,mesh,standoff_mm,nozzle_radius_mm)

    # Preserve the existing waypoint-based check for other modes. Switch to
    # the robust full-mesh query if the normal Trimesh query becomes unstable.
    robust = None
    def distance_query(points):
        nonlocal robust
        if robust is None:
            try:
                with np.errstate(divide='raise',invalid='raise',over='raise'):
                    _, distances, _ = _prox.closest_point(mesh,points)
                if np.isfinite(distances).all(): return distances
            except (FloatingPointError,RuntimeWarning):
                pass
            robust = _RobustDistances(mesh)
        return robust.query(points)

    flagged: dict[int, str] = {}
    max_depth = 0.0

    is_watertight = mesh.is_watertight
    if not is_watertight:
        _log.info('collision: open mesh — using closest_point fallback (no hard-collision check)')

    # Effective minimum distance: gun sphere must not intrude past this
    effective_min = standoff_mm - nozzle_radius_mm
    skip_hard = (standoff_mm == 0.0) or (not is_watertight)

    _CHUNK = 500   # ponytail: VTK ray-cast overflows C++ stack on large arrays; 500 pts is safe

    for route in routes:
        for p in route.passes:
            pts = np.asarray(p.points,float)
            if not np.isfinite(pts).all():
                raise ValueError('Collision check: non-finite waypoints')
            if len(pts) == 0:
                continue

            if not skip_hard:
                inside = np.zeros(len(pts), dtype=bool)
                for _s in range(0, len(pts), _CHUNK):
                    inside[_s:_s + _CHUNK] = mesh.contains(pts[_s:_s + _CHUNK])

                if inside.any():
                    in_pts = pts[inside]
                    _d_arr = np.empty(len(in_pts))
                    for _s in range(0, len(in_pts), _CHUNK):
                        _d_arr[_s:_s + _CHUNK] = distance_query(in_pts[_s:_s + _CHUNK])
                    depth = float(_d_arr.max())
                    if depth > 0.5:   # ignore surface-grazing false positives
                        flagged[p.id] = 'collision'
                        max_depth = max(max_depth, depth)
                    continue

            if effective_min > 0:
                dists = np.empty(len(pts))
                for _s in range(0, len(pts), _CHUNK):
                    dists[_s:_s + _CHUNK] = distance_query(pts[_s:_s + _CHUNK])
                if (dists < effective_min).any():
                    if p.id not in flagged:
                        flagged[p.id] = 'near_miss'

    return flagged, max_depth


def orientation_changes_deg(route, p) -> np.ndarray:
    """Within-pass geometric rotation using the current OLP frame convention.

    Preserve the normal-only check as well. Invalid frames are flagged, not
    silently accepted. No trajectory coordinates or stored tangents are changed.
    """
    pts = np.asarray(p.points, dtype=float)
    count = len(pts)
    if count < 2:
        return np.empty(0)
    normals = np.tile(np.asarray(route.spray_normal, dtype=float), (count, 1))
    if p.normals is not None:
        supplied = np.asarray(p.normals, dtype=float)
        normals[:min(count, len(supplied))] = supplied[:count]
    lengths = np.linalg.norm(normals, axis=1)
    invalid = ~np.isfinite(normals).all(axis=1) | (lengths <= 1e-9)
    normals[invalid] = [0., 0., 1.]
    z = -normals / np.linalg.norm(normals, axis=1)[:, None]
    diffs = np.diff(pts, axis=0)
    x = np.vstack((diffs, diffs[-1]))
    if p.tangent is not None:
        t = np.asarray(p.tangent, dtype=float)[:count]
        good = np.isfinite(t).all(axis=1) & (np.linalg.norm(t, axis=1) > 1e-6)
        x[np.flatnonzero(good)] = t[good]
    invalid |= ~np.isfinite(x).all(axis=1)
    x[~np.isfinite(x).all(axis=1)] = 0.
    lens = np.linalg.norm(x, axis=1)
    missing = lens <= 1e-6
    ref = np.tile([0., 0., 1.], (count, 1))
    ref[np.abs(z[:, 2]) >= .9] = [1., 0., 0.]
    x[missing] = np.cross(z[missing], ref[missing])
    x /= np.linalg.norm(x, axis=1)[:, None]
    x -= np.sum(x*z, axis=1)[:, None]*z
    parallel = np.linalg.norm(x, axis=1) < 1e-6
    ref[:] = [0., 1., 0.]
    ref[np.abs(z[:, 1]) >= .9] = [1., 0., 0.]
    x[parallel] = np.cross(z[parallel], ref[parallel])
    x /= np.linalg.norm(x, axis=1)[:, None]
    y = np.cross(z, x)
    trace = sum(np.sum(axis[:-1]*axis[1:], axis=1) for axis in (x, y, z))
    full = np.degrees(np.arccos(np.clip((trace-1.)/2., -1., 1.)))
    normal = np.degrees(np.arccos(np.clip(np.sum(z[:-1]*z[1:], axis=1), -1., 1.)))
    result = np.maximum(full, normal)
    result[invalid[:-1] | invalid[1:]] = 180.
    return result


def check_orientation(routes: list[PaintRoute], robot_profile) -> dict[int, str]:
    """Flag within-pass geometric TCP rotation above the configured limit."""
    return {p.id: 'orientation_exceeded' for route in routes for p in route.passes
            if (orientation_changes_deg(route, p) > robot_profile.max_orientation_change_deg).any()}


def detect_overlaps(routes: list[PaintRoute]) -> dict[int, str]:
    """Flag passes from different regions whose points come within spacing_mm/2 of each other.

    Returns {pass_id: 'overlap'}.  Uses a KDTree per region pair — O(N log N).
    Only meaningful when routes contain passes from more than one region_id.
    """
    from scipy.spatial import cKDTree

    # Group passes by region_id (preserved per-pass even in merged routes)
    regions: dict[str, list] = {}
    spacing = 50.0
    for route in routes:
        if route.spacing_mm > 0:
            spacing = route.spacing_mm
        for p in route.passes:
            if len(p.points) > 0:
                regions.setdefault(p.region_id, []).append(p)

    region_keys = list(regions.keys())
    if len(region_keys) < 2:
        return {}

    threshold = spacing * 0.5
    flagged: dict[int, str] = {}

    for i in range(len(region_keys)):
        for j in range(i + 1, len(region_keys)):
            passes_a = regions[region_keys[i]]
            passes_b = regions[region_keys[j]]

            pts_b = np.vstack([p.points for p in passes_b])
            pid_b = np.concatenate([np.full(len(p.points), p.id, dtype=np.int64) for p in passes_b])
            tree_b = cKDTree(pts_b)

            for pa in passes_a:
                if pa.id in flagged:
                    continue
                dists, idxs = tree_b.query(pa.points, k=1)
                hit = np.where(dists < threshold)[0]
                if len(hit):
                    flagged[pa.id] = 'overlap'
                    flagged[int(pid_b[idxs[hit[0]]])] = 'overlap'

    return flagged
