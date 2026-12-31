"""UI-independent Standard generation orchestration shared by Factory.

Keep mathematics in the existing generators. No mesh extraction or independent
Factory lane/coverage algorithm is performed here.
"""
from contextlib import contextmanager
from contextvars import ContextVar
from copy import copy
from types import SimpleNamespace

import numpy as np

_UNSET = object()
_profile = ContextVar('smartgrid_generation_profile', default=_UNSET)


def active_generation_profile():
    profile = _profile.get()
    if profile is _UNSET:
        from app.robot.robot_profile import get_active_profile
        return get_active_profile()
    return profile


@contextmanager
def profile_scope(profile=_UNSET):
    token = _profile.set(profile) if profile is not _UNSET else None
    try:
        yield
    finally:
        if token is not None:
            _profile.reset(token)


def check_cancel(cancel):
    if cancel():
        raise InterruptedError('Cancelled')


def mesh_data_view(mesh, up):
    """Same source coordinates and face order, without building display actors."""
    lo, hi = mesh.bounds
    return SimpleNamespace(trimesh_mesh=mesh, up_axis=up,
        face_normals=mesh.face_normals, face_centroids=mesh.triangles_center,
        bbox_min=lo, bbox_max=hi, bbox_center=(lo+hi)/2, bbox_extents=hi-lo)


def union_ids(arrays):
    arrays = [np.asarray(a, dtype=np.int64) for a in arrays]
    return np.unique(np.concatenate(arrays)) if arrays else np.empty(0, dtype=np.int64)


def region_pairs(mesh, up, names, excluded=(), *, allow_empty=False):
    from app.path.adaptive_refinement import classify_adaptive_regions
    classified = classify_adaptive_regions(mesh, up)
    pairs = [(name, np.setdiff1d(classified[name], excluded)) for name in sorted(set(names))]
    dropped = [name for name, ids in pairs if not len(ids)]
    if dropped and not allow_empty:
        raise ValueError('At least one selected side has no forward-facing classified faces.')
    pairs = [(name, ids) for name, ids in pairs if len(ids)]
    if not pairs:
        raise ValueError('Selected regions have no eligible classified faces.')
    return pairs, dropped


def generate_adaptive(mesh, up, names, pitch, offset, spacing, standoff, direction,
                      *, excluded=(), allow_empty=False, cancel=lambda: False,
                      _pairs_override=None, _optimize=True):
    from app.path.adaptive_refinement import (
        FirstSurface,
        generate_improved_adaptive_route,
    )
    from app.path.face_grid_generator import get_face_grid_plane_corners
    from app.ui.mesh_display_helpers import grid_sample_counts
    pairs, dropped = region_pairs(mesh, up, names, excluded, allow_empty=allow_empty)
    if _pairs_override is not None:pairs=_pairs_override
    locator = FirstSurface(mesh)
    results = []
    for name, ids in pairs:
        check_cancel(cancel)
        try:
            route, grid = generate_improved_adaptive_route(name, ids, mesh, up,
                spray_width_mm=pitch, direction_offset=offset, waypoint_spacing_mm=spacing,
                standoff_mm=standoff, direction=direction, _locator=locator)
        except ValueError as exc:
            if not allow_empty or 'no visible' not in str(exc).lower():
                raise
            dropped.append(name)
            continue
        if not route.passes and allow_empty:
            dropped.append(name)
            continue
        corners = get_face_grid_plane_corners(name, ids, mesh, up, standoff_mm=0.0)
        counts = grid_sample_counts(grid, direction)
        print(f'Adaptive {name} pitch={pitch:g} mm: valid={counts["valid"]}, '
              f'rejected={counts["invalid"]}, isolated={counts["isolated"]}, '
              f'passes={len(route.passes)}, reasons={route._adaptive_sample_rejections}, '
              f'recovery={route._adaptive_recovery}, refinement={route._adaptive_refinement}', flush=True)
        results.append((route, grid, corners))
    check_cancel(cancel)
    if not results:
        raise ValueError('No eligible Adaptive passes.')
    reference=(results,dropped)
    if _optimize:
        from app.path.surface_domains import guarded_named_candidate
        return guarded_named_candidate(mesh,pairs,up,'Adaptive',pitch,standoff,excluded,reference,
            lambda plan: generate_adaptive(mesh,up,names,pitch,offset,spacing,standoff,direction,
                excluded=excluded,allow_empty=allow_empty,cancel=cancel,_pairs_override=plan,_optimize=False),
            lambda result:[r for r,_,_ in result[0]],cancel=cancel)
    return reference


def merge_adaptive(routes):
    """Exactly the Standard Adaptive merge and frame restoration."""
    if len(routes) <= 1:
        return list(routes)
    from app.path.bbox_generator import merge_routes
    frames = {r.region_id: (r.spray_normal, r.passes[0].tangent[0]) for r in routes}
    merged = merge_routes(routes)
    for p in merged.passes:
        n, t = frames[p.region_id]
        p.normals = np.tile(n, (len(p.points), 1))
        p.tangent = np.tile(t, (len(p.points), 1))
    from app.path.surface_domains import propagate_domains
    return [propagate_domains(routes,merged)]


from app.path.generation_cache import generation_cache, scoped_first_surface


@generation_cache
def generate_conform(mesh, up, pairs, pitch, offset, spacing, standoff, direction,
                     max_angle, *, profile=_UNSET, cancel=lambda: False, excluded=(), _optimize=True):
    from app.path.adaptive_refinement import FirstSurface
    from app.path.conform_refinement import generate_improved_conform_route
    locator = scoped_first_surface(mesh, FirstSurface)
    routes = []
    with profile_scope(profile):
        for name, ids in pairs:
            check_cancel(cancel)
            r = generate_improved_conform_route(name, ids, mesh, up,
                spray_width_mm=pitch, direction_offset=offset, waypoint_spacing_mm=spacing,
                standoff_mm=standoff, direction=direction, locator=locator,
                max_orientation_change_deg=max_angle)
            routes.append(r)
    check_cancel(cancel)
    if _optimize:
        from app.path.adaptive_refinement import classify_adaptive_regions
        from app.path.surface_domains import guarded_named_candidate
        canonical=classify_adaptive_regions(mesh,up)
        allow_returns=all(name in canonical and np.array_equal(np.unique(ids),np.setdiff1d(canonical[name],excluded)) for name,ids in pairs)
        with profile_scope(profile):
            return guarded_named_candidate(mesh,pairs,up,'Conform',pitch,standoff,excluded,routes,
                lambda plan: generate_conform(mesh,up,plan,pitch,offset,spacing,standoff,direction,max_angle,
                    profile=profile,cancel=cancel,excluded=excluded,_optimize=False),
                lambda result:result,allow_returns=allow_returns,cancel=cancel)
    return routes


def merge_conform(routes):
    from app.path.conform_refinement import (
        conform_generation_summary,
        merge_improved_conform_routes,
    )
    summary = conform_generation_summary(routes)
    if not routes or len(summary['empty_regions']) == len(routes):
        raise ValueError('No eligible Conform passes survived sampled clearance checks. Inspect the selected regions and standoff.')
    merged = merge_improved_conform_routes(routes)
    merged._conform_generation_summary = summary
    from app.path.surface_domains import propagate_domains
    return propagate_domains(routes,merged), summary


def generate_meshflow(data, names, pitch, spacing, standoff, *, excluded=(),
                      profile=_UNSET, cancel=lambda: False, _optimize=True):
    from app.meshflow.global_route_planner import generate_global_route
    from app.meshflow.open_decisions import LanePitchStrategy
    from app.meshflow.region_manager import build_regions
    from app.path.path_model import RegionConfidence
    check_cancel(cancel)
    names = sorted(set(names))
    regions = build_regions(data, names)
    requested = union_ids([r.face_indices for r in regions])
    dropped = [r.region_id for r in regions if r.confidence is RegionConfidence.REJECTED]
    regions = [r for r in regions if r.confidence is not RegionConfidence.REJECTED]
    for r in regions:
        if len(excluded):
            r.face_indices = np.setdiff1d(r.face_indices, excluded)
    dropped.extend(r.region_id for r in regions if not len(r.face_indices))
    regions = [r for r in regions if len(r.face_indices)]
    dropped = sorted(set(dropped) | (set(names) - {r.region_id for r in regions}))
    if not regions:
        raise ValueError('Mesh Flow: no eligible exterior regions')
    # C2's captured-profile hook is preserved for Mesh Flow. Never mutate the
    # Standard model's shared MeshData object.
    scoped = copy(data)
    scoped._factory_profile = active_generation_profile() if profile is _UNSET else profile
    with profile_scope(scoped._factory_profile):
        route = generate_global_route(scoped, regions, LanePitchStrategy.EXPLICIT_SETTING,
                                      pitch, spacing, None, standoff)
        if _optimize:
            from app.path.surface_domains import guarded_meshflow_candidate
            route=guarded_meshflow_candidate(scoped,regions,route,pitch,standoff,
                lambda groups:generate_global_route(scoped,groups,LanePitchStrategy.EXPLICIT_SETTING,
                    pitch,spacing,None,standoff),cancel=cancel)
    check_cancel(cancel)
    return route, dropped, requested


def original_region_ids(data, names):
    from app.mesh.regions import classify_regions
    classified = classify_regions(data)
    return union_ids([classified[name] for name in names])


def estimate_route_coverage(mesh, ids, standoff, pitch, label, names, up, routes,
                            *, excluded=()):
    """Standard estimator selection and width semantics, with optional mounting mask."""
    from app.path.face_grid_coverage import (
        estimate_coverage,
        estimate_meshflow_coverage,
        estimate_visible_adaptive_coverage,
    )
    if label in ('Adaptive', 'Conform'):
        kwargs = {'excluded_faces': excluded} if len(excluded) else {}
        report = estimate_visible_adaptive_coverage(mesh, ids, names, up, routes,
            pitch, standoff, use_stored_normals=True, **kwargs)
    elif label == 'Mesh Flow':
        report = estimate_meshflow_coverage(mesh, routes, pitch, standoff)
    else:
        report = estimate_coverage(mesh, ids, routes, pitch, standoff, use_stored_normals=False)
    report['spray_length'] = sum(float(np.linalg.norm(np.diff(p.points, axis=0), axis=1).sum())
        for route in routes for p in route.passes
        if label != 'Mesh Flow' or p.process_state is None or p.process_state.gun_on)
    report['connector_length'] = sum(float(np.linalg.norm(np.diff(c.points, axis=0), axis=1).sum())
        for route in routes for c in route.connections)
    report['algorithm'] = label
    return report


def checked_preview_routes(routes, mesh, mode, standoff, radius):
    """Keep the Standard paint passes; omit unsafe/unverified connectors only.

    Mesh Flow's global planner already verifies each transfer. Other modes use
    Standard's existing segment clearance routine, not a new connection planner.
    """
    from dataclasses import replace
    if mode == 'Mesh Flow':
        return routes, []
    if not any(r.connections for r in routes):
        return routes, []
    if standoff <= 0:
        return [replace(r, connections=[]) for r in routes], [
            'Zero standoff: connector clearance not verified; connections omitted.']
    details = []
    try:
        from app.path.automatic_clearance import detect_automatic_clearance
        detect_automatic_clearance([replace(r, passes=[]) for r in routes],
                                   mesh, radius or 0., details=details)
    except Exception as exc:
        return [replace(r, connections=[]) for r in routes], [
            f'Connector clearance unavailable; connections omitted: {type(exc).__name__}: {exc}']
    blocked = {(d['route'], d['id']) for d in details if d['kind'] == 'connector'}
    filtered = [replace(r, connections=[c for c in r.connections if (r.region_id, c.id) not in blocked])
                for r in routes]
    notes = [f'{len(blocked)} existing connector(s) omitted after source-mesh clearance check.'] if blocked else []
    return filtered, notes
