"""Temporary, sampled geometric footprint comparison; not paint simulation."""
from __future__ import annotations

import numpy as np
from scipy.spatial import cKDTree


def estimate_coverage(mesh, selected, routes, width, standoff, *, use_stored_normals=True, unsigned_facing=False, normal_field=None, return_sample_hits=False, _candidate_mask=None):
    """Area-weighted seven-point triangle sampling against spray target tracks.

    Checks nearby target samples with compatible normals. Occlusion, material
    deposition and robot reachability are not modeled; coarse faces can hide gaps.
    """
    if not np.isfinite(width) or width <= 0:
        raise ValueError('Effective footprint width must be positive.')
    ids = np.unique(np.asarray(selected, dtype=np.int64))
    ids = ids[mesh.area_faces[ids] > 1e-12]
    normal_field = mesh.face_normals if normal_field is None else normal_field
    radius = width / 2
    tracks, normals = [], []
    count = 0
    for route in routes:
        for p in route.passes:
            process = getattr(p, 'process_state', None)
            if process is not None and not process.gun_on:
                continue
            xyz = np.asarray(p.points, float)
            if len(xyz) < 2:
                continue
            n = p.normals if use_stored_normals and p.normals is not None else np.broadcast_to(route.spray_normal, xyz.shape)
            n = np.asarray(n, float)
            n = n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
            target = xyz - standoff * n
            for j, (a, b) in enumerate(zip(target[:-1], target[1:])):
                num = max(1, int(np.ceil(np.linalg.norm(b-a) / (width/12))))
                if count + num > 2000000:
                    raise ValueError('Coverage sampling limit reached; use a larger footprint or smaller selection.')
                f = np.arange(num)[:,None] / num
                tracks.append(a + f*(b-a))
                normals.append(n[j] + f*(n[j+1]-n[j]))
                count += num
            tracks.append(target[-1:]); normals.append(n[-1:]); count += 1
    # A normal-compatible nearest target sample is only a footprint proximity proxy.
    tree = cKDTree(np.concatenate(tracks)) if tracks else None
    ns = np.concatenate(normals) if tracks else None
    bary = np.array([[1/3,1/3,1/3],[.8,.1,.1],[.1,.8,.1],[.1,.1,.8],[.45,.45,.1],[.45,.1,.45],[.1,.45,.45]])
    if _candidate_mask is not None:
        if not return_sample_hits or _candidate_mask.shape != (len(ids), len(bary)) or _candidate_mask.dtype != np.bool_:
            raise ValueError("Invalid candidate sample mask")
    fractions = np.zeros(len(ids)); state = np.zeros(len(mesh.faces),dtype=np.int8)
    sample_hits = np.zeros((len(ids),len(bary)),dtype=bool) if return_sample_hits else None
    from app.factory.c24_support import report
    for start in range(0,len(ids),4096):
        report("Coverage sampling",start,len(ids))
        block = ids[start:start+4096]
        pts = np.einsum('ij,fjk->fik',bary,mesh.triangles[block]).reshape(-1,3)
        hit = np.zeros(len(pts),dtype=bool)
        if tree is not None:
            from app.path.coverage_candidates import compatible_hits
            if _candidate_mask is None:
                hit=compatible_hits(tree,ns,pts,np.repeat(normal_field[block],len(bary),axis=0),
                                    radius,unsigned_facing)
            else:
                active=np.flatnonzero(_candidate_mask[start:start+len(block)].ravel())
                if len(active):
                    hit[active]=compatible_hits(tree,ns,pts[active],normal_field[block[active//len(bary)]],radius,unsigned_facing)
        if sample_hits is not None:
            sample_hits[start:start+len(block)]=hit.reshape(-1,len(bary))
        fraction=hit.reshape(-1,len(bary)).mean(axis=1)
        fractions[start:start+len(block)]=fraction
        state[block]=np.where(fraction==0,1,np.where(fraction==1,3,2))
    area=mesh.area_faces[ids]; total=float(area.sum())
    result = {'states':state,'percent':float(100*np.dot(area,fractions)/total) if total else 0.,
            'selected_area':total,'missed_faces':int(np.count_nonzero(state==1)),
            'partial_faces':int(np.count_nonzero(state==2)), 'width':float(width),
            'sample_count':int(len(ids)*len(bary))}
    if sample_hits is not None:
        result['sample_hits']=sample_hits
    return result


def estimate_visible_adaptive_coverage(mesh, original_ids, regions, up_axis, routes,
                                       width, standoff, *, use_stored_normals=True, excluded_faces=()):
    """Use a common eligible-face reference for Original and Improved Adaptive.

    The reference is the union of the original and refined region assignments.
    Eligibility is approximated by whole-mesh ray visibility at each face centroid
    and the conservative open-shell side rule; this is not a full area visibility
    analysis. Excluded area is reported explicitly, never credited as covered.
    """
    from app.path.adaptive_refinement import (
        classify_adaptive_regions,
        exterior_normals,
        visible_coverage_faces,
    )
    classified = classify_adaptive_regions(mesh, up_axis)
    pairs = [(name, classified[name]) for name in regions]
    # Accepted domain metadata extends the reference scope without rewriting ownership.
    from app.path.surface_domains import accepted_frames, accepted_pairs, frame_scope
    pairs += accepted_pairs(routes)
    visible_pairs=[(name,np.setdiff1d(ids,excluded_faces)) for name,ids in pairs] if len(excluded_faces) else pairs
    with frame_scope(mesh,accepted_frames(routes)):
        eligible = visible_coverage_faces(mesh, visible_pairs, up_axis)
    if len(excluded_faces): eligible=np.setdiff1d(eligible,excluded_faces)
    all_ids = np.unique(np.concatenate([np.asarray(original_ids,dtype=int)] +
                                       [ids for _, ids in pairs]))
    all_ids = all_ids[mesh.area_faces[all_ids] > 1e-12]
    excluded = np.setdiff1d(all_ids, eligible)
    result = estimate_coverage(mesh, eligible, routes, width, standoff,
                               use_stored_normals=use_stored_normals, normal_field=exterior_normals(mesh))
    from app.path.surface_quality import exclusion_summary
    result['exclusion_reasons'] = exclusion_summary(mesh, original_ids, pairs, eligible, excluded_faces, up_axis)
    print('Coverage exclusions:', result['exclusion_reasons'], flush=True)
    reference_area = float(mesh.area_faces[all_ids].sum())
    eligible_area = result['selected_area']
    excluded_area = float(mesh.area_faces[excluded].sum())
    result.update(reference_area=reference_area, excluded_area=excluded_area,
                  eligible_faces=len(eligible), excluded_faces=len(excluded),
                  reference_percent=(result['percent']*eligible_area/reference_area if reference_area else 0.),
                  scope='estimated visible eligible area')
    return result


def estimate_meshflow_coverage(mesh, routes, width, standoff, *, return_sample_hits=False):
    """Reuse the sampled target-track estimator for Mesh Flow's owned face masks.

    Named masks are winding independent and mutually exclusive in the global
    planner. No connector or explicitly gun-off pass is credited. This is a
    nominal-offset proximity proxy, not actual ray projection or paint simulation.
    """
    from dataclasses import replace
    if not np.isfinite(width) or width <= 0 or not np.isfinite(standoff) or standoff <= 0:
        raise ValueError('Mesh Flow coverage requires positive footprint and standoff.')
    states = np.zeros(len(mesh.faces), dtype=np.int8)
    sample_hits=np.zeros((len(mesh.faces),7),dtype=bool) if return_sample_hits else None
    groups = {}
    all_ids = []
    for route in routes:
        selected = np.asarray(route._meshflow_selected_faces, dtype=int)
        all_ids.append(selected)
        masks = getattr(route, '_meshflow_pass_faces', None)
        mask_cache = {}
        for p in route.passes:
            raw = masks[p.id] if masks is not None else selected
            cache_key = id(raw)
            if cache_key not in mask_cache:
                ids = np.unique(np.asarray(raw, dtype=int))
                if not np.all(np.isin(ids, selected)):
                    raise ValueError('Mesh Flow coverage mask is outside the generated selection.')
                mask_cache[cache_key] = (ids, ids.tobytes())
            ids, signature = mask_cache[cache_key]
            key = (p.region_id, signature)
            if key not in groups:
                groups[key] = (ids, [])
            if p.process_state is not None and not p.process_state.gun_on:
                continue
            if p.normals is None:
                raise ValueError('Mesh Flow coverage requires stored spray directions.')
            groups[key][1].append(replace(route, passes=[p], connections=[]))
    ids = np.unique(np.concatenate(all_ids)) if all_ids else np.empty(0, dtype=int)
    ids = ids[mesh.area_faces[ids] > 1e-12]
    states[ids] = 1
    used = np.zeros(len(mesh.faces), dtype=bool)
    covered_area = 0.
    for group_ids, group_routes in groups.values():
        group_ids = group_ids[mesh.area_faces[group_ids] > 1e-12]
        if used[group_ids].any():
            raise ValueError('Mesh Flow coverage requires nonoverlapping regional ownership.')
        used[group_ids] = True
        result = estimate_coverage(mesh, group_ids, group_routes, width, standoff,
                                   use_stored_normals=True, unsigned_facing=True,return_sample_hits=return_sample_hits)
        if sample_hits is not None:sample_hits[group_ids]=result['sample_hits']
        states[group_ids] = result['states'][group_ids]
        covered_area += result['selected_area'] * result['percent'] / 100.
    area = float(mesh.area_faces[ids].sum())
    report=dict(states=states, percent=100.*covered_area/area if area else 0.,
                selected_area=area, covered_area=covered_area,
                missed_faces=int(np.count_nonzero(states==1)),
                partial_faces=int(np.count_nonzero(states==2)), width=float(width),
                sample_count=7*len(ids), scope='Mesh Flow owned candidate faces')
    if sample_hits is not None:report.update(sample_hits=sample_hits[ids],face_ids=ids)
    return report
