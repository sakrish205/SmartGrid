"""Opt-in Adaptive H/V grid refinement; original generators remain untouched."""
from __future__ import annotations

import numpy as np
import trimesh

from app.path.face_grid_generator import (
    _compute_surface_basis,
    _get_basis_faces,
    _resolve_face_map,
)
from app.path.path_model import Connection, PaintPass, PaintRoute
from app.path.resampler import rdp_simplify, resample_arc


def classify_adaptive_regions(mesh, up_axis):
    """Original normal/position score, with forward-only eligibility and no discarded valid faces."""
    mapping=_resolve_face_map(up_axis)
    names=list(mapping)
    vectors=np.zeros((len(names),3))
    for i,name in enumerate(names):
        axis,sign=mapping[name]; vectors[i,axis]=sign
    normals=exterior_normals(mesh) @ vectors.T
    center=mesh.bounds.mean(axis=0)
    half=mesh.extents[np.argmax(np.abs(vectors),axis=1)]/2 + 1e-9
    position=np.clip((mesh.triangles_center-center) @ vectors.T / half,-1,1)*.5+.5
    score=.6*np.clip(normals,0,1)+.4*position
    score[normals<=1e-8]=-np.inf
    eligible=np.isfinite(score).any(axis=1)&(mesh.area_faces>1e-12)
    winner=np.argmax(score,axis=1)
    return {name:np.flatnonzero(eligible & (winner==i)) for i,name in enumerate(names)}


class FirstSurface:
    """Reuse one VTK spatial index for all named sides in a generation."""
    def __init__(self, mesh):
        import vtkmodules.vtkCommonCore as core
        from vtkmodules.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray
        from vtkmodules.vtkCommonCore import vtkPoints
        from vtkmodules.vtkCommonDataModel import (
            vtkCellArray,
            vtkGenericCell,
            vtkPolyData,
            vtkStaticCellLocator,
        )
        pts = vtkPoints(); pts.SetData(numpy_to_vtk(np.ascontiguousarray(mesh.vertices, dtype=float),deep=True))
        cells=vtkCellArray(); cells.SetData(numpy_to_vtkIdTypeArray(np.arange(0,3*(len(mesh.faces)+1),3,dtype=np.int64),deep=True), numpy_to_vtkIdTypeArray(np.ascontiguousarray(mesh.faces.ravel(),dtype=np.int64),deep=True))
        self.poly=vtkPolyData(); self.poly.SetPoints(pts); self.poly.SetPolys(cells)
        self.loc=vtkStaticCellLocator(); self.loc.SetDataSet(self.poly); self.loc.BuildLocator()
        self.cell=vtkGenericCell(); self.core=core
        self.center=np.asarray(mesh.bounds).mean(axis=0)
        self.radius=max(float(np.linalg.norm(mesh.extents)),1.)+1.
    def hit(self, plane, normal, seed):
        # Start outside the whole mesh even if the original depth seed misses an occluder.
        center_depth=float(self.center @ normal)
        a=plane+max(seed+1.,center_depth+self.radius)*normal
        b=plane+(center_depth-self.radius)*normal
        t=self.core.mutable(0.); sub=self.core.mutable(0); cid=self.core.mutable(-1)
        x=[0.,0.,0.]; pc=[0.,0.,0.]
        ok=self.loc.IntersectWithLine(a,b,1e-8,t,x,pc,sub,cid,self.cell)
        return (np.asarray(x),int(cid)) if ok else (None,-1)

def exterior_normals(mesh):
    """Non-destructive normal orientation for open shells.

    A centroid must be the first whole-mesh hit from its dominant-axis
    outer half before a conflicting winding can be corrected. Near-midplane
    and occluded faces keep their supplied orientation. Closed solids retain
    their original normals. Cache follows trimesh geometry invalidation.
    This is a conservative visibility heuristic, not a solid exterior proof.
    """
    raw = mesh.face_normals
    if mesh.is_watertight:
        return raw
    key = 'smartgrid_exterior_normals'
    cached = mesh._cache[key]
    if cached is not None:
        return cached
    result = raw.copy()
    centers = mesh.triangles_center
    axes = np.argmax(np.abs(raw), axis=1)
    rows = np.arange(len(raw))
    delta = centers[rows, axes] - mesh.bounds.mean(axis=0)[axes]
    component = raw[rows, axes]
    margin = max(1e-7, float(np.linalg.norm(mesh.extents))*1e-8)
    candidates = np.flatnonzero((delta*component < 0) & (np.abs(delta)>margin)
                                & (mesh.area_faces>1e-12))
    if len(candidates):
        locator = FirstSurface(mesh)
        for fid in candidates:
            q = centers[fid]
            n = np.zeros(3); n[axes[fid]] = np.sign(delta[fid])
            hit, actual = locator.hit(q-(q@n)*n, n, float(q@n))
            if actual >= 0 and np.linalg.norm(hit-q) <= margin:
                result[fid] *= -1
    result.setflags(write=False)
    mesh._cache[key] = result
    return result


def adaptive_surface_basis(region, ids, mesh, up_axis):
    from app.path.surface_domains import planning_frame
    frame=planning_frame(mesh,region,ids)
    if frame is not None:return frame
    normals = exterior_normals(mesh)
    basis = _get_basis_faces(region, ids, mesh, up_axis, normal_field=normals)
    return _compute_surface_basis(basis, mesh, up_axis, normal_field=normals)


def exterior_side_candidates(mesh, region, face_indices, up_axis):
    """Conservative named-side eligibility for open shells, not a CAD exterior classifier.

    A ray through a window can see the opposite wall. For open shells, restrict
    the target to the selected signed half of the model. Whole-mesh ray tests
    are still required. Deep legitimate returns may be excluded and reported.
    """
    ids = np.unique(np.asarray(face_indices, dtype=int))
    axis, sign = _resolve_face_map(up_axis)[region]
    valid = (exterior_normals(mesh)[ids, axis] * sign > 1e-8) & (mesh.area_faces[ids] > 1e-12)
    if not mesh.is_watertight:
        center = float(mesh.bounds[:, axis].mean())
        # Include triangles crossing the midplane; the hit itself is checked too.
        depth = (mesh.triangles[ids, :, axis] - center) * sign
        valid &= depth.max(axis=1) >= -1e-7
    return ids[valid]


def _side_hit_allowed(axis, sign, point, open_shell, midpoint):
    return not open_shell or (point[axis] - midpoint) * sign >= -1e-7


from app.path.generation_cache import cached_visible_faces, scoped_first_surface


@cached_visible_faces
def visible_coverage_faces(mesh, regions, up_axis):
    """Common comparison mask based on centroid visibility, not exact area visibility."""
    locator = scoped_first_surface(mesh, FirstSurface)
    open_shell = not mesh.is_watertight
    eligible = []
    for region, ids in regions:
        ids = exterior_side_candidates(mesh, region, ids, up_axis)
        if not len(ids):
            continue
        axis, sign = _resolve_face_map(up_axis)[region]
        n, _, _ = adaptive_surface_basis(region, ids, mesh, up_axis)
        midpoint = float(mesh.bounds[:, axis].mean())
        centers, normals = mesh.triangles_center, exterior_normals(mesh)
        for fid in ids:
            q = centers[fid]
            if normals[fid] @ n <= 1e-8 or not _side_hit_allowed(axis, sign, q, open_shell, midpoint):
                continue
            hit, actual = locator.hit(q - (q @ n) * n, n, float(q @ n))
            if actual >= 0 and np.linalg.norm(hit-q) <= max(1e-6, locator.radius * 1e-8):
                eligible.append(fid)
    return np.unique(np.asarray(eligible, dtype=int))


def projected_lane_support(tri_u, tri_v, v, lo, hi, *, bounds=None):
    """Union of selected triangle projections along one existing raster lane.

    This is a support mask, not an occlusion test: every added point still needs
    a whole-mesh first hit. In particular, narrow projected holes split runs even
    when they fall between regular visibility probes.
    """
    lower, upper = bounds if bounds is not None else (tri_v.min(axis=1),tri_v.max(axis=1))
    mask = (lower <= v+1e-9) & (upper >= v-1e-9)
    u,w = tri_u[mask],tri_v[mask]
    if not len(u): return []
    low=np.full(len(u),np.inf); high=np.full(len(u),-np.inf)
    for a,b in ((0,1),(1,2),(2,0)):
        dy=w[:,b]-w[:,a]
        crosses=(np.abs(dy)>1e-12)&(v>=np.minimum(w[:,a],w[:,b])-1e-9)&(v<=np.maximum(w[:,a],w[:,b])+1e-9)
        frac=np.divide(v-w[:,a],dy,out=np.zeros(len(u)),where=crosses)
        x=u[:,a]+np.clip(frac,0,1)*(u[:,b]-u[:,a])
        low=np.minimum(low,np.where(crosses,x,np.inf)); high=np.maximum(high,np.where(crosses,x,-np.inf))
        horizontal=(np.abs(dy)<=1e-12)&(np.abs(w[:,a]-v)<=1e-9)
        low=np.minimum(low,np.where(horizontal,np.minimum(u[:,a],u[:,b]),np.inf))
        high=np.maximum(high,np.where(horizontal,np.maximum(u[:,a],u[:,b]),-np.inf))
    low=np.maximum(low,lo); high=np.minimum(high,hi)
    keep=high-low>1e-8
    intervals=sorted(zip(low[keep],high[keep]))
    merged=[]
    for a,b in intervals:
        if merged and a<=merged[-1][1]+1e-8:
            merged[-1]=(merged[-1][0],max(merged[-1][1],b))
        else: merged.append((float(a),float(b)))
    return merged


def resample_adaptive_pass(points, spacing_mm, normal, tangent, standoff_mm):
    """Geometry-critical knots; positive spacing is a legacy API option.

    Operate on ONE accepted continuous interval. Never join gaps or alter
    endpoints. Preserve extra sampled knots only when a straight segment
    would deviate too far from the sampled directional standoff. This is a
    sampled approximation, not a collision or continuous visibility proof.
    """
    pts = np.asarray(points, dtype=float)
    if len(pts) < 2:
        return pts.copy()
    # Projected lane position is monotonic within each accepted interval.
    u = pts @ tangent
    if u[-1] < u[0]:
        return resample_adaptive_pass(pts[::-1], spacing_mm, normal, tangent, standoff_mm)[::-1].copy()
    # Identical adjacent samples carry no geometric information. Do not drop
    # genuinely different depth values at the same projected position.
    keep = np.r_[True, np.linalg.norm(np.diff(pts, axis=0), axis=1) > 1e-9]
    pts = pts[keep]
    if len(pts) < 2:
        return np.asarray(points)[[0,-1]].copy()
    u = pts @ tangent
    if np.any(np.diff(u) <= 1e-10):
        # Preserve exceptional vertical or nonmonotonic geometry exactly.
        if spacing_mm == 0:
            return pts.copy()
        out = [pts[0]]
        for a,b in zip(pts[:-1],pts[1:]):
            n = max(1, int(np.ceil(np.linalg.norm(b-a)/spacing_mm)))
            out.extend(a+(b-a)*k/n for k in range(1,n+1))
        return np.asarray(out)
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))]
    n = max(1, int(np.ceil(arc[-1]/spacing_mm))) if spacing_mm > 0 else 1
    target_s = np.linspace(0., arc[-1], n+1)
    target_u = np.interp(target_s, arc, u)
    # Combine scheduled points and original samples without duplicating them.
    knots = np.unique(np.r_[u, target_u])
    coords = np.column_stack([np.interp(knots,u,pts[:,k]) for k in range(3)])
    depth = coords @ normal
    fixed = np.searchsorted(knots,target_u)
    chosen = set(fixed.tolist())
    tol = min(0.5, 0.01*spacing_mm, 0.05*standoff_mm) if spacing_mm > 0 else min(0.5, 0.05*standoff_mm)
    # With zero standoff preserve the sampled shape to numerical precision.
    tol = max(1e-8,tol)
    stack = list(zip(fixed[:-1],fixed[1:]))
    while stack:
        a,b = stack.pop()
        if b-a <= 1:
            continue
        t = (knots[a+1:b]-knots[a])/(knots[b]-knots[a])
        err = np.abs(depth[a+1:b] - (depth[a]+t*(depth[b]-depth[a])))
        i = int(np.argmax(err))
        if err[i] > tol:
            k = a+1+i
            chosen.add(k)
            stack.extend(((a,k),(k,b)))
    result = coords[sorted(chosen)]
    result[0], result[-1] = pts[0], pts[-1]
    return result


def compensated_lane_positions(lo, hi, pitch, along_lo, along_hi, sample_normal,
                               cross, axis_normal):
    """Centred lanes in a sampled, bounded cross-pass surface metric."""
    span = float(hi - lo)
    if span <= 0:
        return np.array([lo]), 1.0
    bins = max(1, int(np.ceil(span / (pitch / 4))))
    edges = np.linspace(lo, hi, bins + 1)
    stations = along_lo + (np.arange(9) + .5) * (along_hi - along_lo) / 9
    metric = np.ones(bins)
    for i, v in enumerate((edges[:-1] + edges[1:]) / 2):
        for u in stations:
            n = sample_normal(float(u), float(v))
            if n is None:
                continue
            denominator = float(n @ axis_normal)
            if denominator <= 1e-8:
                continue
            slope = float(n @ cross) / denominator
            metric[i] = max(metric[i], min(2.0, np.hypot(1., slope)))
    distance = np.r_[0., np.cumsum(np.diff(edges) * metric)]
    length = float(distance[-1])
    count = max(1, int(np.ceil(length / pitch - 1e-10)))
    lanes = np.interp((np.arange(count) + .5) * length / count, distance, edges)
    return lanes, float(metric.max())


from app.path.surface_hybrid import hybrid_guard


@hybrid_guard('Adaptive')
def generate_improved_adaptive_route(
    region: str,
    face_indices: np.ndarray,
    mesh: trimesh.Trimesh,
    up_axis: int,
    spray_width_mm: float,
    direction_offset: int = 0,
    waypoint_spacing_mm: float = 0.0,
    standoff_mm: float = 0.0,
    direction: str = 'horizontal',
    *, _locator=None,
) -> tuple[PaintRoute, np.ndarray]:
    """Refine the original H×V grid with first-hit standoff and visible anchors.

    Returns a rectangular H/V grid with NaN at invalid targets. Existing straight
    connector construction is retained; visibility is sampled, not a collision guarantee.
    """
    if not np.isfinite(spray_width_mm) or spray_width_mm <= 0:
        raise ValueError('Pitch must be positive and finite.')
    if not np.isfinite(standoff_mm) or standoff_mm < 0 or not np.isfinite(waypoint_spacing_mm) or waypoint_spacing_mm < 0:
        raise ValueError('Standoff and waypoint spacing must be finite and nonnegative.')
    face_indices = np.unique(np.asarray(face_indices, dtype=int))
    axis, sign = _resolve_face_map(up_axis)[region]
    open_shell = not mesh.is_watertight
    midpoint = float(mesh.bounds[:, axis].mean())
    initial_count = len(face_indices)
    face_indices = exterior_side_candidates(mesh, region, face_indices, up_axis)
    if not len(face_indices):
        raise ValueError(f'Adaptive: no visible forward-facing selected faces for {region}.')
    normals = exterior_normals(mesh)
    mean_n, pass_vec, step_vec = adaptive_surface_basis(region, face_indices, mesh, up_axis)
    # Original tilted H/V basis and maximum-depth grid seed, restricted to selected faces.
    fwd_verts = mesh.vertices[mesh.faces[face_indices].ravel()]
    pass_proj, step_proj, fwd_n = fwd_verts @ pass_vec, fwd_verts @ step_vec, fwd_verts @ mean_n
    global_depth = float(fwd_n.max())
    def _positions(lo, hi, along):
        span = hi - lo
        if along:
            # Include near-boundary endpoints along the pass; retain pitch-scale grid anchors.
            count = max(2, int(np.ceil(span / spray_width_mm)) + 1)
            margin = min(span * 1e-6, 1e-4)
            return np.linspace(lo + margin, hi - margin, count)
        n = max(1, int(np.ceil(span / spray_width_mm)))
        return lo + (np.arange(n) + .5) * span / n
    locator = _locator if _locator is not None else FirstSurface(mesh)
    selected = np.zeros(len(mesh.faces), dtype=bool); selected[face_indices] = True
    tangent = pass_vec if direction == 'horizontal' else step_vec
    cross = step_vec if direction == 'horizontal' else pass_vec
    along_proj = pass_proj if direction == 'horizontal' else step_proj
    cross_proj = step_proj if direction == 'horizontal' else pass_proj
    def sample_normal(u, v):
        q, fid = locator.hit(u*tangent + v*cross, mean_n, global_depth)
        if (fid < 0 or not selected[fid] or normals[fid] @ mean_n <= 1e-8
                or not _side_hit_allowed(axis, sign, q, open_shell, midpoint)):
            return None
        return normals[fid]
    compensated, max_metric = compensated_lane_positions(
        cross_proj.min(), cross_proj.max(), spray_width_mm,
        along_proj.min(), along_proj.max(), sample_normal, cross, mean_n)
    # Supplement missed cross-pass slope bins using the selected triangles.
    # Fixed-axis Adaptive cannot credit normals outside the existing facing
    # predicate; do not spend extra lanes on those surfaces.
    from app.path.surface_hybrid import choose_lanes
    projected = cross_proj.reshape(-1,3)
    compensated = choose_lanes(compensated, projected.min(axis=1),
        projected.max(axis=1), normals[face_indices], mean_n, cross,
        spray_width_mm, cap=2., min_alignment=.5, region=region)
    if direction == 'horizontal':
        h_steps = compensated
        v_steps = _positions(pass_proj.min(), pass_proj.max(), True)
    else:
        h_steps = _positions(step_proj.min(), step_proj.max(), True)
        v_steps = compensated
    grid_pts = np.full((len(h_steps), len(v_steps), 3), np.nan)
    # Keep raw grid diagnostics separate from added lane samples.
    rejection_counts = dict(no_hit=0, outside_region=0, back_facing=0, opposite_half=0)
    recovery_counts = dict(isolated=0, recovered=0, unresolved=0)
    # Check the entire mesh, not only the selected triangles. One first-hit query per grid anchor.
    # The original depth envelope is a seed only: do not let its fallback invent a hidden target.
    from app.factory.c24_support import report
    for i, s in enumerate(h_steps):
        report("Adaptive grid sampling",i,len(h_steps))
        for j, p in enumerate(v_steps):
            # Every local seed is bounded by global_depth, and the locator starts
            # outside the entire mesh. Re-scanning the vertices cannot change the
            # first hit; use the same global seed for every ray.
            plane = p * pass_vec + s * step_vec
            point, face = locator.hit(plane, mean_n, global_depth)
            if face < 0:
                rejection_counts["no_hit"] += 1
            elif not selected[face]:
                rejection_counts["outside_region"] += 1
            elif not normals[face] @ mean_n > 1e-8:
                rejection_counts["back_facing"] += 1
            elif not _side_hit_allowed(axis, sign, point, open_shell, midpoint):
                rejection_counts["opposite_half"] += 1
            else:
                grid_pts[i,j] = point + standoff_mm * mean_n
    all_passes = []
    lanes = grid_pts if direction == 'horizontal' else grid_pts.transpose(1,0,2)
    steps = h_steps if direction == 'horizontal' else v_steps
    tangent = pass_vec if direction == 'horizontal' else step_vec
    along_steps = v_steps if direction == 'horizontal' else h_steps
    # Sample between existing grid anchors, rather than extending a singleton
    # on only its source triangle. The grid, lane order and connectors stay intact.
    # Bounded subdivisions preserve the raster and prevent per-triangle micro-passes.
    cross = step_vec if direction == 'horizontal' else pass_vec
    tri_u = (pass_proj if direction == 'horizontal' else step_proj).reshape(-1,3)
    tri_v = (step_proj if direction == 'horizontal' else pass_proj).reshape(-1,3)
    tri_v_bounds = (tri_v.min(axis=1),tri_v.max(axis=1))
    refined_counts = dict(probes=0, depth_splits=0, excluded_faces=initial_count-len(face_indices), support_intervals=0)
    def probe(u, v):
        refined_counts['probes'] += 1
        q, fid = locator.hit(u*tangent + v*cross, mean_n, global_depth)
        if (fid < 0 or not selected[fid] or normals[fid] @ mean_n <= 1e-8
                or not _side_hit_allowed(axis, sign, q, open_shell, midpoint)):
            return None
        return q + standoff_mm*mean_n

    def compatible(a, b, du):
        # Split steep depth discontinuities rather than painting a chord into a cavity.
        # Conservative slope guard (about 72 degrees), not a collision certificate.
        return abs(float((b-a) @ mean_n)) <= 3.0*abs(du)+1e-6

    for i, lane in enumerate(lanes):
        report("Adaptive lane generation",i,len(lanes))
        is_forward = ((i + direction_offset) % 2 == 0)
        valid = np.isfinite(lane).all(axis=1)
        isolated = np.flatnonzero(valid & ~np.r_[False,valid[:-1]] & ~np.r_[valid[1:],False])
        recovery_counts['isolated'] += len(isolated)
        v = float(steps[i])
        samples = []
        for j, u in enumerate(along_steps):
            samples.append((float(u), lane[j] if valid[j] else None, j))
            if j+1 < len(along_steps):
                # Seven interior probes, including gaps between valid anchors.
                for f in np.arange(1,8)/8:
                    x = float(u+(along_steps[j+1]-u)*f)
                    samples.append((x,probe(x,v),None))
        # For a very narrow patch, recover the immediate neighbourhood of a lone
        # original anchor; allow crossing triangle edges if first-hit support stays valid.
        for j in isolated:
            u = float(along_steps[j]); anchor=lane[j]
            for sign_local in (-1,1):
                if not 0 <= j+sign_local < len(along_steps):
                    continue
                delta = float(along_steps[j+sign_local]-u)/8
                for k in range(1,10):
                    x=u+delta/2**k
                    q=probe(x,v)
                    if q is not None and compatible(anchor,q,x-u):
                        mid=probe((x+u)/2,v)
                        if mid is not None and compatible(anchor,mid,(x-u)/2) and compatible(mid,q,(x-u)/2):
                            samples.append((x,q,None))
                            break
        support=projected_lane_support(tri_u,tri_v,v,float(along_steps[0]),float(along_steps[-1]),bounds=tri_v_bounds)
        refined_counts['support_intervals'] += len(support)
        # Probe within each narrow interval, even if no original anchor hits it.
        # Mark the exact projected gaps explicitly rather than interpolate across them.
        for k,(a,b) in enumerate(support):
            margin=min(1e-4,(b-a)*1e-5)
            extras=[(a+b)/2]
            if a>along_steps[0]+1e-8: extras.append(a+margin)
            if b<along_steps[-1]-1e-8: extras.append(b-margin)
            for x in extras:
                if not any(abs(x-t[0])<=1e-8 for t in samples):
                    samples.append((x,probe(x,v),None))
            if k+1<len(support):
                samples.append(((b+support[k+1][0])/2,None,None))
        samples.sort(key=lambda t:t[0])
        runs=[]; current=[]
        for u,q,j in samples:
            if q is None:
                if current: runs.append(current); current=[]
                continue
            if current and not compatible(current[-1][1],q,u-current[-1][0]):
                refined_counts['depth_splits'] += 1
                runs.append(current); current=[]
            current.append((u,q,j))
        if current: runs.append(current)
        recovered=set()
        prepared=[]
        for run in runs:
            if len(run)<2: continue
            points=np.asarray([x[1] for x in run])
            if np.linalg.norm(np.diff(points,axis=0),axis=1).sum()<=1e-9: continue
            recovered.update(x[2] for x in run if x[2] is not None)
            # Preserve original valid anchors; simplify only added collinear probes.
            anchors=[0]+[k for k,x in enumerate(run) if x[2] is not None and 0<k<len(run)-1]+[len(run)-1]
            parts=[rdp_simplify(points[a:b+1],1e-7) for a,b in zip(anchors[:-1],anchors[1:])]
            points=np.vstack([parts[0]]+[part[1:] for part in parts[1:]])
            prepared.append(points)
        recovery_counts['recovered'] += sum(j in recovered for j in isolated)
        recovery_counts['unresolved'] += sum(j not in recovered for j in isolated)
        if not is_forward: prepared=[r[::-1] for r in prepared[::-1]]
        for sub, run in enumerate(prepared):
            # Sample the continuous run, not every triangle-scale microsegment.
            # Geometry-critical knots are added only when the sampled depth error requires it.
            run = resample_adaptive_pass(run, waypoint_spacing_mm, mean_n, tangent, standoff_mm)
            all_passes.append(PaintPass(id=len(all_passes), region_id=region, direction=direction,
                points=run.copy(), is_forward=is_forward, sub_index=sub, slice_position=float(steps[i]),
                normals=np.tile(mean_n,(len(run),1)), tangent=np.tile(tangent,(len(run),1))))
    if not all_passes:
        raise ValueError(f'Adaptive: no visible two-point passes for {region}; try a smaller pitch.')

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

    route = PaintRoute(
        region_id=region, passes=all_passes, connections=connections,
        unit='mm', spacing_mm=spray_width_mm, total_passes=len(all_passes),
        total_length_mm=total_length, spray_normal=mean_n.copy(),
    )
    route._adaptive_sample_rejections = rejection_counts
    route._adaptive_recovery = recovery_counts
    refined_counts["pitch_metric_max"] = max_metric
    refined_counts["compensated_lanes"] = len(steps)
    route._adaptive_refinement = refined_counts
    return route, grid_pts

