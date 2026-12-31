"""Opt-in global preview planner; existing single-region API stays unchanged.
No home positions or robot configuration are invented. Transfers are certified
relative to at least one outward direction along each complete segment.
"""
from dataclasses import replace

import numpy as np

from app.path.path_model import Connection, MotionSegmentKind, PaintRoute, ProcessState

from .core_generator import _arc_length, _generate
from .geometry import Geometry, unit
from .overlap_resolver import find_conflict, unique_strokes


def _transfer(a,b,n,m,g,c):
    """Bounded exterior-box routing, not an all-pairs visibility graph.

    Every emitted segment uses the existing full-mesh exterior predicate.
    Long direct diagonals are deliberately not searched: their broad-phase
    bounding boxes can span most of a dense workpiece.
    """
    a,b=np.asarray(a,float),np.asarray(b,float)
    n,m=unit(n),unit(m)
    lo,hi=np.asarray(g.mesh.bounds,float)
    margin=max(1.,2*c,16*g.eps)
    low,high=lo-margin,hi+margin
    def check(p,q,v):
        g.checkpoint()
        return g.exterior_segment(p,q,v,c)
    # Only short direct moves, or moves sharing an exterior support plane.
    if np.linalg.norm(b-a)<=max(margin,0.25*np.linalg.norm(hi-lo)):
        for v in (n,m):
            if check(a,b,v):return np.array([a,b]),[v]
    def escape(p,v):
        axis=int(np.argmax(np.abs(v))); sign=1. if v[axis]>0 else -1.
        target=high[axis] if sign>0 else low[axis]
        distance=max(0.,(target-p[axis])/v[axis])
        q=p+distance*v
        # Only correct roundoff at the chosen support plane, outward.
        if sign*(q[axis]-target)<0:q[axis]=target
        normal=np.eye(3)[axis]*sign
        if np.linalg.norm(q-p)>g.eps and not check(p,q,v):
            raise ValueError('Mesh Flow: endpoint escape failed exterior validation')
        return q,axis,sign,normal
    u,i,si,ni=escape(a,n); w,j,sj,nj=escape(b,m)
    pts=[a]; cert=[]
    def append(q,v):
        if np.linalg.norm(q-pts[-1])<=g.eps:return
        if not check(pts[-1],q,v):
            raise ValueError('Mesh Flow: exterior-box segment failed validation')
        pts.append(np.array(q));cert.append(np.array(v))
    append(u,n)
    if i==j and si==sj:
        append(w,ni)
    elif i!=j:
        # Intersection of two exterior half-spaces. Both legs stay outside
        # the entire mesh in one coordinate; no diagonal through the box.
        corner=u.copy();corner[j]=w[j]
        append(corner,ni);append(w,nj)
    else:
        # Opposite faces: use the closest of four perpendicular support
        # planes. The middle leg is entirely outside that plane.
        options=[(k,t) for k in range(3) if k!=i for t in (-1.,1.)]
        k,t=min(options,key=lambda kt:abs(u[kt[0]]-(high[kt[0]] if kt[1]>0 else low[kt[0]]))+abs(w[kt[0]]-(high[kt[0]] if kt[1]>0 else low[kt[0]])))
        plane=high[k] if t>0 else low[k]
        x=u.copy();y=w.copy();x[k]=plane;y[k]=plane
        append(x,ni);append(y,np.eye(3)[k]*t);append(w,nj)
    append(b,m)
    # If the last point was within numerical epsilon, retain exact endpoint
    # rather than silently returning a different endpoint.
    if not np.array_equal(pts[-1],b):
        if len(pts)<2 or not check(pts[-2],b,cert[-1]):
            raise ValueError('Mesh Flow: exact endpoint validation failed')
        pts[-1]=b.copy()
    return np.asarray(pts),cert


def generate_global_route(mesh_data,regions,lane_pitch_strategy,explicit_pitch_mm,
                          waypoint_spacing_mm=0.,user_direction=None,standoff_mm=0.):
    """Host must call once with all regions, instead of looping the legacy API.
    user_direction can be a dict keyed by region ID or a shared vector.
    Preview route only: mixed-normal exporter integration is not certified.
    """
    if not regions:raise ValueError('Mesh Flow: no selected regions')
    from time import perf_counter
    start=perf_counter()
    import os
    timeout=float(os.environ.get('SMARTGRID_MESH_FLOW_TIMEOUT_S','180'))
    if not np.isfinite(timeout) or timeout<0:
        raise ValueError('SMARTGRID_MESH_FLOW_TIMEOUT_S must be a finite nonnegative number')
    print(f'Mesh Flow: building shared index for {len(mesh_data.trimesh_mesh.faces):,} triangles; regions={[r.region_id for r in regions]}; budget={timeout:g}s (0=unlimited)',flush=True)
    geom=Geometry(mesh_data.trimesh_mesh)
    geom.deadline=start+timeout if timeout else None
    geom.checkpoint('shared geometry ready')
    # Reject externally assembled overlapping masks rather than quietly
    # deleting requested coverage. build_regions resolves named overlaps.
    seen=np.zeros(len(geom.mesh.faces),dtype=bool)
    for region in regions:
        ids=np.asarray(region.face_indices,dtype=int)
        if seen[ids].any():raise ValueError("Mesh Flow: overlapping region face masks; build selected regions together")
        seen[ids]=True
    routes=[]
    from app.factory.c24_support import report
    for i,r in enumerate(regions,1):
        report("Mesh Flow regions",i-1,len(regions))
        geom.checkpoint(f"region {i}/{len(regions)} {r.region_id}: {len(r.face_indices):,} selected faces")
        d=user_direction.get(r.region_id) if isinstance(user_direction,dict) else user_direction
        routes.append(_generate(mesh_data,r,lane_pitch_strategy,explicit_pitch_mm,waypoint_spacing_mm,d,standoff_mm,geometry=geom))
    report("Mesh Flow route assembly")
    references=[getattr(r,'_r5_reference',r) for r in routes]
    if all(a is b for a,b in zip(references,routes)):
        return _assemble(routes.copy(),geom,seen,standoff_mm,start)
    baseline=_assemble(references.copy(),geom,seen,standoff_mm,start)
    from app.path.face_grid_coverage import estimate_meshflow_coverage
    from app.path.r5_conform_planner import NewMotionGuard
    from app.path.r5_pattern import better_route
    from app.path.surface_hybrid import compare_reports
    from app.robot.robot_profile import get_active_profile

    from .lane_planner import resolve_lane_pitch
    profile=mesh_data._factory_profile if hasattr(mesh_data,"_factory_profile") else get_active_profile()
    clearance=profile.nozzle_radius_mm if profile else 0.
    width=resolve_lane_pitch(explicit_pitch_mm,lane_pitch_strategy)
    accepted=references.copy();best=baseline;rejections=[];count=0
    before=estimate_meshflow_coverage(geom.mesh,[baseline],width,standoff_mm,return_sample_hits=True)
    guard=NewMotionGuard(baseline,geom.mesh,clearance,geometry=geom)
    for i,route in enumerate(routes):
        if route is references[i]:continue
        geom.checkpoint()
        trial=accepted.copy();trial[i]=route
        try:
            candidate=_assemble(trial.copy(),geom,seen,standoff_mm,start)
            after=estimate_meshflow_coverage(geom.mesh,[candidate],width,standoff_mm,return_sample_hits=True)
            preserve=np.array_equal(before['face_ids'],after['face_ids']) and compare_reports(before,after)
            improved=after['percent']>before['percent'] if getattr(route,'_v753_coverage_candidate',False) else better_route(best,candidate)
            if not preserve or not improved:raise ValueError('coverage preservation or improvement gate')
            if not guard.accepts(candidate):raise ValueError('global motion guard')
            accepted=trial;best=candidate;before=after;count+=1
        except ValueError as exc:
            rejections.append(f'{route.region_id}: {exc}')
    best._meshflow_diagnostics.update(r5_global_verified=bool(count),r5_global_fallback=not count,v7532_accepted_regions=count,v7532_global_rejections=rejections,v7532_trial_diagnostics=[r._meshflow_diagnostics for r in routes])
    print('Mesh Flow recovery:',count,'accepted regions;',rejections,flush=True)
    return best


def _assemble(routes,geom,seen,standoff_mm,start):
    from time import perf_counter
    # Preserve regional raster order, select nearest next region by its
    # existing entry point. Never reverse a pass without its frame metadata.
    geom.checkpoint("regional planning complete; inter-region transfers")
    clearance=max(r._meshflow_diagnostics['clearance'] for r in routes)
    order=[routes.pop(0)]
    transfers=[];verified_transfer_stats=[]
    while routes:
        prev=order[-1].passes[-1];last=prev.points[-1]
        # Preview.6B: preserve the original nearest-safe choice unless a
        # bounded additional *verified* transfer is strictly shorter.
        from .verified_region_order import choose_verified_transfer
        endpoints=[r.passes[0].points[0] for r in routes]
        def certified_transfer(k, last=last, prev=prev):
            entry=routes[k].passes[0]
            t0=perf_counter()
            geom.checkpoint(f"transfer {order[-1].region_id} -> {routes[k].region_id}")
            try:
                if np.linalg.norm(last-entry.points[0])<=geom.eps:
                    result=None
                else:
                    result=_transfer(last,entry.points[0],unit(prev.normals[-1]),unit(entry.normals[0]),geom,clearance)
                print(f"Mesh Flow: transfer certified in {perf_counter()-t0:.2f}s",flush=True)
                return result
            except ValueError as exc:
                print(f"Mesh Flow: transfer rejected after {perf_counter()-t0:.2f}s: {exc}",flush=True)
                raise
        k,transfer,choice=choose_verified_transfer(last,endpoints,certified_transfer,eps=geom.eps,max_extra=2)
        verified_transfer_stats.append(choice)
        transfers.append(transfer);order.append(routes.pop(k))
    passes=[];connections=[];certificates={};selected={};clearance=max(r._meshflow_diagnostics['clearance'] for r in order)
    for ri,r in enumerate(order):
        # retain local pass IDs only for local lookup, reassign globally.
        offset=len(passes)
        if passes:
            a=passes[-1]; b=r.passes[0]
            if np.linalg.norm(a.points[-1]-b.points[0])>geom.eps:
                pts,cert=transfers[ri-1]
                c=Connection(len(connections),a.id,offset,pts,True,MotionSegmentKind.REGION_TRANSIT,ProcessState(gun_on=False))
                certificates[c.id]=cert;connections.append(c)
        for p in r.passes:
            p=replace(p,id=offset+p.id);passes.append(p);selected[p.id]=r._meshflow_selected_faces
        for c in r.connections:
            c=replace(c,id=len(connections),from_pass_id=offset+c.from_pass_id,to_pass_id=offset+c.to_pass_id)
            certificates[c.id]=[r.spray_normal]*(len(c.points)-1);connections.append(c)
    records=[(0,i,True,p.points) for i,p in enumerate(passes)]
    if unique_strokes(records,geom.eps)[1]:raise ValueError('Mesh Flow: duplicate stroke across regions; review selection')
    geom.checkpoint("global painting intersection check")
    conflict=find_conflict(passes, checkpoint=geom.checkpoint)
    if conflict is not None:raise ValueError(f"Mesh Flow: cross-region painting intersection {conflict}; route rejected rather than dropping coverage")
    geom.checkpoint("global continuity and clearance validation")
    by_pair={(c.from_pass_id,c.to_pass_id):c for c in connections}
    for p,q in zip(passes[:-1],passes[1:]):
        c=by_pair.get((p.id,q.id))
        if c is None:
            if np.linalg.norm(p.points[-1]-q.points[0])>geom.eps:raise ValueError('Mesh Flow: disconnected global sequence')
        else:
            if not np.allclose(c.points[0],p.points[-1],atol=geom.eps,rtol=0) or not np.allclose(c.points[-1],q.points[0],atol=geom.eps,rtol=0):raise ValueError('Mesh Flow: invalid global endpoints')
            if not all(geom.exterior_segment(a,b,n,clearance) for a,b,n in zip(c.points[:-1],c.points[1:],certificates[c.id])):raise ValueError('Mesh Flow: global connector failed validation')
    route=PaintRoute('MESH_FLOW_GLOBAL',passes,connections,'mm',float(min(r.spacing_mm for r in order)),len(passes),sum(_arc_length(p.points) for p in [*passes,*connections]),order[0].spray_normal)
    route._meshflow_global_start=passes[0].points[0].copy();route._meshflow_global_end=passes[-1].points[-1].copy()
    route._meshflow_selected_faces=np.flatnonzero(seen);route._meshflow_nominal_standoff=standoff_mm
    route._meshflow_pass_faces=selected;route._meshflow_connector_normals=certificates
    route._meshflow_diagnostics={'cache_hits':geom.cache_hits,'cache_misses':geom.cache_misses,'global_preview_only':True,'region_order':[r.region_id for r in order],'rejected_intervals':sum(r._meshflow_diagnostics['rejected_intervals'] for r in order),'clearance':clearance,'paint_passes':len(passes),'connectors':len(connections),'regional_diagnostics':[r._meshflow_diagnostics for r in order],'total_seconds':perf_counter()-start}
    route._meshflow_diagnostics['v756b_verified_transition_choices']=verified_transfer_stats
    geom.checkpoint(f"complete: {len(passes)} passes, {len(connections)} connectors, {perf_counter()-start:.2f}s, reused checks={geom.cache_hits}")
    return route
