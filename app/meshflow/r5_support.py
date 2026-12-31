"""Mesh Flow R5: monotone directional support, independent of Conform.

A bounded analytic support-corridor search checks EVERY original profile
vertex before selecting a candidate. No interpolation across distinct chains.
Exactly one candidate undergoes whole-mesh clearance checks.
"""
from __future__ import annotations

import numpy as np

from app.path.r5_math import angle_stats, corridor_knots, maximal_support_links

from .geometry import unit


def fit_directional_support(surface,outward,standoff,tolerance,geom,reference):
    if len(reference)<=2 or tolerance<=0:return reference
    surface=np.asarray(surface,float);n=unit(outward);origin=surface[0]
    d=unit(surface[-1]-origin-n*((surface[-1]-origin)@n))
    x=(surface-origin)@d;h=(surface-origin)@n
    if len(x)>8192 or np.any(np.diff(x)<=0):return reference
    oh=(reference-origin)@n-standoff;ox=(reference-origin)@d
    if np.any(np.diff(ox)<=0):return reference
    a=np.asarray(angle_stats(np.diff(reference,axis=0)));best=None
    # Both analytic constructions are cheap; only the best is checked against
    # the full mesh. Keep source endpoints fixed, so connector geometry does
    # not move when a support fit improves.
    for solver,kw in ((corridor_knots,{}),(maximal_support_links,{'bias':.5})):
        for reverse in (False,True):
            xx=-x[::-1] if reverse else x;hh=h[::-1] if reverse else h
            first,last=(oh[-1],oh[0]) if reverse else (oh[0],oh[-1])
            try:k,y=solver(xx,hh,hh+tolerance,first,last,**kw)
            except (ValueError,FloatingPointError):continue
            if reverse:k=(len(x)-1-k)[::-1];y=y[::-1]
            if len(k)>len(reference):continue
            p=surface[k]+(standoff+y-h[k])[:,None]*n;p[[0,-1]]=reference[[0,-1]]
            px=(p-origin)@d;ph=(p-origin)@n-standoff
            if not np.isfinite(p).all() or np.any(np.diff(px)<=0):continue
            delta=np.interp(x,px,ph)-h
            if delta.min()<-geom.eps or delta.max()>tolerance+geom.eps:continue
            b=np.asarray(angle_stats(np.diff(p,axis=0)))
            if np.any(b>a+1e-8) or (len(p)==len(reference) and not np.any(b<a-1e-7)):continue
            score=(float(b[0]),float(b[1]),len(p))
            if best is None or score<best[0]:best=(score,p)
    if best is None:return reference
    p=best[1];clearance=max(geom.eps*10,min(.5,standoff*.05))
    if all(geom.exterior_segment(a,b,n,clearance) for a,b in zip(p[:-1],p[1:])):return p
    return reference


def improve_regional_support(base,mesh,geom,d,s,n,h,pitch,clearance):
    from copy import copy
    from dataclasses import replace
    from time import perf_counter

    from app.path.face_grid_coverage import estimate_coverage
    from app.path.r5_conform_planner import NewMotionGuard
    from app.path.r5_coverage import FootprintWitness, keeps_gui_samples
    from app.path.r5_pattern import better_route

    from .core_generator import _arc_length
    from .diagnostics import estimate_sampled_reach
    from .overlap_resolver import find_conflict
    start=perf_counter(); profiles=base._meshflow_source_profiles
    if not np.isfinite(clearance) or clearance<0:return base
    guard=NewMotionGuard(base,mesh,clearance,geometry=geom)
    candidates=[]
    for i,p in enumerate(base.passes):
        if len(p.points)<3:continue
        geom.checkpoint()
        chain=profiles.get((float(p.slice_position),int(p.sub_index)))
        if chain is None:continue
        ref=p.points if p.is_forward else p.points[::-1]
        alt=fit_directional_support(chain,n,h,base._meshflow_diagnostics['fit_tolerance'],geom,ref)
        if alt is ref:continue
        if not p.is_forward:alt=alt[::-1].copy()
        if not all(guard.clear(a,b) for a,b in zip(alt[:-1],alt[1:])):continue
        new=replace(p,points=alt,normals=np.repeat(n[None,:],len(alt),axis=0),tangent=np.repeat(p.tangent[:1],len(alt),axis=0))
        saving=angle_stats(np.diff(p.points,axis=0))[0]-angle_stats(np.diff(new.points,axis=0))[0]
        candidates.append((-saving,i,new))
    if not candidates:return base
    ids=base._meshflow_selected_faces;w=FootprintWitness(mesh,ids,mesh.face_normals,pitch,h,base.passes,unsigned=True)
    passes=list(base.passes);changed=0
    for _,i,new in sorted(candidates,key=lambda x:x[:2]):
        geom.checkpoint()
        if w.replace([passes[i]],[new]):passes[i]=new;changed+=1
    if not changed:return base
    candidate=copy(base);candidate.passes=passes
    if not better_route(base,candidate,d) or find_conflict(passes,checkpoint=geom.checkpoint) is not None:return base
    if not guard.accepts(candidate):return base
    before=estimate_coverage(mesh,ids,[base],pitch,h,unsigned_facing=True,return_sample_hits=True)
    after=estimate_coverage(mesh,ids,[candidate],pitch,h,unsigned_facing=True,return_sample_hits=True)
    if not keeps_gui_samples(before,after):return base
    candidate._meshflow_diagnostics=dict(base._meshflow_diagnostics)
    length=sum(_arc_length(p.points) for p in passes)
    candidate.total_length_mm=length+sum(_arc_length(c.points) for c in candidate.connections)
    candidate._meshflow_diagnostics.update(r5_support_fits=changed,r5_verified=True,r5_coverage_delta_pp=after['percent']-before['percent'],
        paint_waypoints=sum(len(p.points) for p in passes),paint_distance=length,
        sampled_reach=estimate_sampled_reach(mesh,ids,passes,n,d,s,base.spacing_mm,geom),
        r5_optional_seconds=perf_counter()-start)
    return candidate
