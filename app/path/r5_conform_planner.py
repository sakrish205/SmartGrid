"""R5 Conform: bounded lane adaptation with incremental footprint witnesses.

V6 remains authoritative. Only geometrically problematic lanes are rebuilt,
using the same surface slices and standoff/visibility predicates. Optional
choices share a mesh index and one coverage witness map. All accepted changes
are independently checked against the actual GUI coverage mask. This is an
experimental geometric planner, not robot certification.
"""
from __future__ import annotations

from collections import Counter
from copy import copy
from dataclasses import replace

import numpy as np

from app.path.local_normals import build_tcp_frames
from app.path.path_model import Connection
from app.path.r5_coverage import FootprintWitness, keeps_gui_samples
from app.path.r5_pattern import (
    RouteScorer,
    better_route,
    choose_positions,
    placement_valid,
)


def _length(p):return float(np.linalg.norm(np.diff(p.points,axis=0),axis=1).sum())


def _target(p,h):return np.asarray(p.points)-h*np.asarray(p.normals)


def _jiggle(p,width):
    v=np.diff(p.points,axis=0);length=np.linalg.norm(v,axis=1)
    if len(v)<3 or np.any(length<=1e-10):return False
    v=v/length[:,None];c=np.cross(v[:-1],v[1:]);dot=np.sum(v[:-1]*v[1:],axis=1)
    ang=np.arctan2(np.linalg.norm(c,axis=1),dot)
    # Opposed short-scale changes are a stronger oscillation cue than genuine
    # monotone curvature. This is a trigger only, never a safety tolerance.
    return bool(np.any((np.sum(c[:-1]*c[1:],axis=1)<0)&(ang[:-1]>np.deg2rad(15))&
                       (ang[1:]>np.deg2rad(15))&(length[1:-1]<width/4)))


def _route(base,passes):
    out=copy(base)
    out.passes=[replace(p,id=i) for i,p in enumerate(passes)]
    out.connections=[Connection(i,a.id,b.id,np.array([a.points[-1],b.points[0]]),False)
                     for i,(a,b) in enumerate(zip(out.passes[:-1],out.passes[1:]))]
    out.total_passes=len(out.passes);out.total_length_mm=sum(_length(p) for p in out.passes)
    return out


def _edges(route):
    for p in [*route.passes,*route.connections]:
        for a,b in zip(p.points[:-1],p.points[1:]):yield a,b


def _edge_key(a,b):
    x=np.asarray(a,float).tobytes();y=np.asarray(b,float).tobytes();return min((x,y),(y,x))


class NewMotionGuard:
    def __init__(self,base,mesh,clearance,*,geometry=None):
        from app.meshflow.geometry import Geometry
        if not np.isfinite(clearance) or clearance<0:raise ValueError('Invalid nozzle radius')
        self.geom=geometry if geometry is not None else Geometry(mesh);self.clearance=clearance
        self.old_paint={_edge_key(a,b) for p in base.passes for a,b in zip(p.points[:-1],p.points[1:])}
        self.old_connectors={_edge_key(a,b) for p in base.connections for a,b in zip(p.points[:-1],p.points[1:])}
        self.cache={}
    def clear(self,a,b,*,connector=False):
        key=_edge_key(a,b)
        if key in (self.old_connectors if connector else self.old_paint) or np.linalg.norm(a-b)<=self.geom.eps:return True
        if key not in self.cache:
            g=self.geom
            valid=not g._watertight or (g.inside(a) is False and g.inside(b) is False)
            self.cache[key]=bool(valid and g.segment_clear(a,b,self.clearance))
        return self.cache[key]
    def accepts(self,route):
        return (all(self.clear(a,b) for p in route.passes for a,b in zip(p.points[:-1],p.points[1:])) and
                all(self.clear(a,b,connector=True) for c in route.connections for a,b in zip(c.points[:-1],c.points[1:])))


def _same_ends(a,b):
    return bool(b.passes and np.array_equal(a.passes[0].points[0],b.passes[0].points[0]) and
                np.array_equal(a.passes[-1].points[-1],b.passes[-1].points[-1]))


def adapt_conform(base,args,locator,max_angle):
    from app.path import conform_refinement as conform
    from app.path.adaptive_refinement import (
        adaptive_surface_basis,
        classify_adaptive_regions,
        exterior_normals,
        exterior_side_candidates,
        visible_coverage_faces,
    )
    from app.path.face_grid_coverage import estimate_coverage
    from app.path.generation_service import (
        active_generation_profile as get_active_profile,
    )
    from app.path.r5_zones import _locally_supported, fixed_end_zone_order
    region,faces,mesh,up,width,offset,spacing,h,direction=args
    records=getattr(base,'_r5_lane_records',[])
    if not 2<=len(records)<=32 or not 2<=len(base.passes)<=128:return base
    # Preserve ordinary V6 patterns without expensive alternate generation.
    fragmented=sum(len(row[1])>1 for row in records)
    oscillating=sum(_jiggle(p,width) for p in base.passes)
    short=sum(_length(p)<=width*.5 for p in base.passes)
    if (fragmented<2 or not short) and oscillating<2:return base
    profile=get_active_profile();clearance=profile.nozzle_radius_mm if profile else 0.
    if not np.isfinite(clearance) or clearance<0:return base
    selected=exterior_side_candidates(mesh,region,faces,up)
    if not len(selected):return base
    n,d,s=adaptive_surface_basis(region,selected,mesh,up)
    if direction=='vertical':d,s=s,d
    field=exterior_normals(mesh);selected=selected[field[selected]@n>1e-8]
    if not len(selected):return base
    # The GUI report derives eligibility from the canonical refined region.
    # Also protect a direct API caller's supplied region, if it differs.
    canonical=classify_adaptive_regions(mesh,up)[region]
    eligible=visible_coverage_faces(mesh,[(region,canonical)],up)
    if not np.array_equal(np.unique(faces),canonical):
        eligible=np.union1d(eligible,visible_coverage_faces(mesh,[(region,faces)],up))
    if not len(eligible):return base
    positions=np.array([row[0] for row in records]);span=mesh.triangles[selected]@s
    lo,hi=float(span.min()),float(span.max())
    proposed=choose_positions(mesh,selected,d,s,positions,width,uniform=False)
    witnesses=FootprintWitness(mesh,eligible,field,width,h,base.passes)
    guard=NewMotionGuard(base,mesh,clearance)
    current=list(base.passes);active=base;chosen=list(records);pos=positions.copy()
    count=Counter();scorer=RouteScorer(d)
    def accept(candidate,old,new):
        nonlocal active,current
        out=_route(base,candidate)
        if not _same_ends(base,out) or not scorer.better(active,out):return False
        if not guard.accepts(out):return False
        if not witnesses.replace(old,new):return False
        active=out;current=list(candidate);return True
    # Rebuild only changed slots. A failed shifted slot retains its V6 solution.
    from app.factory.c24_support import report
    for i,(station,old,_,_) in enumerate(records):
        report("Conform refinement",i,len(records))
        if not old:continue
        if len(old)==1 and not _jiggle(old[0],width) and np.allclose(proposed[i],station,rtol=0,atol=1e-8):continue
        if not any(len(p.points)>2 for p in old) and np.allclose(proposed[i],station,rtol=0,atol=1e-8):continue
        if abs(proposed[i]-station)<=1e-8:continue
        trial_positions=[float(proposed[i])]
        for new_pos in trial_positions:
            placement=pos.copy();placement[i]=new_pos
            if not placement_valid(placement,lo,hi,width):continue
            # Preserve original serpentine direction in this lane slot.
            local=list(args);local[5]=0 if old[0].is_forward else 1
            trial=conform._generate_raster(*local,locator=locator,max_orientation_change_deg=max_angle,
                                          _positions=[new_pos],_adapt=True)
            if not trial.passes:continue
            # Do not enlarge the original reported omissions to improve appearance.
            old_diag=records[i][2];new_diag=trial._conform_diagnostics
            if trial._conform_rejected_chains>records[i][3] or new_diag.get('unrecovered_slice_length_mm',0.)>old_diag.get('unrecovered_slice_length_mm',0.)+1e-7:continue
            start=next((j for j,p in enumerate(current) if p is old[0]),None)
            if start is None:continue
            candidate=current[:start]+trial.passes+current[start+len(old):]
            if accept(candidate,old,trial.passes):
                chosen[i]=(new_pos,trial.passes,new_diag,trial._conform_rejected_chains);pos=placement
                count['r5_adapted_lanes']+=1
                if abs(new_pos-station)>1e-8:count['r5_shifted_lanes']+=1
                break
    # Direct TCP chord construction with independent local aim interpolation.
    # A single incremental coverage map guards every candidate. No R1–R4
    # route-refinement pipelines run here.
    from app.path.r5_conform import fit_target_chords
    allowed=np.zeros(len(mesh.faces),bool);allowed[selected]=True
    axis,sign=conform._resolve_face_map(up)[region]
    half=None if mesh.is_watertight else float(mesh.bounds[:,axis].mean())
    for p in list(current):
        if not _jiggle(p,width):continue
        alt=fit_target_chords(p,locator,guard.geom,allowed,field,d,s,base.spray_normal,width,h,max_angle,clearance,side_axis=axis,side_sign=sign,half=half)
        if alt is p:continue
        i=next((j for j,x in enumerate(current) if x is p),None)
        if i is not None and accept(current[:i]+[alt]+current[i+1:],[p],[alt]):count['r5_target_chords']+=1
    # Short segments are candidates only; both a local target witness and the
    # incremental full-mask witness must survive. Endpoints of the region stay
    # fixed for safe cross-region merging. No bridge with gun-on motion.
    for p in sorted(current[1:-1],key=_length)[:8]:
        if not any(x is p for x in current) or _length(p)>width/2:continue
        candidate=[x for x in current if x is not p]
        if _locally_supported(p,candidate,width,h,max_angle) and accept(candidate,[p],[]):count['r5_redundant_strokes']+=1
    # Evaluate genuine terminal hooks as one bounded batch, no whole coverage
    # recomputation per proposal. Trim only a continuous end portion.
    for p in list(current):
        if len(p.points)<3 or not _jiggle(p,width):continue
        i=next((j for j,x in enumerate(current) if x is p),None)
        if i is None:continue
        q=_target(p,h);arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(q,axis=0),axis=1))]
        options=[]
        for end in (False,True):
            if (not end and i==0) or (end and i==len(current)-1):continue
            for k in range(1,min(len(q)-1,9)):
                j=len(q)-1-k if end else k
                if (arc[-1]-arc[j] if end else arc[j])>width/4:break
                keep=slice(None,j+1) if end else slice(j,None)
                drop=slice(j,None) if end else slice(None,j+1)
                pp,nn=p.points[keep],p.normals[keep];t=build_tcp_frames(pp,nn)
                if np.any(np.linalg.norm(t,axis=1)<.99):continue
                trimmed=replace(p,points=pp.copy(),normals=nn.copy(),tangent=t)
                removed=replace(p,points=p.points[drop].copy(),normals=p.normals[drop].copy())
                candidate=current[:i]+[trimmed]+current[i+1:]
                if scorer.better(active,_route(base,candidate)):options.append((k,trimmed,removed,candidate))
        for _,trimmed,removed,candidate in sorted(options,key=lambda r:-r[0]):
            if _locally_supported(removed,candidate,width,h,max_angle) and accept(candidate,[p],[trimmed]):
                count['r5_terminal_hooks']+=1;break
    # Fixed-end local zone insertion; no cross-component route is accepted
    # just because it has a short endpoint-distance estimate.
    candidate=fixed_end_zone_order(current,d,width,h,guard)
    out=_route(base,candidate)
    if _same_ends(base,out) and scorer.better(active,out) and guard.accepts(out):
        active=out;current=candidate;count['r5_coherent_order']+=1
    if active is base:return base
    # Independent final estimator uses GLOBAL nearest-12 semantics. It can
    # reject the incremental proxy due to neighboring normal incompatibility.
    before=estimate_coverage(mesh,eligible,[base],width,h,normal_field=field,return_sample_hits=True)
    after=estimate_coverage(mesh,eligible,[active],width,h,normal_field=field,return_sample_hits=True)
    if not keeps_gui_samples(before,after) or not guard.accepts(active) or not better_route(base,active,d):return base
    diagnostics=Counter()
    for _,_,di,_ in chosen:diagnostics.update(di)
    diagnostics.update(count)
    diagnostics['r5_coverage_delta_pp']=after['percent']-before['percent']
    diagnostics['r5_verified']=1
    active._conform_diagnostics=dict(diagnostics)
    active._conform_rejected_chains=sum(x[3] for x in chosen)
    active._r5_lane_records=chosen
    active._r5_reference=base;active._r5_context=(mesh,faces,up,width,h,clearance)
    return active
