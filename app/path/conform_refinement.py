"""Opt-in Conform: actual plane intersections, visible runs, local-normal TCPs.

Visibility and clearance are sampled geometry checks, not robot certification.
The Original Conform implementation and connector construction stay untouched.
"""
from __future__ import annotations

from collections import Counter
from dataclasses import replace

import numpy as np
import trimesh

from app.path.adaptive_refinement import (
    FirstSurface,
    adaptive_surface_basis,
    exterior_normals,
    exterior_side_candidates,
)
from app.path.face_grid_generator import (
    _compute_surface_basis,
    _get_basis_faces,
    _resolve_face_map,
)
from app.path.local_normals import build_tcp_frames
from app.path.path_model import Connection, PaintPass, PaintRoute
from app.path.resampler import resample_arc
from app.path.stitcher import stitch_segments


def _unit(a):
    a = np.asarray(a, float)
    return a / np.maximum(np.linalg.norm(a, axis=-1, keepdims=True), 1e-12)


from app.path.conform_queries import closest_evidence, directional_evidence
from app.path.generation_cache import (
    cached_query,
    cached_validated_runs,
    generation_cache,
    scoped_first_surface,
)


def _distance(locator, p):
    _, fid, distance = closest_evidence(locator, p)
    return distance if fid >= 0 else np.inf


def _visible(locator, p, n, tol):
    q, fid = locator.hit(p - (p @ n)*n, n, float(p @ n))
    return fid >= 0 and np.linalg.norm(q-p) <= tol


@cached_query
def _local_target_visible(locator, tcp, target, normal):
    # Check the actual spray direction from the TCP, not from a distant plane.
    c=locator.core
    t,sub,cid=c.mutable(0.),c.mutable(0),c.mutable(-1)
    x=[0.,0.,0.]; pc=[0.,0.,0.]
    eps=max(1e-6,locator.radius*1e-8)
    hit=locator.loc.IntersectWithLine(tcp,target-normal*eps*4,1e-8,t,x,pc,sub,cid,locator.cell)
    return bool(hit) and np.linalg.norm(np.asarray(x)-target)<=eps*4


def _sample_chains(segments, ids, mesh, locator, n, axis, sign, half, probe, diagnostics=None):
    """Clip each slice segment to the selected half and keep visible subsegments."""
    accepted, endpoint_normals = [], {}
    edges=set()
    diagnostics = diagnostics if diagnostics is not None else Counter()
    face_normals=exterior_normals(mesh)
    tol = max(1e-6, locator.radius * 1e-8)
    def key(p): return tuple(np.round(p / 1e-4).astype(np.int64))
    for (a,b), fid in zip(segments, ids):
        a,b = a.copy(),b.copy()
        if half is not None:
            da,db = sign*(a[axis]-half),sign*(b[axis]-half)
            if max(da,db)<0: continue
            if da<0: a = a+(b-a)*(-da/(db-da))
            elif db<0: b = a+(b-a)*(da/(da-db))
        length = np.linalg.norm(b-a)
        if length < 1e-7: continue
        count = max(1,int(np.ceil(length/probe)))
        nodes = a+np.linspace(0,1,count+1)[:,None]*(b-a)
        normal = face_normals[fid]
        for x,y in zip(nodes[:-1],nodes[1:]):
            if not all(_visible(locator,x+t*(y-x),n,tol) for t in (.01,.5,.99)):
                diagnostics["regional_visibility"] += 1
                diagnostics["regional_visibility_rejected_length_mm"] += float(np.linalg.norm(y-x))
                continue
            edge=tuple(sorted((key(x),key(y))))
            if edge[0] == edge[1]: continue
            if edge not in edges:
                accepted.append([x,y]); edges.add(edge)
            else:
                diagnostics["duplicate_slice_edge"] += 1
            for p in (x,y):
                bucket=endpoint_normals.setdefault(key(p),{})
                bucket[int(fid)]=normal
    for chain in stitch_segments(np.asarray(accepted)):
        normals=[]
        for p in chain:
            local=np.asarray(list(endpoint_normals[key(p)].values()))
            # Averaging only coincident eligible slice faces avoids unrelated rear faces.
            normals.append(_unit(local.sum(axis=0)))
        yield chain,np.asarray(normals)


def _recover_offset_normals(surface, normals, h, locator, diagnostics,
                            regional_normal, axis, sign, max_angle):
    """Try bounded spray-axis corrections at failed nominal-normal offsets.

    The target stays on the same eligible slice. A correction is a tool aim,
    not a claim that the underlying triangle normal changed. No relaxation of
    nearest-mesh standoff or first-target visibility is permitted.
    """
    if h <= 0:
        return normals
    tolerance = max(.001, min(1., .1*h))
    limit = min(15., float(max_angle))
    angles = sorted({min(a, limit) for a in (2., 5., 10., 15.)})
    out = normals.copy()
    for i, (q, normal) in enumerate(zip(surface, normals)):
        if np.linalg.norm(normal) < .99:
            continue
        x = q + h*normal
        c = locator.core
        closest = [0., 0., 0.]
        cid, sub, d2 = c.mutable(-1), c.mutable(0), c.mutable(0.)
        locator.loc.FindClosestPoint(x, closest, locator.cell, cid, sub, d2)
        if int(cid) < 0 or float(d2) >= (h-tolerance)**2:
            continue
        away = _unit(x-np.asarray(closest))
        v = away-normal*np.dot(away, normal)
        if np.linalg.norm(v) < 1e-8:
            v=regional_normal-normal*np.dot(regional_normal,normal)
        if np.linalg.norm(v) < 1e-8:
            basis=np.eye(3)[np.argmin(np.abs(normal))]
            v=basis-normal*np.dot(basis,normal)
        v = _unit(v)
        w = _unit(np.cross(normal,v))
        def attempt(directions, normal=normal, q=q):
            for angle in angles:
                a = np.deg2rad(angle)
                for direction in directions:
                    candidate = _unit(np.cos(a)*normal+np.sin(a)*direction)
                    # Keep the aim on the selected outward hemisphere.
                    if candidate@regional_normal <= 1e-8 or sign*candidate[axis] <= 1e-8:
                        continue
                    tcp = q+h*candidate
                    if (abs(_distance(locator,tcp)-h) <= tolerance and
                            _local_target_visible(locator,tcp,q,candidate)):
                        return candidate
            return None
        # Preserve the former correction when it works; otherwise search a
        # bounded set of alternate azimuths within the same tilt limit.
        candidate=attempt([v])
        if candidate is None:
            directions=[np.cos(t)*v+np.sin(t)*w for t in np.deg2rad([45,-45,90,-90,135,-135,180])]
            candidate=attempt(directions)
            if candidate is not None: diagnostics['alternate_offset_normal']+=1
        if candidate is not None:
            out[i]=candidate
            diagnostics['corrected_offset_normal']+=1
    return out


def _preserves_ranges(original, candidate):
    """Require corrected recovery to retain every previously accepted interval."""
    def union(ranges):
        merged=[]
        for a,b in sorted(ranges):
            if merged and a <= merged[-1][1]+1e-9:
                merged[-1]=(merged[-1][0],max(b,merged[-1][1]))
            else:
                merged.append((a,b))
        return merged
    old,new=union(original),union(candidate)
    if any(not any(c<=a+1e-9 and d>=b-1e-9 for c,d in new) for a,b in old):
        return False
    return sum(b-a for a,b in new)>sum(b-a for a,b in old)+1e-9


def _resample(surface, normals, spacing, h, max_angle=15.):
    """Keep geometry/normal-critical knots; zero selects automatic endpoints."""
    tcp = surface+h*normals
    arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(tcp,axis=0),axis=1))]
    keep=np.r_[True,np.diff(arc)>1e-9]
    surface,normals,tcp,arc=surface[keep],normals[keep],tcp[keep],arc[keep]
    if len(arc)<2: return None
    schedule=np.linspace(0.,arc[-1],(max(1,int(np.ceil(arc[-1]/spacing)))+1) if spacing>0 else 2)
    knots=np.unique(np.r_[arc,schedule])
    q=np.column_stack([np.interp(knots,arc,surface[:,k]) for k in range(3)])
    n=_unit(np.column_stack([np.interp(knots,arc,normals[:,k]) for k in range(3)]))
    p=q+h*n
    fixed=np.searchsorted(knots,schedule); chosen=set(fixed.tolist())
    tolerance=max(1e-8,min(.3,.01*spacing,.05*h) if spacing>0 else min(.3,.05*h)) if h>0 else .3
    stack=list(zip(fixed[:-1],fixed[1:]))
    while stack:
        a,b=stack.pop()
        if b-a<2: continue
        f=((knots[a+1:b]-knots[a])/(knots[b]-knots[a]))[:,None]
        err=np.linalg.norm(p[a+1:b]-(p[a]+f*(p[b]-p[a])),axis=1)/tolerance
        normal_err=np.linalg.norm(n[a+1:b]-_unit(n[a]+f*(n[b]-n[a])),axis=1)/.0523
        score=np.maximum(err,normal_err)
        k=int(np.argmax(score))
        if score[k]>1 or (spacing==0 and np.dot(n[a],n[b]) < np.cos(np.deg2rad(max_angle))):
            i=a+1+k if score[k]>1 else (a+b)//2; chosen.add(i); stack.extend(((a,i),(i,b)))
    ix=sorted(chosen)
    return p[ix], n[ix], q[ix]


def _run_validator(h, locator, probe):
    """Shared original sampled validation, used by both recovery and R2."""
    tolerance=max(.001,min(1.,.1*h)) if h>0 else .3
    distance_cache={}
    visible_cache={}
    def dist(x):
        key=tuple(x)
        if key not in distance_cache:
            distance_cache[key]=abs(_distance(locator,x)-h)
        return distance_cache[key]
    def visible(x,q,n):
        key=tuple(np.r_[x,q,n])
        if key not in visible_cache:
            visible_cache[key]=_local_target_visible(locator,x,q,n)
        return visible_cache[key]
    def check(sampled):
        if sampled is None: return 'degenerate',0.
        p,n,q=sampled
        if len(p)<2 or np.any(np.linalg.norm(np.diff(p,axis=0),axis=1)<1e-9): return 'degenerate',0.
        dev=max(dist(x) for x in p)
        if dev>tolerance: return 'waypoint_standoff',dev
        if h>0 and not all(visible(x,y,z) for x,y,z in zip(p,q,n)):
            return 'target_visibility',dev
        if h>0:
            for a,b,na,nb,qa,qb in zip(p[:-1],p[1:],n[:-1],n[1:],q[:-1],q[1:]):
                steps=max(1,int(np.ceil(np.linalg.norm(b-a)/probe)))
                for t in (np.arange(steps)+.5)/steps:
                    x=a+t*(b-a)
                    err=dist(x); dev=max(dev,err)
                    if err>tolerance: return 'segment_standoff',dev
                    # At interior samples validate the actual interpolated spray ray.
                    # The interpolated target need not lie exactly on a faceted mesh;
                    # use a bounded standoff-distance test rather than target equality.
                    normal=_unit(na+t*(nb-na))
                    if not _directional_clearance(locator,x,normal,h,tolerance):
                        return 'segment_visibility',dev
        return None,dev
    return check,dist


@cached_validated_runs
def _validated_runs(surface, normals, spacing, h, locator, probe, diagnostics, max_angle, *, ranges_out=None):
    """Recursively refine/recover from original slice samples, never bridge gaps.

    A failed simplified chord may be repaired by retaining more original knots.
    If a raw interval fails, discard only that interval. Checks remain sampled.
    """
    tolerance=max(.001,min(1.,.1*h)) if h>0 else .3
    distance_cache={}
    visible_cache={}
    def dist(x):
        key=tuple(x)
        if key not in distance_cache:
            distance_cache[key]=abs(_distance(locator,x)-h)
        return distance_cache[key]
    def visible(x,q,n):
        key=tuple(np.r_[x,q,n])
        if key not in visible_cache:
            visible_cache[key]=_local_target_visible(locator,x,q,n)
        return visible_cache[key]
    def check(sampled):
        if sampled is None: return 'degenerate',0.
        p,n,q=sampled
        if len(p)<2 or np.any(np.linalg.norm(np.diff(p,axis=0),axis=1)<1e-9): return 'degenerate',0.
        dev=max(dist(x) for x in p)
        if dev>tolerance: return 'waypoint_standoff',dev
        if h>0 and not all(visible(x,y,z) for x,y,z in zip(p,q,n)):
            return 'target_visibility',dev
        if h>0:
            for a,b,na,nb,qa,qb in zip(p[:-1],p[1:],n[:-1],n[1:],q[:-1],q[1:]):
                steps=max(1,int(np.ceil(np.linalg.norm(b-a)/probe)))
                for t in (np.arange(steps)+.5)/steps:
                    x=a+t*(b-a)
                    err=dist(x); dev=max(dev,err)
                    if err>tolerance: return 'segment_standoff',dev
                    # At interior samples validate the actual interpolated spray ray.
                    # The interpolated target need not lie exactly on a faceted mesh;
                    # use a bounded standoff-distance test rather than target equality.
                    normal=_unit(na+t*(nb-na))
                    if not _directional_clearance(locator,x,normal,h,tolerance):
                        return 'segment_visibility',dev
        return None,dev
    # A failed raw interval is not necessarily wholly unusable: a nearby
    # obstruction or a corner can invalidate only its endpoint. Bisect on
    # the original slice, never extrapolate or relax the checks. Bound the
    # work and minimum recovered length to avoid microscopic passes.
    pieces=[]
    stack=[(0.,float(len(surface)-1),surface,normals,0)]
    min_leaf=max(.05,probe/16.)
    while stack:
        a,b,q,nn,depth=stack.pop()
        sampled=_resample(q,nn,spacing,h,max_angle)
        reason,dev=check(sampled)
        if reason is None:
            p,n,_=sampled
            pieces.append((a,b,p,n,dev))
        elif len(q)>2:
            diagnostics['refined_'+reason]+=1
            k=len(q)//2
            mid=a+k
            stack.extend(((mid,b,q[k:],nn[k:],0),(a,mid,q[:k+1],nn[:k+1],0)))
        elif (len(q)==2 and depth<4 and
              np.linalg.norm(q[1]-q[0])>=2*min_leaf and
              # Distance to a mesh is 1-Lipschitz. If an endpoint is
              # further outside tolerance than the maximum possible TCP
              # displacement along this interval, no interior point can
              # satisfy the same standoff check. Skip hopeless subdivisions.
              not (reason=='waypoint_standoff' and
                   max(dist(q[0]+h*nn[0]),dist(q[1]+h*nn[1])) >
                   tolerance+np.linalg.norm(q[1]-q[0])+h*np.linalg.norm(nn[1]-nn[0]))):
            mid=(a+b)/2
            qm=(q[0]+q[1])/2
            nm=_unit(nn[0]+nn[1])
            if np.linalg.norm(nm)<.99:
                diagnostics['rejected_'+reason]+=1
                continue
            diagnostics['subdivided_'+reason]+=1
            stack.extend(((mid,b,np.array([qm,q[1]]),np.array([nm,nn[1]]),depth+1),
                          (a,mid,np.array([q[0],qm]),np.array([nn[0],nm]),depth+1)))
        else:
            diagnostics['rejected_'+reason]+=1
    # Rejoin adjacent accepted pieces only at the exact shared validated knot.
    # Their constituent segments have already been checked independently.
    merged=[]
    for a,b,p,n,dev in pieces:
        if merged and merged[-1][1]==a and np.allclose(merged[-1][2][-1],p[0],atol=1e-8,rtol=0) and np.allclose(merged[-1][3][-1],n[0],atol=1e-8,rtol=0):
            lo,_,oldp,oldn,oldd=merged[-1]
            merged[-1]=(lo,b,np.vstack([oldp,p[1:]]),np.vstack([oldn,n[1:]]),max(dev,oldd))
        else: merged.append((a,b,p,n,dev))
    # Recovery introduces temporary knots at subdivision boundaries. Compact
    # only within an already continuous recovered run, and retain the original
    # validated knots if the simplified trajectory fails any existing check.
    result=[]
    for lo,hi,p,n,dev in merged:
        if spacing==0 and len(p)>2 and len(pieces)>1:
            compact=_resample(p-h*n,n,spacing,h,max_angle)
            if compact is not None and len(compact[0])<len(p):
                reason,newdev=check(compact)
                if reason is None:
                    p,n,_=compact
                    dev=newdev
        result.append((p,n,dev))
        if ranges_out is not None:
            ranges_out.append((lo,hi))
    return result


def _directional_clearance(locator, tcp, normal, h, tolerance):
    hit = directional_evidence(locator, tcp, normal, h, tolerance)
    return hit is not None and hit[2] <= tolerance+1e-6


def _generate_raster(region, face_indices, mesh, up_axis,
        spray_width_mm, direction_offset=0, waypoint_spacing_mm=0., standoff_mm=0.,
        direction='horizontal', *, locator=None, max_orientation_change_deg=15., _positions=None, _adapt=False):
    """Plane slicing (not Adaptive grid depth) with strict selected-face eligibility."""
    if not np.isfinite([spray_width_mm,waypoint_spacing_mm,standoff_mm]).all() or spray_width_mm<=0 or waypoint_spacing_mm<0 or standoff_mm<0:
        raise ValueError('Conform requires positive pitch and nonnegative spacing/standoff.')
    if not np.isfinite(max_orientation_change_deg) or not 0 < max_orientation_change_deg <= 180:
        raise ValueError('Invalid orientation change limit')
    if direction not in ('horizontal','vertical'): raise ValueError('Unknown Conform direction')
    axis,sign=_resolve_face_map(up_axis)[region]
    ids=exterior_side_candidates(mesh,region,face_indices,up_axis)
    n=np.zeros(3); n[axis]=sign
    passes=[]; rejected=0; lane_count=0
    diagnostics=Counter()
    lane_records=[]
    if len(ids):
        n,d,s=adaptive_surface_basis(region,ids,mesh,up_axis)
        if direction=='vertical': d,s=s,d
        ids=ids[exterior_normals(mesh)[ids]@n>1e-8]
    if len(ids):
        locator=locator or FirstSurface(mesh)
        half=None if mesh.is_watertight else float(mesh.bounds[:,axis].mean())
        extent=(mesh.vertices @ s)[mesh.faces[ids]]; lo,hi=float(extent.min()),float(extent.max())
        low,high=extent.min(axis=1),extent.max(axis=1)
        lane_count=max(1,int(np.ceil((hi-lo)/spray_width_mm-1e-10)))
        probe=max(1e-4,min(5.,spray_width_mm/4.))
        visible_count=0
        from app.factory.c24_support import report
        positions=(lo+(np.arange(lane_count)+.5)*(hi-lo)/lane_count if _positions is None else _positions)
        # Keep original projected stations and insert bounded supplementary
        # lanes where cross-pass surface metric predicts a pitch gap.
        # Explicit R5 trial stations must remain exactly as requested.
        if _positions is None:
            from app.path.surface_hybrid import choose_lanes
            nominal_count=len(positions)
            positions=choose_lanes(positions,low,high,exterior_normals(mesh)[ids],
                n,s,spray_width_mm,cap=4.,min_alignment=1e-8,region=region)
            diagnostics['surface_metric_added_lanes']=len(positions)-nominal_count
            lane_count=len(positions)
        for lane_index,pos in enumerate(positions):
            report("Conform slicing",lane_index,len(positions))
            before=diagnostics.copy(); start_pass=len(passes); start_rejected=rejected
            try:
                local_faces=ids[(low<=pos+1e-8)&(high>=pos-1e-8)]
                if not len(local_faces): continue
                segments,fids=trimesh.intersections.mesh_plane(mesh,plane_normal=s,plane_origin=pos*s,return_faces=True,local_faces=local_faces)
                candidates=[]
                for chain,normals in _sample_chains(segments,fids,mesh,locator,n,axis,sign,half,probe,diagnostics):
                    # Normalize traversal by projected endpoint order; retain all disjoint chains.
                    if (chain[-1]-chain[0])@d<0: chain,normals=chain[::-1],normals[::-1]
                    chain_diag=Counter()
                    accepted_ranges=[]
                    recovered=_validated_runs(chain,normals,waypoint_spacing_mm,standoff_mm,locator,probe,chain_diag,max_orientation_change_deg,ranges_out=accepted_ranges)
                    # Keep successful nominal-normal chains untouched. Only try an
                    # alternative aim on chains with actual rejected intervals.
                    if standoff_mm>0 and any(k.startswith('rejected_') for k in chain_diag):
                        trial_diag=Counter()
                        adjusted=_recover_offset_normals(chain,normals,standoff_mm,locator,trial_diag,n,axis,sign,max_orientation_change_deg)
                        if trial_diag['corrected_offset_normal']:
                            trial_ranges=[]
                            trial=_validated_runs(chain,adjusted,waypoint_spacing_mm,standoff_mm,locator,probe,trial_diag,max_orientation_change_deg,ranges_out=trial_ranges)
                            # Do not sacrifice previously accepted slice coverage to
                            # reduce the warning count. Rejected trials are discarded.
                            if _preserves_ranges(accepted_ranges,trial_ranges):
                                recovered,chain_diag=trial,trial_diag
                                accepted_ranges=trial_ranges
                    if _adapt and waypoint_spacing_mm==0 and standoff_mm>0 and len(chain)>=3:
                        from app.path.r5_conform import (
                            build_source_links,
                            verify_source_links,
                        )
                        from app.path.r5_math import (
                            average_source_aim,
                            better_runs,
                            contains_ranges,
                        )
                        aims=average_source_aim(chain,normals,min(spray_width_mm*.5,standoff_mm),max_orientation_change_deg,n,axis,sign)
                        # Prefer unchanged endpoints on a continuous baseline pass.
                        if len(recovered)==1 and accepted_ranges==[(0.,float(len(chain)-1))]:
                            aims[0]=recovered[0][1][0];aims[-1]=recovered[0][1][-1]
                        proposal=build_source_links(chain,normals,standoff_mm,spray_width_mm,n,axis,sign,d,max_orientation_change_deg)
                        if proposal is not None and better_runs(recovered,[(proposal[0],proposal[1],0.)],d,max_orientation_change_deg):
                            check,_=_run_validator(standoff_mm,locator,probe)
                            candidate=verify_source_links(proposal,chain,standoff_mm,locator,probe,check,_distance,_local_target_visible,_directional_clearance)
                            if candidate is not None:
                                p1,n1,_=candidate
                                if all(np.all(np.linalg.norm(build_tcp_frames(a,b),axis=1)>=.99) for a,b in ((p1,n1),(p1[::-1],n1[::-1]))):
                                    recovered=[candidate];accepted_ranges=[(0.,float(len(chain)-1))];chain_diag=Counter(r5_source_links=1)
                        elif np.max(np.linalg.norm(aims-normals,axis=1))>1e-5:
                            alt_diag=Counter();alt_ranges=[]
                            trial=_validated_runs(chain,aims,waypoint_spacing_mm,standoff_mm,locator,probe,alt_diag,max_orientation_change_deg,ranges_out=alt_ranges)
                            if contains_ranges(accepted_ranges,alt_ranges) and better_runs(recovered,trial,d,max_orientation_change_deg):
                                if all(np.all(np.linalg.norm(build_tcp_frames(a,b),axis=1)>=.99) for p1,n1,_ in trial for a,b in ((p1,n1),(p1[::-1],n1[::-1]))):
                                    recovered=trial;accepted_ranges=alt_ranges;chain_diag=alt_diag
                                    chain_diag['r5_source_aim']=1
                    # Measure omitted original slice length, not failed trial counts.
                    cumulative=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(chain,axis=0),axis=1))]
                    indexes=np.arange(len(chain),dtype=float)
                    retained=sum(float(np.interp(b,indexes,cumulative)-np.interp(a,indexes,cumulative)) for a,b in accepted_ranges)
                    missing=max(0.,float(cumulative[-1])-retained)
                    if missing < 1e-8: missing=0.
                    diagnostics.update(chain_diag)
                    diagnostics['unrecovered_slice_length_mm']+=missing
                    if not recovered:
                        rejected+=1
                        diagnostics['fully_rejected_slice_length_mm']+=missing
                    elif any(k.startswith('rejected_') for k in chain_diag): diagnostics['partially_recovered_chains']+=1
                    candidates.extend(recovered)
                if not candidates: continue
                forward=(visible_count+direction_offset)%2==0; visible_count+=1
                candidates.sort(key=lambda item: float(item[0][0 if forward else -1]@d),reverse=not forward)
                for sub,(p,local,dev) in enumerate(candidates):
                    if not forward: p,local=p[::-1].copy(),local[::-1].copy()
                    # Recompute travel-aligned frames after reversing the pass.
                    tangent=build_tcp_frames(p,local)
                    if np.any(np.linalg.norm(tangent,axis=1)<.99):
                        rejected+=1; diagnostics['rejected_frame']+=1
                        diagnostics['rejected_frame_tcp_length_mm']+=float(np.linalg.norm(np.diff(p,axis=0),axis=1).sum())
                        continue
                    passes.append(PaintPass(len(passes),region,direction,p,forward,sub,float(pos),
                                            normals=local,tangent=tangent,standoff_deviation_mm=dev))
            finally:
                lane_records.append((float(pos),list(passes[start_pass:]),
                    {k:diagnostics[k]-before[k] for k in diagnostics if diagnostics[k]!=before[k]},rejected-start_rejected))
    connections=[]
    for a,b in zip(passes,passes[1:]):
        pts=np.array([a.points[-1],b.points[0]])
        if waypoint_spacing_mm>0: pts=resample_arc(pts,waypoint_spacing_mm)
        connections.append(Connection(len(connections),a.id,b.id,pts,is_air_move=False))
    total=sum(float(np.linalg.norm(np.diff(p.points,axis=0),axis=1).sum()) for p in passes)
    route=PaintRoute(region,passes,connections,'mm',spray_width_mm,len(passes),total,n.copy())
    route._conform_rejected_chains=rejected
    route._conform_diagnostics=dict(diagnostics)
    route._r5_lane_records=lane_records
    return route


from app.path.surface_hybrid import hybrid_guard


@generation_cache
@hybrid_guard('Conform')
def generate_improved_conform_route(region, face_indices, mesh, up_axis,
        spray_width_mm, direction_offset=0, waypoint_spacing_mm=0., standoff_mm=0.,
        direction='horizontal', *, locator=None, max_orientation_change_deg=15.):
    """V6 raster with bounded R5 adaptation, never a chain of R1–R4 passes."""
    args=(region,face_indices,mesh,up_axis,spray_width_mm,direction_offset,
          waypoint_spacing_mm,standoff_mm,direction)
    if locator is None and len(face_indices) and standoff_mm>0:
        locator=scoped_first_surface(mesh, FirstSurface)
    base=_generate_raster(*args,locator=locator,max_orientation_change_deg=max_orientation_change_deg)
    if waypoint_spacing_mm!=0 or standoff_mm<=0 or not base.passes:
        del base._r5_lane_records
        return base
    from app.path.r5_conform_planner import adapt_conform
    try:
        result=adapt_conform(base,args,locator,max_orientation_change_deg)
    except ValueError:
        base._conform_diagnostics['r5_optional_fallback']=1
        result=base
    for item in (base,result):
        if hasattr(item,'_r5_lane_records'):del item._r5_lane_records
    return result


def conform_generation_summary(routes):
    """Candidate diagnostics for every selected region, including empty ones.

    Slice lengths are not painted-area estimates. Retain sampled exclusions
    separately from post-visibility standoff omissions and frame failures.
    """
    diag=Counter()
    for r in routes:
        diag.update(getattr(r, '_conform_diagnostics', {}))
    empty=[r.region_id for r in routes if not r.passes]
    rejected=sum(getattr(r, '_conform_rejected_chains', 0) for r in routes)
    return {'empty_regions': empty, 'rejected_chains': rejected,
            'partial_chains': int(diag['partially_recovered_chains']),
            'unrecovered_slice_length_mm': float(diag['unrecovered_slice_length_mm']),
            'fully_rejected_slice_length_mm': float(diag['fully_rejected_slice_length_mm']),
            'regional_visibility_rejected_length_mm': float(diag['regional_visibility_rejected_length_mm']),
            'rejected_frame_tcp_length_mm': float(diag['rejected_frame_tcp_length_mm']),
            'review_required': bool(empty or rejected or diag['partially_recovered_chains'] or
                                    diag['regional_visibility'] or diag['unrecovered_slice_length_mm'] or
                                    diag['rejected_frame'])}


def _region_sequence(routes):
    """Minimize total inter-region endpoint travel over at most six named sides.

    Keep the first selected region and its sweep unchanged. Later regions can
    be traversed in either direction, as in the existing nearest-end merge.
    """
    count=len(routes)
    endpoints=[(r.passes[0].points[0],r.passes[-1].points[-1]) for r in routes]
    states={(1,0,False):(0.,((0,False),))}
    for _ in range(1,count):
        next_states={}
        for (mask,last,flip),(cost,order) in states.items():
            end=endpoints[last][0 if flip else 1]
            for i in range(count):
                if mask & (1<<i): continue
                for reverse in (False,True):
                    start=endpoints[i][1 if reverse else 0]
                    val=cost+float(np.linalg.norm(start-end))
                    key=(mask|(1<<i),i,reverse)
                    candidate=(val,order+((i,reverse),))
                    if key not in next_states or candidate<next_states[key]:
                        next_states[key]=candidate
        states=next_states
    return min(states.values())[1]


def _pass_signature(p):
    # Deduplicate only identical TCP and aim samples (reversal independent).
    # Different normal/target directions or near-overlap are not duplicates.
    coords=np.round(np.column_stack((p.points,p.normals)),8)
    return min(coords.tobytes(),coords[::-1].copy().tobytes())


def _merge_v6(routes):
    """Preserve regional passes and frames; optimize region order before straight links."""
    nonempty=[r for r in routes if r.passes]
    if not nonempty: return routes[0]
    if len(nonempty)==1: return nonempty[0]
    totals=Counter()
    for r in routes: totals.update(getattr(r,'_conform_diagnostics',{}))
    sequence=_region_sequence(nonempty)
    passes=[]; connections=[]; seen=set()
    previous_region=None
    for i,reverse in sequence:
        route=nonempty[i]
        ordered=reversed(route.passes) if reverse else route.passes
        for p in ordered:
            signature=_pass_signature(p)
            if signature in seen:
                totals['duplicate_pass']+=1
                continue
            seen.add(signature)
            points=p.points[::-1].copy() if reverse else p.points.copy()
            normals=p.normals[::-1].copy() if reverse else p.normals.copy()
            item=replace(p,id=len(passes),points=points,normals=normals,
                         tangent=build_tcp_frames(points,normals),is_forward=not p.is_forward if reverse else p.is_forward)
            if passes:
                prev=passes[-1]
                # Same straight endpoint-to-endpoint construction; no new
                # spray interval across holes or between named regions.
                connections.append(Connection(len(connections),prev.id,item.id,
                    np.array([prev.points[-1],item.points[0]]),is_air_move=previous_region!=i))
            passes.append(item);previous_region=i
    total=sum(float(np.linalg.norm(np.diff(p.points,axis=0),axis=1).sum()) for p in passes)
    merged=PaintRoute('merged',passes,connections,nonempty[0].unit,nonempty[0].spacing_mm,len(passes),total,nonempty[0].spray_normal.copy())
    merged._conform_rejected_chains=sum(getattr(r,'_conform_rejected_chains',0) for r in routes)
    merged._conform_diagnostics=dict(totals)
    merged._conform_region_order=[nonempty[i].region_id for i,_ in sequence]
    return merged


def merge_improved_conform_routes(routes):
    """Retain V6 merge and independently guard all R5 regional changes."""
    if len(routes)<=1 or not any(hasattr(r,'_r5_reference') for r in routes):return _merge_v6(routes)
    references=[getattr(r,'_r5_reference',r) for r in routes]
    base=_merge_v6(references)
    candidate=_merge_v6(routes)
    from app.path.adaptive_refinement import (
        classify_adaptive_regions,
        exterior_normals,
        visible_coverage_faces,
    )
    from app.path.face_grid_coverage import estimate_coverage
    from app.path.r5_conform_planner import NewMotionGuard
    from app.path.r5_coverage import keeps_gui_samples
    from app.path.r5_pattern import better_route
    mesh,_,up,width,h,clearance=next(r._r5_context for r in routes if hasattr(r,'_r5_context'))
    if not better_route(base,candidate) or not NewMotionGuard(base,mesh,clearance).accepts(candidate):return base
    classified=classify_adaptive_regions(mesh,up)
    eligible=visible_coverage_faces(mesh,[(r.region_id,classified[r.region_id]) for r in routes],up)
    field=exterior_normals(mesh)
    before=estimate_coverage(mesh,eligible,[base],width,h,normal_field=field,return_sample_hits=True)
    after=estimate_coverage(mesh,eligible,[candidate],width,h,normal_field=field,return_sample_hits=True)
    if not keeps_gui_samples(before,after):return base
    candidate._conform_diagnostics['r5_global_verified']=1
    return candidate
