"""Bounded footprint-aware raster placement on an existing scan frame.

Projection is a planning proxy only; callers must validate actual geometry and
coverage. No change of explicit direction, no synthetic paint over holes, and
no coarsening of the mesh. Mesh Flow keeps a uniform pitch; Conform may move
individual slots within the original maximum pitch.
"""
from __future__ import annotations

import numpy as np

from app.path.adaptive_refinement import projected_lane_support


def support_stats(rows, pitch):
    lengths = [b-a for row in rows for a,b in row]
    return (sum(x < .5*pitch for x in lengths),
            sum(max(0,len(row)-1) for row in rows),
            len(lengths), float(sum(lengths)))


def placement_valid(positions, lo, hi, pitch, *, uniform=False):
    p=np.asarray(positions,float)
    if len(p)==0 or not np.isfinite(p).all(): return False
    eps=max(1e-8, pitch*1e-9)
    gaps=np.diff(p)
    return bool(p[0]>=lo-eps and p[-1]<=hi+eps and
        p[0]-lo<=pitch*.5+eps and hi-p[-1]<=pitch*.5+eps and
        np.all(gaps>eps) and np.all(gaps<=pitch+eps) and
        (not uniform or len(gaps)<2 or np.allclose(gaps,gaps[0],rtol=1e-9,atol=eps)))


def choose_positions(mesh, ids, direction, spacing, baseline, pitch, *, uniform):
    """Select at most one changed lane family, with a cheap support pilot.

    Preserve all lanes and their order. Each slot may move by at most a quarter
    of the existing step. Maximum pitch and half-pitch end bounds remain hard
    constraints. Only fragmentation improvements justify further evaluation.
    No full generator calls, visibility rays or mesh copies here beyond the
    selected triangles. Bound optional work on many-lane regions.
    """
    base=np.asarray(baseline,float)
    if len(base)<2 or len(base)>32 or not len(ids): return base.copy()
    tri=mesh.triangles[np.asarray(ids,int)]
    u=tri@direction; v=tri@spacing
    lo,hi=float(v.min()),float(v.max()); ul,uh=float(u.min()),float(u.max())
    step=float(np.min(np.diff(base)))
    if step<=1e-9 or not placement_valid(base,lo,hi,pitch,uniform=uniform): return base.copy()
    bounds=(v.min(axis=1),v.max(axis=1)); cache={}
    def row(x):
        k=float(x)
        if k not in cache: cache[k]=projected_lane_support(u,v,k,ul,uh,bounds=bounds)
        return cache[k]
    pilot=[row(base[i]) for i in np.unique(np.linspace(0,len(base)-1,min(5,len(base)),dtype=int))]
    if sum(len(r)>1 for r in pilot)<2: return base.copy()
    rows=[row(x) for x in base]; old=support_stats(rows,pitch)
    if old[0]==0 or old[1]==0: return base.copy()
    # All proposals are bounded by pitch slack. An individual slot may use
    # its neighboring spacing slack, while a uniform family moves as a unit.
    candidates=[]
    left=max(lo-base[0],hi-pitch*.5-base[-1],-.25*step)
    right=min(hi-base[-1],lo+pitch*.5-base[0],.25*step)
    for shift in (left,left*.5,right*.5,right):
        if abs(shift)>1e-8:
            p=base+shift
            if placement_valid(p,lo,hi,pitch,uniform=uniform): candidates.append(p)
    if not uniform:
        # A small number of independent moves, optimized as a sweep rather
        # than a combinatorial route search. The current best family must
        # remain pitch-valid after every edit.
        work=base.copy()
        for i in range(len(base)):
            a=max(lo if i==0 else work[i-1]+.75*step,
                  hi-pitch*.5 if i==len(base)-1 else work[i+1]-pitch,
                  base[i]-.25*step)
            b=min(hi if i==len(base)-1 else work[i+1]-.75*step,
                  lo+pitch*.5 if i==0 else work[i-1]+pitch,
                  base[i]+.25*step)
            before=support_stats([row(work[i])],pitch)
            opts=[]
            for z in (a,(a+work[i])*.5,(b+work[i])*.5,b):
                if not np.isfinite(z) or z<a-1e-8 or z>b+1e-8: continue
                p=work.copy();p[i]=z
                if not placement_valid(p,lo,hi,pitch): continue
                st=support_stats([row(z)],pitch)
                if st[:3]<before[:3] and st[3]>=.95*before[3] and st[2]>0:
                    opts.append((st[:3],-st[3],abs(z-base[i]),float(z)))
            if opts:
                work[i]=min(opts)[-1];candidates.append(work.copy())
    accepted=[]
    for p in candidates:
        if np.array_equal(p,base): continue
        st=support_stats([row(x) for x in p],pitch)
        if st[3]<.98*old[3] or st[2]>old[2] or st[:2]>=old[:2]:continue
        accepted.append((st[:3],-st[3],float(np.abs(p-base).sum()),tuple(p),p))
    return min(accepted,key=lambda r:r[:4])[-1].copy() if accepted else base.copy()


def _pass_metrics(p, direction):
    v=np.diff(p.points,axis=0); l=np.linalg.norm(v,axis=1)
    if not len(v) or np.any(l<=1e-12) or not np.isfinite(v).all():
        return None
    d=v/l[:,None];turn=peak=aim=aim_peak=back=0.
    if len(d)>1:
        a=np.arctan2(np.linalg.norm(np.cross(d[:-1],d[1:]),axis=1),np.sum(d[:-1]*d[1:],axis=1))
        turn=float(a.sum());peak=float(a.max())
    if p.normals is not None:
        from app.path.r5_math import angle_stats
        aim,aim_peak=angle_stats(p.normals)
    if direction is not None:
        sign=1. if p.is_forward else -1.
        back=float(np.maximum(-sign*(v@direction),0).sum())
    return (len(p.points),turn,peak,aim,aim_peak,back,float(l.sum()))


def route_metrics(route, direction=None, *, _measure=None):
    """Geometry-only, no conflation with physical vibration or paint thickness."""
    turns=peak=back=length=aim=aim_peak=0.; points=0
    for p in route.passes:
        result=_pass_metrics(p,direction) if _measure is None else _measure(p)
        if result is None:
            return dict(strokes=len(route.passes),points=0,turn=float('inf'),peak=float('inf'),aim=float('inf'),aim_peak=float('inf'),back=float('inf'),paint=float('inf'),travel=float('inf'))
        count,t,pk,a,ap,b,l=result
        points+=count;turns+=t;peak=max(peak,pk);aim+=a;aim_peak=max(aim_peak,ap);back+=b;length+=l
    travel=sum(float(np.linalg.norm(np.diff(c.points,axis=0),axis=1).sum()) for c in route.connections)
    return dict(strokes=len(route.passes),points=points,turn=turns,peak=peak,aim=aim,aim_peak=aim_peak,back=back,paint=length,travel=travel)


def _better_metrics(a,b):
    if not b['strokes'] or not all(np.isfinite(list(b.values()))): return False
    if any(b[k]>a[k]+1e-7 for k in ('strokes','back','peak','turn','aim','aim_peak','travel')):return False
    return any(b[k]<a[k]-1e-7 for k in ('strokes','back','turn','travel','points'))


def better_route(base,candidate,direction=None):
    """No trade of extra strokes, backtracking or worse peak turning for a score."""
    return _better_metrics(route_metrics(base,direction),route_metrics(candidate,direction))


class RouteScorer:
    """Cache unchanged immutable candidate arrays for ONE planning invocation.

    A reindexed dataclass has the same coordinate arrays. Hold strong references
    to them (preventing id reuse); never cache across jobs or mutate arrays.
    The final acceptance still uses the uncached original quality calculation.
    """
    def __init__(self,direction=None):
        self.direction=None if direction is None else np.array(direction,float,copy=True)
        self.cache={}

    def _measure(self,p):
        key=(id(p.points),id(p.normals),bool(p.is_forward))
        record=self.cache.get(key)
        if record is None:
            record=(p.points,p.normals,_pass_metrics(p,self.direction))
            self.cache[key]=record
        return record[2]

    def metrics(self,route):
        return route_metrics(route,self.direction,_measure=self._measure)

    def better(self,base,candidate):
        return _better_metrics(self.metrics(base),self.metrics(candidate))
