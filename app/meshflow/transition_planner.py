"""Selected-side air moves: direct, local lift, then outward support plane.
No global opposite-side searches or direct movement into a directional shadow.
"""
from __future__ import annotations

import numpy as np

from app.path.path_model import Connection, MotionSegmentKind, ProcessState

from .geometry import Geometry, unit


def _air_path(a,b,geom,n,clearance):
    a,b=np.asarray(a,float),np.asarray(b,float);n=unit(n)
    if np.linalg.norm(a-b)<=geom.eps:return None
    def clear(p,q):return geom.exterior_segment(p,q,n,clearance)
    if clear(a,b):return np.array([a,b])
    # Retract only toward the selected side. On an open shell, a clear segment
    # through an opening is not sufficient to certify a valid exterior route.
    if geom.first_hit(a,n) is not None or geom.first_hit(b,n) is not None:
        raise ValueError(f'Mesh Flow: connector endpoint is in a directional shadow; start={a.tolist()}, end={b.tolist()}')
    top=max(geom.upper_bound(n)+max(1.,clearance*2),a@n,b@n)
    base=max(a@n,b@n); heights=[min(top,base+max(clearance*2,1.)),min(top,base+max(clearance*4,10.)),top]
    heights=sorted(set(heights))
    for height in heights:
        u=a+n*(height-a@n);w=b+n*(height-b@n);pts=[a]
        for p in (u,w,b):
            if np.linalg.norm(p-pts[-1])>geom.eps:pts.append(p)
        if not all(clear(p,q) for p,q in zip(pts[:-1],pts[1:])):continue
        i=1
        while i<len(pts)-1:
            if clear(pts[i-1],pts[i+1]):pts.pop(i)
            else:i+=1
        return np.asarray(pts)
    raise ValueError(f'Mesh Flow: no selected-side exterior connector; start={a.tolist()}, end={b.tolist()}')


def _recover_connector(prev_points, next_points, geom, n, clearance):
    """Bounded recovery: retrace a short part of a certified paint stroke
    with spray OFF, transfer outward, then approach the next stroke start.
    Do not alter painting points, order, direction or the exterior predicate.
    """
    a, b = prev_points[-1], next_points[0]
    # A point inside the adjacent segment (rather than a distant waypoint)
    # may provide a less numerically sensitive outward escape or detour.
    exits = [a, a + .25*(prev_points[-2]-a), a + .5*(prev_points[-2]-a)]
    entries = [b, b + .25*(next_points[1]-b), b + .5*(next_points[1]-b)]
    def clear(p,q):
        return geom.exterior_segment(p,q,n,clearance)
    for i,j in ((1,0),(0,1),(1,1),(2,0),(0,2),(2,1),(1,2),(2,2)):
        geom.checkpoint()
        u,v=exits[i],entries[j]
        if i and (np.linalg.norm(u-a)<=geom.eps or not clear(a,u)):continue
        if j and (np.linalg.norm(b-v)<=geom.eps or not clear(v,b)):continue
        try:
            transfer=_air_path(u,v,geom,n,clearance)
        except ValueError:
            continue
        # The existing planner uses None only for numerically coincident
        # endpoints; still require exact continuity and validate the join.
        if transfer is None:
            if not np.array_equal(u,v):continue
            transfer=np.array([u])
        pts=np.asarray(([a] if i else [])+list(transfer)+([b] if j else []))
        if len(pts)<2 or not np.array_equal(pts[0],a) or not np.array_equal(pts[-1],b):continue
        if all(clear(x,y) for x,y in zip(pts[:-1],pts[1:])):
            return pts
    return None


def plan_transitions(passes,mesh,region,spray_width_mm=100.,waypoint_spacing_mm=0.,*,geometry=None,clearance=None):
    geom=geometry if geometry is not None else Geometry(mesh)
    n=unit(np.cross(region.primary_direction,region.spacing_direction))
    clearance=max(geom.eps*10,.1) if clearance is None else clearance
    result=[]
    for prev,nxt in zip(passes[:-1],passes[1:]):
        try: pts=_air_path(prev.points[-1],nxt.points[0],geom,n,clearance)
        except ValueError as e:
            pts=_recover_connector(np.asarray(prev.points,float),np.asarray(nxt.points,float),geom,n,clearance)
            if pts is None:
                raise ValueError(f'Mesh Flow passes {prev.id} -> {nxt.id}: {e}; bounded endpoint recovery also failed') from e
        if pts is not None:
            result.append(Connection(id=len(result),from_pass_id=prev.id,to_pass_id=nxt.id,points=pts,
                is_air_move=True,kind=MotionSegmentKind.LANE_CONNECTOR,process_state=ProcessState(gun_on=False)))
    return result
