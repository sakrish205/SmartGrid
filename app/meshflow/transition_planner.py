"""Selected-side air moves: direct, local lift, then outward support plane.
No global opposite-side searches or direct movement into a directional shadow.
"""
from __future__ import annotations
import numpy as np
from app.path.path_model import Connection,MotionSegmentKind,ProcessState
from .geometry import Geometry,unit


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


def plan_transitions(passes,mesh,region,spray_width_mm=100.,waypoint_spacing_mm=0.,*,geometry=None,clearance=None):
    geom=geometry if geometry is not None else Geometry(mesh)
    n=unit(np.cross(region.primary_direction,region.spacing_direction))
    clearance=max(geom.eps*10,.1) if clearance is None else clearance
    result=[]
    for prev,nxt in zip(passes[:-1],passes[1:]):
        try: pts=_air_path(prev.points[-1],nxt.points[0],geom,n,clearance)
        except ValueError as e:raise ValueError(f'Mesh Flow passes {prev.id} -> {nxt.id}: {e}') from e
        if pts is not None:
            result.append(Connection(id=len(result),from_pass_id=prev.id,to_pass_id=nxt.id,points=pts,
                is_air_move=True,kind=MotionSegmentKind.LANE_CONNECTOR,process_state=ProcessState(gun_on=False)))
    return result
