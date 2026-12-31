"""R5 coherent regional zones and local footprint witnesses.

All zone-order candidates preserve their input painting geometry.
This candidate does not bridge holes with gun-on motion, change the pitch,
change an explicit direction, or introduce a different surface-normal field.
Coverage is a geometric sample proxy, not coating or robot certification.
"""
from __future__ import annotations

from collections import defaultdict
from dataclasses import replace

import numpy as np
from scipy.spatial import cKDTree

from app.path.local_normals import build_tcp_frames

# Bounds on optional search work, not on path/waypoint resolution.



def _length(points):
    return float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum())


def _target(p, standoff):
    n = np.asarray(p.normals, float)
    n = n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    return np.asarray(p.points, float) - standoff*n


def _connector_distance(passes):
    return sum(float(np.linalg.norm(a.points[-1]-b.points[0])) for a,b in zip(passes[:-1], passes[1:]))


def _reverse(p):
    points=p.points[::-1].copy(); normals=p.normals[::-1].copy()
    tangent=build_tcp_frames(points, normals)
    if np.any(np.linalg.norm(tangent,axis=1)<.99):
        raise ValueError('Degenerate reversed frame')
    return replace(p,points=points,normals=normals,tangent=tangent,is_forward=not p.is_forward)


def _zones(passes, direction, pitch, standoff):
    """Match overlapping target intervals one-to-one between adjacent lanes.

    A branch or hole may produce several zones rather than one connected
    component that jumps back and forth between disconnected intervals.
    All source passes occur exactly once; no synthetic painting link is made.
    """
    rows=defaultdict(list); extents={}
    for i,p in enumerate(passes):
        u=_target(p,standoff)@direction
        extents[i]=(float(u.min()),float(u.max()))
        rows[float(p.slice_position)].append(i)
    lanes=sorted(rows)
    successor={}; predecessor={}
    for l,r in zip(lanes[:-1],lanes[1:]):
        if r-l>pitch*(1.+1e-6):
            continue
        edges=[]
        for i in rows[l]:
            a,b=extents[i]
            for j in rows[r]:
                c,d=extents[j]
                overlap=min(b,d)-max(a,c)
                if overlap<=1e-7: continue
                # Prefer continuity of the overlapping interval, then its
                # absolute overlap; use stable IDs for deterministic ties.
                ratio=overlap/max(b-a,d-c,1e-9)
                edges.append((-ratio,-overlap,abs((a+b)-(c+d)),i,j))
        for _,_,_,i,j in sorted(edges):
            if i not in successor and j not in predecessor:
                successor[i]=j; predecessor[j]=i
    result=[]
    for i in range(len(passes)):
        if i in predecessor: continue
        row=[i]
        while row[-1] in successor:
            row.append(successor[row[-1]])
        result.append([passes[j] for j in row])
    return result


def _track_samples(p, standoff, width):
    q=_target(p,standoff); n=np.asarray(p.normals,float)
    tracks=[]; aims=[]
    for i,(a,b) in enumerate(zip(q[:-1],q[1:])):
        num=max(1,int(np.ceil(np.linalg.norm(b-a)/(width/12))))
        if num>100000: raise ValueError('Redundancy sampling budget exceeded')
        f=np.arange(num)[:,None]/num
        tracks.append(a+f*(b-a)); aims.append(n[i]+f*(n[i+1]-n[i]))
    tracks.append(q[-1:]); aims.append(n[-1:])
    nn=np.concatenate(aims)
    nn=nn/np.maximum(np.linalg.norm(nn,axis=1,keepdims=True),1e-12)
    return np.concatenate(tracks),nn


def _locally_supported(p, others, width, standoff, max_angle):
    """Extra conservative witness along the omitted stroke's target track.

    Require nearby retained aim-compatible samples well inside the footprint,
    not only an unchanged aggregate percentage. Still not coating/occlusion
    proof; the exact GUI mask guard is independently mandatory.
    """
    q,n=_track_samples(p,standoff,width)
    close=[]
    for other in others:
        x=_target(other,standoff)
        if np.any(q.max(axis=0)+width/4 < x.min(axis=0)) or np.any(x.max(axis=0)+width/4 < q.min(axis=0)):
            continue
        close.append(_track_samples(other,standoff,width))
    if not close: return False
    pts=np.concatenate([x[0] for x in close]); aims=np.concatenate([x[1] for x in close])
    tree=cKDTree(pts)
    ds,ix=tree.query(q,k=min(12,len(pts)),distance_upper_bound=width/4)
    ds=ds.reshape(len(q),-1); ix=ix.reshape(len(q),-1)
    dot=np.einsum('ijk,ik->ij',aims[np.minimum(ix,len(pts)-1)],n)
    return bool(np.all(np.any(np.isfinite(ds)&(dot>=np.cos(np.deg2rad(min(15.,max_angle)))),axis=1)))


def fixed_end_zone_order(passes,direction,pitch,standoff,guard,*,rounds=2,checks=16):
    """Bounded relocation of coherent lane zones; keep regional anchors.

    Do not first construct a full reordered route with an invalid final edge.
    Rank geometric endpoint distances cheaply, then check new connectors in
    increasing travel order. Long uninterrupted raster regions bypass this.
    """
    current=list(passes)
    if len(current)<3 or len(current)>64:return current
    def cost(ps):
        return float(sum(np.linalg.norm(a.points[-1]-b.points[0]) for a,b in zip(ps[:-1],ps[1:])))
    for _ in range(rounds):
        zones=_zones(current,direction,pitch,standoff)
        if len(zones)<2 or len(zones)>24:break
        old=cost(current); proposals=[];seen=set()
        for zone in zones:
            interior=[p for p in zone if p is not current[0] and p is not current[-1]]
            if not interior:continue
            group={id(p) for p in interior};rest=[p for p in current if id(p) not in group]
            try:variants=[interior,[_reverse(p) for p in reversed(interior)]]
            except ValueError:variants=[interior]
            for ordered in variants:
                # Evaluate only positions between anchors. A contiguous zone
                # preserves the selected direction and within-zone sweep.
                inner=cost(ordered);restcost=cost(rest)
                for j,(a,b) in enumerate(zip(rest[:-1],rest[1:])):
                    distance=restcost+inner+float(np.linalg.norm(a.points[-1]-ordered[0].points[0]))+float(np.linalg.norm(ordered[-1].points[-1]-b.points[0]))-float(np.linalg.norm(a.points[-1]-b.points[0]))
                    if distance>=old-1e-7:continue
                    proposal=rest[:j+1]+ordered+rest[j+1:]
                    key=tuple((p.points[0].tobytes(),p.points[-1].tobytes()) for p in proposal)
                    if key in seen:continue
                    seen.add(key);proposals.append((distance,key,proposal))
        accepted=None
        for _,_,trial in sorted(proposals,key=lambda r:r[:2])[:checks]:
            if all(guard.clear(a.points[-1],b.points[0],connector=True) for a,b in zip(trial[:-1],trial[1:])):
                accepted=trial;break
        if accepted is None:break
        current=accepted
    return current
