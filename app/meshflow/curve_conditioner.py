"""Sparse piecewise-linear support fits with exact profile standoff bounds."""
from __future__ import annotations

import numpy as np

from .geometry import EPS, Geometry, unit


def fit_external_linear_path(surface,outward,standoff,tolerance,geom):
    surface=np.asarray(surface,float); outward=unit(outward)
    if len(surface)<2:raise ValueError('Mesh Flow: degenerate lane')
    tangent=surface[-1]-surface[0]; tangent-=outward*(tangent@outward); tangent=unit(tangent)
    x=(surface-surface[0])@tangent; h=(surface-surface[0])@outward
    if np.any(np.diff(x)<=0):
        raise ValueError('Mesh Flow: non-monotone slice interval')
    target=surface+outward*(standoff+tolerance*.5)
    clearance=max(geom.eps*10, min(.5,standoff*.05))
    def feasible(i,j):
        if x[j]-x[i]<=EPS:return False
        f=(x[i:j+1]-x[i])/(x[j]-x[i]); delta=(1-f)*h[i]+f*h[j]-h[i:j+1]+tolerance*.5
        return (delta.min()>=-geom.eps and delta.max()<=tolerance+geom.eps and
                geom.exterior_segment(target[i],target[j],outward,clearance))
    # A single least-squares support line, shifted outward to bound the profile.
    slope=np.polyfit(x,h,1)[0]; base=h[0]+slope*x
    fitted=base+float(np.max(h-base))
    if float(np.max(fitted-h))<=tolerance+geom.eps:
        a=surface[0]+outward*(standoff+fitted[0]-h[0]); b=surface[-1]+outward*(standoff+fitted[-1]-h[-1])
        if geom.exterior_segment(a,b,outward,clearance):return np.array([a,b])
    # Balanced subdivision bounds work; no repeated decrement of a candidate
    # endpoint through every tessellation vertex. Shared endpoints stay continuous.
    stack=[(0,len(surface)-1)]; knots=[0]
    while stack:
        i,j=stack.pop()
        if feasible(i,j):knots.append(j);continue
        if j==i+1:raise ValueError('Mesh Flow: selected lane has no clear directional linear fit at configured standoff')
        mid=(i+j)//2;stack.append((mid,j));stack.append((i,mid))
    # Remove redundant joins by combining adjacent accepted segments only.
    out=[]
    for k in knots:
        out.append(k)
        while len(out)>=3 and feasible(out[-3],out[-1]):out.pop(-2)
    return target[out]


def resample_and_smooth(points,max_surface_deviation_mm,mesh,arc_spacing_mm):
    p=np.asarray(points,float);g=Geometry(mesh)
    if len(p)<3:return p.copy()
    def feasible(i,j):
        v=p[j]-p[i];vv=v@v
        if vv<=EPS:return False
        t=np.clip((p[i:j+1]-p[i])@v/vv,0,1)
        return np.max(np.linalg.norm(p[i:j+1]-p[i]-t[:,None]*v,axis=1))<=max_surface_deviation_mm and g.segment_clear(p[i],p[j])
    stack=[(0,len(p)-1)];keep=[0]
    while stack:
        i,j=stack.pop()
        if feasible(i,j):keep.append(j);continue
        if j==i+1:raise ValueError('Mesh Flow: unsafe source segment')
        k=(i+j)//2;stack.extend([(k,j),(i,k)])
    return p[keep]
