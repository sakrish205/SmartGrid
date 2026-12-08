"""R5: local first-target and motion quality witnesses.

Endpoints, lane membership, selected-side targets and all existing limits stay
fixed. A failed window is retained; holes are never spanned by new paint motion.
This is sampled geometric validation, not robot certification.
"""
from __future__ import annotations
from copy import copy
from dataclasses import replace
import numpy as np
from app.path.r5_math import run_stats
from app.path.local_normals import build_tcp_frames



def _unit(v):
    v=np.asarray(v,float)
    return v/np.maximum(np.linalg.norm(v,axis=-1,keepdims=True),1e-12)


def _first_target(locator,p,n,h,tol):
    c=locator.core
    t,sub,cid=c.mutable(0.),c.mutable(0),c.mutable(-1)
    x=[0.,0.,0.]; pc=[0.,0.,0.]
    ok=locator.loc.IntersectWithLine(p,p-n*(h+tol+1e-6),1e-8,t,x,pc,sub,cid,locator.cell)
    if not ok or abs(np.linalg.norm(np.asarray(x)-p)-h)>tol+1e-6:
        return None
    return np.asarray(x),int(cid)


def _witnesses(p,n,locator,h,tol,probe):
    # Include original knots AND the interior stations used by the existing
    # validator. Cache exact first targets; do not invent targets off the mesh.
    samples=[]; aims=[]; knots=[0]
    for i,(a,b) in enumerate(zip(p[:-1],p[1:])):
        count=max(1,int(np.ceil(np.linalg.norm(b-a)/probe)))
        if len(samples)+count>12000: return None
        t=np.r_[0.,(np.arange(count)+.5)/count]
        samples.extend(a+t[:,None]*(b-a)); aims.extend(_unit(n[i]+t[:,None]*(n[i+1]-n[i])))
        knots.append(len(samples))
    samples.append(p[-1]); aims.append(n[-1]); samples=np.asarray(samples); aims=np.asarray(aims)
    targets=[]; faces=[]
    for x,v in zip(samples,aims):
        hit=_first_target(locator,x,v,h,tol)
        if hit is None:
            targets.append(np.full(3,np.nan)); faces.append(-1)
        else:
            q,f=hit; targets.append(q); faces.append(f)
    return np.asarray(knots),samples,aims,np.asarray(targets),np.asarray(faces)


def _improves(oldp,oldn,p,n,d):
    a=run_stats([(oldp,oldn,0.)],d); b=run_stats([(p,n,0.)],d)
    if not all(np.isfinite(list(b.values()))): return False
    # No larger reversal, peak direction or aim change. Require a meaningful
    # absolute reduction of turning/backtracking, or removal of redundant knots.
    if any(b[k]>a[k]+1e-7 for k in ('turn','peak','aim','aim_peak','back')): return False
    return b['turn']<a['turn']-1e-4 or b['back']<a['back']-1e-5 or b['points']<a['points']
