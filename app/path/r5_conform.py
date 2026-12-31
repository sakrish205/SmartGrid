"""R5 Conform-specific source-target constrained linear construction.

One continuous source chain at a time. Cheap vectorized source witnesses select
long links before the independent whole-mesh V6 predicates are evaluated.
A rejected link/chain never becomes paint. No fixed TCP spacing.
"""
from __future__ import annotations

import numpy as np

from app.path.conform_queries import closest_evidence
from app.path.r5_math import angle_stats, average_source_aim


def build_source_links(chain,normals,h,width,regional,axis,sign,direction,max_angle):
    q=np.asarray(chain,float); raw=np.asarray(normals,float)
    if h<=0 or len(q)<3 or len(q)>8192: return None
    # Strict progression in the selected raster direction. Never synthesize a
    # link through a hole, fold or reverse-running source chain.
    station=(q-q[0])@direction
    if np.any(np.diff(station)<=1e-9): return None
    if np.any(np.linalg.norm(raw,axis=1)<.99): return None
    # One source aim field; use arc-length rather than tessellation density.
    aims=average_source_aim(q,raw,min(width*.5,h),max_angle,regional,axis,sign)
    tcp=q+h*aims
    if not np.isfinite(tcp).all():return None
    if np.max(np.linalg.norm(aims-raw,axis=1))<1e-5:return None
    tolerance=max(.001,min(1.,.1*h))
    cap=np.cos(np.deg2rad(min(15.,max_angle)))
    aim_cap=np.cos(np.deg2rad(max_angle))
    ray_cap=np.cos(np.deg2rad(3.))
    def unit(a): return a/np.maximum(np.linalg.norm(a,axis=1,keepdims=True),1e-12)
    def witness(i,j):
        f=((station[i:j+1]-station[i])/(station[j]-station[i]))[:,None]
        x=tcp[i]+f*(tcp[j]-tcp[i]); a=unit(aims[i]+f*(aims[j]-aims[i]))
        v=x-q[i:j+1]; length=np.linalg.norm(v,axis=1); r=unit(v); original=raw[i:j+1]
        if ((tcp[j]-tcp[i])@direction<=1e-9 or aims[i]@aims[j]<aim_cap-1e-10 or
            np.any(np.abs(length-h)>tolerance+1e-10) or
            np.any(np.sum(a*r,axis=1)<ray_cap-1e-10) or
            np.any(np.sum(r*original,axis=1)<cap-1e-10) or
            np.any(np.sum(a*original,axis=1)<cap-1e-10) or
            np.any(a@regional<=1e-8) or np.any(sign*a[:,axis]<=1e-8)):
            return None
        return x,a,r
    # Find a maximal feasible forward link with exponential growth then
    # bounded binary refinement. This is a bounded heuristic, not a claim
    # of globally minimum links. Whole-mesh checks are not in the search loop.
    i=0; knots=[0]; witnesses=[]
    while i<len(q)-1:
        best=witness(i,i+1)
        if best is None:return None
        lo=i+1; hi=None; stride=2
        while lo<len(q)-1:
            j=min(len(q)-1,i+stride)
            w=witness(i,j)
            if w is None: hi=j;break
            lo=j;best=w;stride*=2
        if hi is not None:
            while hi-lo>1:
                j=(lo+hi)//2;w=witness(i,j)
                if w is None:hi=j
                else:lo=j;best=w
        knots.append(lo);witnesses.append((i,lo,best));i=lo
    return tcp[knots],aims[knots],q[knots],witnesses


def verify_source_links(result,chain,h,locator,probe,check,distance,local_visible,directional):
    """Independent final sampled checks at controller points AND source stations."""
    p,n,q,witnesses=result
    reason,dev=check((p,n,q))
    if reason is not None:return None
    tol=max(.001,min(1.,.1*h))
    for i,j,(x,aim,ray) in witnesses:
        for tcp,target,a,r in zip(x[1:-1],chain[i+1:j],aim[1:-1],ray[1:-1]):
            error=abs(distance(locator,tcp)-h);dev=max(dev,error)
            if error>tol or not local_visible(locator,tcp,target,r) or not directional(locator,tcp,a,h,tol):return None
    return p,n,dev


def fit_target_chords(paint,locator,geometry,allowed,field,d,s,regional,width,h,max_angle,clearance,*,side_axis=None,side_sign=None,half=None):
    """Separate a linear TCP move from its local tool-aim interpolation.

    Choose actual first-hit targets in a small corridor around the source lane,
    rather than forcing every original faceted point to be a controller knot.
    Positions remain exactly collinear even where extra orientation knots are
    necessary. Existing nearest and directional standoff tolerances are kept.
    Work only inside one originally accepted continuous stroke.
    """
    from dataclasses import replace

    from app.path.local_normals import build_tcp_frames
    from app.path.r5_witness import _first_target, _improves, _witnesses
    p=np.asarray(paint.points,float); n=np.asarray(paint.normals,float)
    if not 3<=len(p)<=512:return paint
    d=d*(1 if paint.is_forward else -1)
    tol=max(.001,min(1.,.1*h));probe=max(1e-4,min(5.,width/4.))
    angle=min(float(max_angle),15.);cap=np.cos(np.deg2rad(angle))
    # Bound relocation by the footprint and the existing local aim correction
    # cone; it is not an increase in the permissible spray distance.
    corridor=min(width/8.,h*np.tan(np.deg2rad(angle)))
    if corridor<=1e-6:return paint
    witness=_witnesses(p,n,locator,h,tol,probe)
    if witness is None:return paint
    knots,oldx,oldn,targets,fids=witness
    valid=(fids>=0)&allowed[np.maximum(fids,0)]
    axis=int(np.argmax(np.abs(regional))) if side_axis is None else side_axis
    sign=np.sign(regional[axis]) if side_sign is None else side_sign
    def on_side(q):return half is None or sign*(q[axis]-half)>=-1e-7
    def unit(v):return v/np.maximum(np.linalg.norm(v,axis=-1,keepdims=True),1e-12)
    # Exact point keys, scoped to one stroke and one immutable locator.
    # The second witness pass repeats many first-pass closest-point queries.
    # All orientation, visibility and clearance predicates remain unchanged.
    nearest_cache={}
    def nearest(x):
        key=np.asarray(x,dtype=float).tobytes()
        if key in nearest_cache:return nearest_cache[key]
        result=closest_evidence(locator,x)
        if np.isfinite(result[0]).all() and np.isfinite(result[2]) and result[1]>=0:
            if len(nearest_cache)>=16384:nearest_cache.clear()
            nearest_cache[key]=result
        return result
    max_angle_cap=np.cos(np.deg2rad(max_angle))
    def link(i,j):
        a,b=p[i],p[j];v=b-a;ll=float(v@v)
        if ll<=1e-12 or v@d<=1e-9:return None
        sl=slice(knots[i],knots[j]+1)
        if not valid[sl].all():return None
        source=targets[sl];old=oldx[sl]
        t=(old-a)@v/ll;t[0]=0.;t[-1]=1.
        if np.any(np.diff(t)<=1e-10) or t.min()<-1e-9 or t.max()>1+1e-9:
            ar=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(source,axis=0),axis=1))]
            if ar[-1]<=1e-9 or np.any(np.diff(ar)<=1e-10):return None
            t=ar/ar[-1]
        t=np.clip(t,0.,1.); projected=a+t[:,None]*v
        # Cheap geometric filter before querying the original mesh.
        if np.any(np.abs(np.linalg.norm(projected-source,axis=1)-h)>corridor+tol):return None
        if np.max(np.linalg.norm(projected-old,axis=1))>corridor+tol:return None
        count=max(1,int(np.ceil(np.sqrt(ll)/probe)))
        ts=np.unique(np.r_[0.,1.,t,(np.arange(count)+.5)/count]);xyz=a+ts[:,None]*v
        aims=[];dev=0.
        for k,x in enumerate(xyz):
            q,f,dist=nearest(x);err=abs(dist-h);dev=max(dev,err)
            if f<0 or not allowed[f] or err>tol or dist<=1e-12 or not on_side(q):return None
            aim=n[i] if k==0 else (n[j] if k==len(xyz)-1 else unit(x-q))
            if aim@field[f]<cap-1e-9 or aim@regional<=1e-8 or sign*aim[axis]<=1e-8:return None
            if abs(float(q@s)-paint.slice_position)>corridor+tol:return None
            aims.append(aim)
        aims=np.asarray(aims)
        # Keep only orientation-critical collinear knots; then independently
        # validate the actual interpolated spray rays at every witness.
        kept={0,len(ts)-1};pending=[(0,len(ts)-1)]
        while pending:
            l,r=pending.pop()
            if r-l<2:
                if aims[l]@aims[r]<max_angle_cap-1e-10:return None
                continue
            f=(ts[l+1:r]-ts[l])/(ts[r]-ts[l]);interp=unit(aims[l]+f[:,None]*(aims[r]-aims[l]))
            error=np.linalg.norm(interp-aims[l+1:r],axis=1)
            k=int(np.argmax(error))
            if error[k]>.0523 or aims[l]@aims[r]<max_angle_cap:
                mid=l+1+k if error[k]>.0523 else (l+r)//2
                kept.add(mid);pending.extend(((l,mid),(mid,r)))
        ix=sorted(kept);pp=xyz[ix];nn=aims[ix]
        pp[[0,-1]]=p[[i,j]];nn[[0,-1]]=n[[i,j]]
        if len(pp)>j-i+1 or not _improves(p[i:j+1],n[i:j+1],pp,nn,d):return None
        # Include the exact V6 midpoint probe schedule on EACH resulting
        # linear move, not just the original whole-chord sampling schedule.
        extra=[]
        for l,r in zip(ix[:-1],ix[1:]):
            steps=max(1,int(np.ceil(np.linalg.norm(xyz[r]-xyz[l])/probe)))
            extra.extend(ts[l]+(ts[r]-ts[l])*(np.arange(steps)+.5)/steps)
        verified_ts=np.unique(np.r_[ts,extra])
        for t0 in verified_ts:
            x=a+t0*v
            _,fid,dist=nearest(x)
            if fid<0 or abs(dist-h)>tol:return None
            dev=max(dev,abs(dist-h))
            g=min(np.searchsorted(ts[ix],t0,side='right')-1,len(ix)-2);g=max(g,0)
            f=(t0-ts[ix[g]])/(ts[ix[g+1]]-ts[ix[g]]);aim=unit(nn[g]+f*(nn[g+1]-nn[g]))
            hit=_first_target(locator,x,aim,h,tol)
            if hit is None:return None
            q,fid=hit
            if not allowed[fid] or aim@field[fid]<cap-1e-9 or aim@regional<=1e-8 or sign*aim[axis]<=1e-8 or not on_side(q):return None
            if abs(float(q@s)-paint.slice_position)>corridor+tol:return None
            # The actual ray target may move within the source corridor, but
            # it cannot jump from this accepted local patch to another sheet.
            expected=np.array([np.interp(t0,t,source[:,c]) for c in range(3)])
            if np.linalg.norm(q-expected)>corridor+tol:return None
        if geometry._watertight and (geometry.inside(a) is not False or geometry.inside(b) is not False):return None
        if not geometry.segment_clear(a,b,clearance):return None
        return pp,nn,dev
    outp=[p[0]];outn=[n[0]];i=0;changed=False;dev=float(paint.standoff_deviation_mm or 0.)
    while i<len(p)-1:
        accepted=None
        for j in range(min(len(p)-1,i+12),i+1,-1):
            result=link(i,j)
            if result is not None:accepted=(j,result);break
        if accepted is None:
            i+=1;outp.append(p[i]);outn.append(n[i]);continue
        i,(pp,nn,err)=accepted;outp.extend(pp[1:]);outn.extend(nn[1:]);dev=max(dev,err);changed=True
    if not changed:return paint
    pp=np.asarray(outp);nn=np.asarray(outn)
    if not _improves(p,n,pp,nn,d):return paint
    tang=build_tcp_frames(pp,nn)
    if np.any(np.linalg.norm(tang,axis=1)<.99):return paint
    return replace(paint,points=pp,normals=nn,tangent=tang,standoff_deviation_mm=dev)
