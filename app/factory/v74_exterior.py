"""Factory-only upper corridor candidate; every segment uses existing predicates."""
import numpy as np


def upper_transfer(a,b,n,m,g,c):
    lo,hi=np.asarray(g.mesh.bounds,float)
    margin=max(1.,2*c,16*g.eps)
    low,high=lo-margin,hi+margin
    z=np.array([0.,0.,1.])
    def escape(p,v):
        v=np.asarray(v,float); v=v/np.linalg.norm(v)
        axis=int(np.argmax(np.abs(v))); sign=1. if v[axis]>0 else -1.
        if axis==2 and sign<0: raise ValueError('Downward escape not preferred')
        q=p+max(0.,((high if sign>0 else low)[axis]-p[axis])/v[axis])*v
        return q,v,np.eye(3)[axis]*sign
    u,n,nu=escape(a,n); w,m,nw=escape(b,m)
    x=u.copy(); y=w.copy(); x[2]=max(high[2],u[2]); y[2]=max(high[2],w[2])
    # Both transit points must share an upper support plane.
    x[2]=y[2]=max(x[2],y[2])
    points=[np.asarray(a,float)]; cert=[]
    for q,v in ((u,n),(x,nu),(y,z),(w,nw),(b,m)):
        if np.linalg.norm(q-points[-1])<=g.eps: continue
        g.checkpoint()
        if not g.validate(np.asarray([points[-1],q]),[v],c): raise ValueError('Upper corridor clearance failed')
        points.append(np.array(q)); cert.append(v)
    if len(points)<2 or not np.array_equal(points[-1],b): raise ValueError('Upper corridor endpoint mismatch')
    return np.asarray(points),cert


def exterior_rank(points,bounds,c):
    """Prefer an upper crossing; otherwise require a lateral exterior segment.

    Existing geometric predicates still decide clearance. No robot certification.
    """
    p=np.asarray(points); lo,hi=np.asarray(bounds)
    if len(p)<2: return 2
    a,b=p[:-1],p[1:]
    horizontal=np.linalg.norm((b-a)[:,:2],axis=1)
    if np.any((np.minimum(a[:,2],b[:,2])>=hi[2]+c)&(horizontal>1e-6)): return 0
    if np.any(np.any((np.minimum(a[:,:2],b[:,:2])>=hi[:2]+c)|(np.maximum(a[:,:2],b[:,:2])<=lo[:2]-c),axis=1)&(horizontal>1e-6)): return 1
    return 2


def prefer_exterior(best,start,end,directions,g,c):
    """Refine a valid low route only; never fabricate a missing transfer.

    The caller retains the original bounded search and validation contract.
    """
    from dataclasses import replace
    if exterior_rank(best.points,g.mesh.bounds,c)<2:
        return best,0,False
    tested=0
    for u,v in directions[:8]:
        g.checkpoint(); tested+=1
        try:
            points,cert=upper_transfer(start,end,u,v,g,c)
            if not g.validate(points,cert,c) or exterior_rank(points,g.mesh.bounds,c)!=0:
                continue
            length=float(np.linalg.norm(np.diff(points,axis=0),axis=1).sum())
            if not np.isfinite(length) or length<=0:
                continue
            points=np.array(points,copy=True); points.setflags(write=False)
            return replace(best,points=points,length_mm=length,reference_length_mm=None),tested,True
        except ValueError:
            continue
    return best,tested,False


def meshflow_upper_search(start,end,directions,g,c):
    """Try checked upper corridors before the legacy search spends its budget."""
    tested=0; reason='No checked upper corridor'; limited=False
    for u,v in directions:
        try:
            g.checkpoint(); tested+=1
            points,cert=upper_transfer(start,end,u,v,g,c)
            if not g.validate(points,cert,c) or exterior_rank(points,g.mesh.bounds,c)!=0:
                reason='Upper corridor rejected by full-cell validation'; continue
            length=float(np.linalg.norm(np.diff(points,axis=0),axis=1).sum())
            if not np.isfinite(length) or length<=0: continue
            points=np.array(points,copy=True); points.setflags(write=False)
            return points,length,tested,reason,limited
        except TimeoutError:
            limited=True; reason='Upper corridor search limit reached'; break
        except ValueError as exc:
            reason=str(exc)
    return None,0.,tested,reason,limited
