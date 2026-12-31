"""Duplicate suppression and conservative 3D paint-centreline conflict gate.
No assertion about deposited coating; distinct adjacent lanes are retained.
"""
import numpy as np


def unique_strokes(records,eps):
    seen=set();out=[]
    for rec in records:
        pts=np.asarray(rec[3],float)
        q=tuple(map(tuple,np.rint(pts/max(eps,1e-9)).astype(np.int64)))
        key=min(q,q[::-1])
        if key not in seen:
            seen.add(key);out.append(rec)
    return out,len(records)-len(out)

def _distance_sq(a,b,c,d):
    u=b-a;v=d-c;w=a-c;uu=u@u;vv=v@v;uv=u@v
    def point_seg(p,x,y):
        t=y-x; den=t@t
        q=x+t*np.clip((p-x)@t/den,0,1) if den>0 else x
        z=p-q;return z@z
    best=min(point_seg(a,c,d),point_seg(b,c,d),point_seg(c,a,b),point_seg(d,a,b))
    den=uu*vv-uv*uv
    if den>1e-14*uu*vv:
        s=(uv*(v@w)-vv*(u@w))/den;t=(uu*(v@w)-uv*(u@w))/den
        if 0<=s<=1 and 0<=t<=1:
            z=w+s*u-t*v;best=min(best,z@z)
    return best

def find_conflict(passes,tolerance=0.05, *, checkpoint=None):
    """Broad phase sweep of segment AABBs; report first distinct-pass contact.
    Shared endpoints alone are allowed, but collinear overlap is not.
    """
    seg=[];ids=[]
    for p in passes:
        for a,b in zip(p.points[:-1],p.points[1:]):
            if np.linalg.norm(b-a)>1e-10:seg.append((a,b));ids.append(p.id)
    if len(seg)<2:return None
    seg=np.asarray(seg,float);ids=np.asarray(ids);lo=seg.min(axis=1);hi=seg.max(axis=1)
    axis=int(np.argmax(np.ptp(lo,axis=0))); order=np.argsort(lo[:,axis]);active=[]
    for k,i in enumerate(order):
        if checkpoint is not None and k%64==0:checkpoint()
        active=[j for j in active if hi[j,axis]+tolerance>=lo[i,axis]]
        a,b=seg[i]
        # Vectorized conservative AABB broad phase, same candidate order.
        ix=np.asarray(active,dtype=np.intp)
        keep=(ids[ix]!=ids[i]) & np.all(hi[ix]+tolerance>=lo[i],axis=1) & np.all(hi[i]+tolerance>=lo[ix],axis=1)
        for j in ix[keep]:
            c,d=seg[j]
            if _distance_sq(a,b,c,d)>tolerance*tolerance:continue
            common=any(np.linalg.norm(x-y)<=tolerance for x in (a,b) for y in (c,d))
            if common:
                u=b-a;v=d-c;length=np.linalg.norm(u);other=np.linalg.norm(v)
                if np.linalg.norm(np.cross(u,v))>1e-7*length*other:continue
                if np.linalg.norm(np.cross(c-a,u))/length>tolerance:continue
                t=sorted([(c-a)@u/length,(d-a)@u/length]);overlap=min(length,t[1])-max(0.,t[0])
                if overlap<=tolerance:continue
            return int(ids[i]),int(ids[j])
        active.append(int(i))
    return None
