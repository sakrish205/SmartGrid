"""R5 pattern-preserving mathematical helpers for continuous eligible slice chains.

No gap bridging, face reassignment, pitch change or validation tolerance change.
These helpers construct candidates; the generators retain their own checks.
"""
from __future__ import annotations

import numpy as np


def _unit(v):
    v=np.asarray(v,float)
    return v/np.maximum(np.linalg.norm(v,axis=-1,keepdims=True),1e-12)


def average_source_aim(surface, normals, radius, max_tilt, regional, axis, sign):
    """Arc-length integration, independent of local tessellation density.

    Regularize the *source* aim field before offsetting or splitting the TCP
    path. Keep every source target, cap aim change relative to its own source
    normal, and never cross the selected hemisphere. Only a continuous source
    chain may be passed here. A later whole-mesh validator must accept it.
    """
    q=np.asarray(surface,float); n=np.asarray(normals,float)
    if len(q)<3 or radius<=0 or max_tilt<=0: return n.copy()
    arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(q,axis=0),axis=1))]
    if np.any(np.diff(arc)<=1e-10) or not np.isfinite(n).all(): return n.copy()
    if np.any(np.linalg.norm(n,axis=1)<.99): return n.copy()
    dx=np.diff(arc)
    integral=np.vstack([np.zeros(3),np.cumsum((n[:-1]+n[1:])*.5*dx[:,None],axis=0)])
    def primitive(t):
        j=np.clip(np.searchsorted(arc,t,side='right')-1,0,len(arc)-2)
        s=t-arc[j]
        return integral[j]+n[j]*s[:,None]+(n[j+1]-n[j])*(.5*s*s/dx[j])[:,None]
    left=np.maximum(arc-radius,0.); right=np.minimum(arc+radius,arc[-1])
    avg=_unit(primitive(right)-primitive(left))
    # A degenerate average is not a usable orientation proposal.
    good=np.linalg.norm(avg,axis=1)>.99
    dot=np.clip(np.einsum('ij,ij->i',n,avg),-1.,1.)
    angle=np.arccos(dot)
    limit=np.deg2rad(min(float(max_tilt),15.))
    tangent=avg-dot[:,None]*n
    tangent_len=np.linalg.norm(tangent,axis=1)
    phi=np.minimum(angle,limit)
    trial=_unit(np.cos(phi)[:,None]*n+np.sin(phi)[:,None]*_unit(tangent))
    good &= (tangent_len>1e-10)&(trial@regional>1e-8)&(sign*trial[:,axis]>1e-8)
    out=n.copy(); out[good]=trial[good]
    return out


def contains_ranges(old, new):
    """All previously accepted source intervals must remain accepted."""
    merged=[]
    for a,b in sorted(new):
        if merged and a<=merged[-1][1]+1e-9:
            merged[-1]=(merged[-1][0],max(b,merged[-1][1]))
        else: merged.append((a,b))
    return all(any(c<=a+1e-9 and d>=b-1e-9 for c,d in merged) for a,b in old)


def angle_stats(vectors):
    v=np.asarray(vectors,float)
    if len(v)<2: return (0.,0.)
    if not np.isfinite(v).all() or np.any(np.linalg.norm(v,axis=1)<1e-10):
        return (np.inf,np.inf)
    v=_unit(v); a,b=v[:-1],v[1:]
    angles=np.arctan2(np.linalg.norm(np.cross(a,b),axis=1),np.einsum('ij,ij->i',a,b))
    return float(angles.sum()),float(angles.max())


def run_stats(runs,direction=None):
    """Separate motion metrics; no combined physical-paint-quality score."""
    length=turn=peak=aim=aim_peak=back=0.; points=0
    for p,n,_ in runs:
        diff=np.diff(p,axis=0); length+=float(np.linalg.norm(diff,axis=1).sum())
        t,m=angle_stats(diff); turn+=t; peak=max(peak,m)
        t,m=angle_stats(n); aim+=t; aim_peak=max(aim_peak,m)
        if direction is not None: back+=float(np.maximum(-(diff@direction),0.).sum())
        points+=len(p)
    return dict(runs=len(runs),points=points,length=length,turn=turn,peak=peak,
                aim=aim,aim_peak=aim_peak,back=back)


def better_runs(old,new,direction,max_angle):
    """Accept continuity recovery or smoother motion, not extra fragmentation.

    Joining previously rejected intervals may introduce legitimate curvature.
    In that case bound the new peak angular change by the larger of the
    baseline peak and the configured orientation-change limit. With equal
    run counts require non-increasing peak changes and normalized turning.
    Existing geometry validation remains independently mandatory.
    """
    if not new: return False
    if not old: return True
    a,b=run_stats(old,direction),run_stats(new,direction)
    if b['runs']>a['runs'] or not all(np.isfinite(list(b.values()))): return False
    if b['back']>a['back']+1e-7: return False
    if b['runs']<a['runs']:
        cap=np.deg2rad(max_angle)
        return b['peak']<=max(a['peak'],cap)+1e-7 and b['aim_peak']<=max(a['aim_peak'],cap)+1e-7
    # Compare changes per millimetre if the candidate recovers additional length.
    al=max(a['length'],1e-9); bl=max(b['length'],1e-9)
    if b['peak']>a['peak']+1e-7 or b['aim_peak']>a['aim_peak']+1e-7: return False
    if b['turn']/bl>a['turn']/al+1e-9 or b['aim']/bl>a['aim']/al+1e-9: return False
    return (b['turn']/bl<a['turn']/al-1e-7 or b['aim']/bl<a['aim']/al-1e-7 or
            (b['points']<a['points'] and b['length']>=a['length']-1e-7))


def corridor_knots(x, lower, upper, first, last):
    """Pull a piecewise-straight string through a monotone height corridor.

    Each source profile vertex supplies a vertical feasible interval. Extend
    the current straight segment until its feasible slope interval becomes
    empty; place a knot at the active blocking bound, and continue from there.
    No fixed waypoint interval or interpolation across disconnected chains.
    Returns indices and support heights, to be independently revalidated.
    """
    x=np.asarray(x,float); lo=np.asarray(lower,float).copy(); hi=np.asarray(upper,float).copy()
    if len(x)<2 or np.any(np.diff(x)<=0) or np.any(lo>hi): raise ValueError('invalid support corridor')
    eps=1e-10*max(1.,float(np.max(np.abs(np.r_[lo,hi]))))
    if not (lo[0]-eps<=first<=hi[0]+eps and lo[-1]-eps<=last<=hi[-1]+eps):
        raise ValueError('invalid corridor endpoints')
    lo[0]=hi[0]=first; lo[-1]=hi[-1]=last
    k=[0]; y=[float(first)]; i=0
    while i<len(x)-1:
        low=-np.inf; high=np.inf; il=ih=i
        for j in range(i+1,len(x)):
            dx=x[j]-x[i]; a=(lo[j]-y[-1])/dx; b=(hi[j]-y[-1])/dx
            if a>high+1e-13:
                k.append(ih); y.append(float(hi[ih])); break
            if b<low-1e-13:
                k.append(il); y.append(float(lo[il])); break
            if a>low: low,il=a,j
            if b<high: high,ih=b,j
        else:
            k.append(len(x)-1);y.append(float(last))
        if k[-1]<=i: raise ValueError('corridor progress failure')
        i=k[-1]
    return np.asarray(k,int),np.asarray(y,float)


def maximal_support_links(x, lower, upper, first, last, *, bias=1.):
    """Longest feasible straight extensions through a source-height corridor.

    Unlike a shortest string along its edges, link endpoints are free inside
    each permitted height interval. This favors sparse industrial linear
    moves and avoids tracking every small faceted boundary turn.
    """
    x=np.asarray(x,float); lo=np.asarray(lower,float).copy(); hi=np.asarray(upper,float).copy()
    if len(x)<2 or np.any(np.diff(x)<=0) or np.any(lo>hi): raise ValueError('invalid support corridor')
    eps=1e-10*max(1.,float(np.max(np.abs(np.r_[lo,hi]))))
    if not (lo[0]-eps<=first<=hi[0]+eps and lo[-1]-eps<=last<=hi[-1]+eps):
        raise ValueError('invalid support endpoints')
    lo[0]=hi[0]=first; lo[-1]=hi[-1]=last
    k=[0]; y=[float(first)]; i=0
    while i<len(x)-1:
        low=-np.inf; high=np.inf
        for j in range(i+1,len(x)):
            dx=x[j]-x[i]; a=(lo[j]-y[-1])/dx; b=(hi[j]-y[-1])/dx
            if a>high+1e-13 or b<low-1e-13:
                # Continue toward the new constraint as far as the previous
                # feasible slope interval permits. Endpoint is on the last
                # feasible source station, rather than an older bound vertex.
                edge=high if a>high else low
                slope=bias*edge+(1.-bias)*(.5*(low+high))
                end=j-1
                if end<=i or not np.isfinite(slope): raise ValueError('support extension failed')
                height=float(np.clip(y[-1]+slope*(x[end]-x[i]),lo[end],hi[end]))
                k.append(end); y.append(height)
                break
            low=max(low,a); high=min(high,b)
        else:
            k.append(len(x)-1); y.append(float(last))
        if k[-1]<=i: raise ValueError('support progress failure')
        i=k[-1]
    return np.asarray(k,int),np.asarray(y,float)
