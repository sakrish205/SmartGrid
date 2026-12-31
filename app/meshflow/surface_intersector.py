"""Lane-first directional envelope over the original selected-face mask.
All triangles occlude, even if not paintable. Sweep active slice segments
rather than scanning every segment for every interval.
"""
from __future__ import annotations

import numpy as np

from .geometry import EPS


class LaneSlicer:
    def __init__(self,mesh,region,spacing,direction,outward,geom=None):
        self.mesh=mesh; self.s=spacing; self.d=direction; self.n=outward
        tri=np.asarray(mesh.triangles,float) if geom is None else geom.tri
        self.eps=max(EPS,float(np.ptp(mesh.bounds,axis=0).max())*1e-9)
        self.numeric_seams_merged=0
        self._pilot_cache={}
        self._pair_indices={}
        self.seam_tol=.025 if getattr(region,'_meshflow_named_region',False) else self.eps
        self.selected=np.zeros(len(tri),dtype=bool); self.selected[np.asarray(region.face_indices,int)]=True
        self.coords=np.stack([np.einsum('ijk,k->ij',tri,v) for v in (direction,spacing,outward)],axis=-1)
        self.low=self.coords[:,:,1].min(axis=1); self.high=self.coords[:,:,1].max(axis=1)
        self.order=np.argsort(self.low,kind='stable'); self.sorted_low=self.low[self.order]

    def slice_segments(self,pos):
        # Clip exact triangle edges in scan coordinates. Include edges lying
        # on a lane plane, regardless of winding; duplicate faces are handled
        # by the envelope. Coplanar triangles contribute all their edges.
        stop=np.searchsorted(self.sorted_low,pos+self.eps,side='right')
        ids=self.order[:stop]; ids=ids[self.high[ids]>=pos-self.eps]
        if not len(ids):return np.empty((0,2,2)),ids
        tri=self.coords[ids]; y=tri[:,:,1]-pos; eps=self.eps
        on=np.abs(y)<=eps; y[on]=0
        points=np.full((len(ids),6,2),np.nan)
        for i,j in ((0,1),(1,2),(2,0)):
            a=tri[:,i][:,[0,2]]; b=tri[:,j][:,[0,2]]
            points[on[:,i],i]=a[on[:,i]]
            cross=y[:,i]*y[:,j]<0
            t=y[cross,i]/(y[cross,i]-y[cross,j]); points[cross,3+i]=a[cross]+t[:,None]*(b[cross]-a[cross])
        valid=np.isfinite(points[:,:,0]); coplanar=on.all(axis=1)
        rows=np.flatnonzero((valid.sum(axis=1)>=2)&~coplanar)
        order=np.argsort(~valid[rows],axis=1,kind='stable')[:,:2]
        seg=points[rows[:,None],order]; out_ids=ids[rows]
        if coplanar.any():
            cp=tri[coplanar][:,:,[0,2]]
            edges=np.concatenate([cp[:,[i,j]] for i,j in ((0,1),(1,2),(2,0))],axis=0)
            seg=np.concatenate([seg,edges],axis=0); out_ids=np.concatenate([out_ids,np.tile(ids[coplanar],3)])
        return seg,out_ids

    def remember_pilot(self,pos):
        """Cache only pilot lanes, including their diagnostic seam counts."""
        pos=float(pos)
        before=self.numeric_seams_merged
        chains=self.chains(pos)
        self._pilot_cache[pos]=(chains,self.numeric_seams_merged-before)
        return chains

    def chains(self,pos):
        pos=float(pos)
        cached=self._pilot_cache.get(pos)
        if cached is not None:
            chains,seams=cached
            self.numeric_seams_merged+=seams
            return chains
        seg,ids=self.slice_segments(pos); eps=self.eps
        if not len(seg):return []
        x=seg[:,:,0].copy(); z=seg[:,:,1].copy()
        swap=x[:,0]>x[:,1]; x[swap]=x[swap,::-1]; z[swap]=z[swap,::-1]
        keep=x[:,1]-x[:,0]>eps; x,z,ids=x[keep],z[keep],ids[keep]
        if not len(x):return []
        selected=self.selected[ids]
        m=(z[:,1]-z[:,0])/(x[:,1]-x[:,0]); b=z[:,0]-m*x[:,0]
        # Group endpoint coordinates within floating-point tolerance only.
        # No arbitrary millimetre-scale bridging of genuine holes.
        breaks=np.sort(x.ravel()); breaks=breaks[np.r_[True,np.diff(breaks)>eps]]
        starts=np.argsort(x[:,0],kind='stable'); ends=np.argsort(x[:,1],kind='stable'); si=ei=0
        active=set(); chains=[]; chain=[]; pending_gap=None
        def flush(reason='end'):
            nonlocal chain,pending_gap
            if len(chain)>=2:
                chains.append(np.asarray(chain));pending_gap=reason
            elif reason=='excluded':pending_gap='excluded'
            chain=[]
        for l,r in zip(breaks[:-1],breaks[1:]):
            if r-l<=eps:continue
            mid=(l+r)*.5
            while si<len(starts) and x[starts[si],0]<=mid:
                active.add(int(starts[si]));si+=1
            while ei<len(ends) and x[ends[ei],1]<mid:
                active.discard(int(ends[ei]));ei+=1
            if not active:flush("empty");continue
            # Common mesh slices have one or two active segments. Avoid tiny
            # temporary arrays and pair loops in those cases. Preserve the
            # original upper-envelope and tie/selection rules exactly.
            active_ids=sorted(active)
            cuts=[l,r]
            if len(active_ids)==2:
                i,j=active_ids
                den=m[i]-m[j]
                if abs(den)>1e-12:
                    cross=(b[j]-b[i])/den
                    if l+eps<cross<r-eps:cuts=[l,cross,r]
            elif len(active_ids)>2:
                aidx=np.asarray(active_ids,dtype=int)
                if len(aidx)<=32:
                    # Batch the exact same pair intersections for ordinary
                    # layered shells. Limit temporary quadratic storage.
                    count=len(aidx)
                    pairs=self._pair_indices.get(count)
                    if pairs is None:
                        pairs=np.triu_indices(count,1)
                        self._pair_indices[count]=pairs
                    ii,jj=aidx[pairs[0]],aidx[pairs[1]]
                    den=m[ii]-m[jj]; good=np.abs(den)>1e-12
                    cross=(b[jj[good]]-b[ii[good]])/den[good]
                    cuts.extend(cross[(cross>l+eps)&(cross<r-eps)].tolist())
                else:
                    for i,k in enumerate(aidx[:-1]):
                        other=aidx[i+1:]; den=m[k]-m[other]; good=np.abs(den)>1e-12
                        cross=(b[other[good]]-b[k])/den[good]
                        cuts.extend(cross[(cross>l+eps)&(cross<r-eps)].tolist())
                cuts=sorted(set(cuts))
            for a,c in zip(cuts[:-1],cuts[1:]):
                if c-a<=eps:continue
                if len(active_ids)==1:
                    k=active_ids[0]
                    if not selected[k]:flush("excluded");continue
                elif len(active_ids)==2:
                    i,j=active_ids
                    hi=m[i]*(a+c)*.5+b[i]; hj=m[j]*(a+c)*.5+b[j]
                    high=max(hi,hj)
                    si_ok=selected[i] and abs(hi-high)<=eps
                    sj_ok=selected[j] and abs(hj-high)<=eps
                    if not (si_ok or sj_ok):flush("excluded");continue
                    k=i if si_ok and (not sj_ok or hi>=hj) else j
                else:
                    h=m[aidx]*(a+c)*.5+b[aidx]; high=h.max(); top=aidx[np.abs(h-high)<=eps]
                    # Coincident duplicate triangles can represent the same surface.
                    good=top[selected[top]]
                    if not len(good):flush("excluded");continue
                    k=int(good[np.argmax(m[good]*(a+c)*.5+b[good])])
                p=np.array([a,pos,m[k]*a+b[k]]); q=np.array([c,pos,m[k]*c+b[k]])
                if chain and np.linalg.norm(chain[-1]-p)>eps*8:
                    if abs(chain[-1][0]-p[0])<=eps*8 and abs(chain[-1][2]-p[2])<=self.seam_tol:
                        # Two selected profile pieces at the same projected
                        # coordinate with a numerical-depth seam. Snap outward.
                        chain[-1]=np.array([p[0],pos,max(chain[-1][2],p[2])]);self.numeric_seams_merged+=1
                    else:flush('step')
                if not chain:
                    # Only stitch very small no-hit CAD cracks. Never bridge an
                    # excluded visible interval; explicit face masks use eps only.
                    if pending_gap=='empty' and chains and 0<=p[0]-chains[-1][-1,0]<=self.seam_tol and abs(p[2]-chains[-1][-1,2])<=self.seam_tol:
                        chain=list(chains.pop());self.numeric_seams_merged+=1
                        if p[0]-chain[-1][0]>eps:chain.append(p)
                    else:chain.append(p)
                if np.linalg.norm(chain[-1]-q)>eps:chain.append(q)
        flush()
        basis=np.stack([self.d,self.s,self.n])
        return [c@basis for c in chains]


def visible_intervals(mesh,region,plane_normal,plane_origin,direction,outward):
    return LaneSlicer(mesh,region,plane_normal,direction,outward).chains(float(plane_origin@plane_normal))


def intersect_region(mesh,region,plane_normal,plane_origin):
    d=np.asarray(region.primary_direction,float); n=np.cross(d,plane_normal); n/=np.linalg.norm(n)
    return visible_intervals(mesh,region,plane_normal,plane_origin,d,n)


def clip_chains_to_side(chain,n,floor,eps):
    """Clip a piecewise-linear visible chain to the named side half-space."""
    if len(chain)>=2 and np.all(chain@n>=floor+eps*8):
        delta=np.diff(chain,axis=0)
        if np.all(np.linalg.norm(delta,axis=1)>eps*8):
            return [np.asarray(chain).copy()]
    out=[];current=[]
    for a,b in zip(chain[:-1],chain[1:]):
        ha=float(a@n-floor);hb=float(b@n-floor)
        if ha<0 and hb<0:
            if len(current)>=2:out.append(np.asarray(current))
            current=[];continue
        p,q=a,b
        if ha<0:p=a+(b-a)*(-ha)/(hb-ha)
        if hb<0:q=a+(b-a)*ha/(ha-hb)
        if np.linalg.norm(q-p)<=eps:continue
        if current and np.linalg.norm(current[-1]-p)>eps*8:
            if len(current)>=2:out.append(np.asarray(current))
            current=[]
        if not current:current.append(p)
        current.append(q)
    if len(current)>=2:out.append(np.asarray(current))
    return out
