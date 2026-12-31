"""Dependency-free, conservative triangle AABB hierarchy, built once per run."""
import numpy as np


class SpatialIndex:
    def __init__(self, lo, hi, leaf_size=32):
        self.lo=lo; self.hi=hi; self.centers=(lo+hi)*.5; self.nodes=[]
        def build(ids):
            low=lo[ids].min(axis=0); high=hi[ids].max(axis=0)
            k=len(self.nodes); self.nodes.append(None)
            if len(ids)<=leaf_size:
                self.nodes[k]=(low,high,None,None,ids)
            else:
                axis=int(np.argmax(np.ptp(self.centers[ids],axis=0)))
                mid=len(ids)//2; order=np.argpartition(self.centers[ids,axis],mid); ids=ids[order]
                l=build(ids[:mid]); r=build(ids[mid:]); self.nodes[k]=(low,high,l,r,None)
            return k
        build(np.arange(len(lo),dtype=np.int64))
    def box(self, low, high):
        out=[]; stack=[0]
        while stack:
            k=stack.pop(); lo,hi,l,r,ids=self.nodes[k]
            # Scalar comparisons avoid allocating two 3-element arrays at
            # every visited BVH node. Same inclusive AABB predicate.
            if (hi[0]<low[0] or hi[1]<low[1] or hi[2]<low[2] or
                lo[0]>high[0] or lo[1]>high[1] or lo[2]>high[2]): continue
            if ids is None: stack.extend((l,r))
            else:
                keep=np.all(self.hi[ids]>=low,axis=1)&np.all(self.lo[ids]<=high,axis=1)
                out.append(ids[keep])
        return np.concatenate(out) if out else np.empty(0,dtype=np.int64)
    def ray(self,o,d,limit,eps):
        out=[]; stack=[0]
        # Same slab predicates and traversal order; avoid per-node NumPy masks.
        # Fall back to the original vector path for unusual nonfinite inputs.
        if not np.isfinite(o).all() or not np.isfinite(d).all() or np.isnan(limit) or not np.isfinite(eps) or not np.any(np.abs(d)>1e-14):
            return self._ray_reference(o,d,limit,eps)
        axes=tuple((i,float(o[i]),float(d[i])) for i in range(3))
        parallel=tuple((i,x) for i,x,v in axes if abs(v)<=1e-14)
        moving=tuple((i,x,v) for i,x,v in axes if abs(v)>1e-14)
        far=float(limit+eps)
        while stack:
            k=stack.pop(); lo,hi,l,r,ids=self.nodes[k]
            if any(x<float(lo[i])-eps or x>float(hi[i])+eps for i,x in parallel): continue
            enter=0.; leave=far
            for i,x,v in moving:
                a=(float(lo[i])-eps-x)/v; b=(float(hi[i])+eps-x)/v
                if a>b: a,b=b,a
                enter=max(enter,a); leave=min(leave,b)
                if enter>leave: break
            if enter>leave: continue
            if ids is None: stack.extend((l,r))
            else: out.append(ids)
        return np.concatenate(out) if out else np.empty(0,dtype=np.int64)

    def _ray_reference(self,o,d,limit,eps):
        out=[]; stack=[0]; nz=np.abs(d)>1e-14
        while stack:
            k=stack.pop(); lo,hi,l,r,ids=self.nodes[k]
            if np.any(o[~nz]<lo[~nz]-eps) or np.any(o[~nz]>hi[~nz]+eps): continue
            a=(lo[nz]-eps-o[nz])/d[nz]; b=(hi[nz]+eps-o[nz])/d[nz]
            if max(0.,float(np.minimum(a,b).max()))>min(limit+eps,float(np.maximum(a,b).min())): continue
            if ids is None: stack.extend((l,r))
            else: out.append(ids)
        return np.concatenate(out) if out else np.empty(0,dtype=np.int64)
