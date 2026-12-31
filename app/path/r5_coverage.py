"""Incremental, sparse footprint witnesses; the unchanged GUI mask is final.

Per-stroke masks are a conservative planning proxy: the GUI queries the nearest
12 samples globally instead of per stroke. Final comparison is independent and
mandatory. No physical paint or occlusion guarantee is implied.
"""
from __future__ import annotations

import numpy as np
from scipy.spatial import cKDTree

BARY=np.array([[1/3,1/3,1/3],[.8,.1,.1],[.1,.8,.1],[.1,.1,.8],[.45,.45,.1],[.45,.1,.45],[.1,.45,.45]])


class FootprintWitness:
    def __init__(self,mesh,ids,normal_field,width,h,passes,*,unsigned=False):
        ids=np.unique(np.asarray(ids,int));ids=ids[mesh.area_faces[ids]>1e-12]
        self.xyz=np.einsum('ij,fjk->fik',BARY,mesh.triangles[ids]).reshape(-1,3)
        self.normals=np.repeat(normal_field[ids],len(BARY),axis=0)
        # Exact AABB broad phase. Sort once, choose the narrowest axis window
        # for each stroke, then apply the same three-coordinate predicate.
        self.orders=[np.argsort(self.xyz[:,axis],kind="stable") for axis in range(3)]
        self.sorted_xyz=[self.xyz[order,axis] for axis,order in enumerate(self.orders)]
        self.width=float(width);self.h=float(h);self.unsigned=unsigned
        self.counts=np.zeros(len(self.xyz),np.int32);self.cache={}
        for p in passes:self.counts[self.hits(p)]+=1
        self.original=self.counts>0

    def hits(self,p):
        state=getattr(p,'process_state',None)
        if state is not None and not state.gun_on:return np.empty(0,dtype=np.intp)
        k=id(p)
        if k in self.cache and self.cache[k][0] is p:return self.cache[k][1]
        n=np.asarray(p.normals,float);n=n/np.maximum(np.linalg.norm(n,axis=1,keepdims=True),1e-12)
        q=np.asarray(p.points,float)-self.h*n
        tracks=[];aims=[];count=0
        for i,(a,b) in enumerate(zip(q[:-1],q[1:])):
            num=max(1,int(np.ceil(np.linalg.norm(b-a)/(self.width/12))))
            count+=num
            if count>2000000:raise ValueError('R5 footprint sampling limit reached')
            f=np.arange(num)[:,None]/num
            tracks.append(a+f*(b-a));aims.append(n[i]+f*(n[i+1]-n[i]))
        tracks.append(q[-1:]);aims.append(n[-1:]);track=np.concatenate(tracks);aim=np.concatenate(aims)
        r=self.width/2
        lo=track.min(axis=0)-r;hi=track.max(axis=0)+r
        ranges=[(int(np.searchsorted(values,lo[axis],side="left")),
                 int(np.searchsorted(values,hi[axis],side="right")))
                for axis,values in enumerate(self.sorted_xyz)]
        axis=min(range(3),key=lambda i:ranges[i][1]-ranges[i][0])
        a,b=ranges[axis];ids=self.orders[axis][a:b]
        xyz=self.xyz[ids]
        ids=np.sort(ids[np.all((xyz>=lo)&(xyz<=hi),axis=1)]);found=[]
        from app.path.coverage_candidates import compatible_hits
        from app.path.surface_hybrid import use_complete_witness
        tree=cKDTree(track);k_near=min(12,len(track));complete=use_complete_witness()
        for start in range(0,len(ids),8192):
            ix=ids[start:start+8192]
            if complete:
                hit=compatible_hits(tree,aim,self.xyz[ix],self.normals[ix],r,self.unsigned)
            else:
                dist,j=tree.query(self.xyz[ix],k=k_near,distance_upper_bound=r)
                dist=dist.reshape(len(ix),-1);j=j.reshape(len(ix),-1)
                dot=np.einsum('ijk,ik->ij',aim[np.minimum(j,len(track)-1)],self.normals[ix])
                if self.unsigned:dot=np.abs(dot)
                hit=np.any(np.isfinite(dist)&(dot>.5),axis=1)
            found.append(ix[hit])
        hit=np.concatenate(found) if found else np.empty(0,int)
        self.cache[k]=(p,hit)
        return hit

    def replace(self,old,new):
        """Accept all-or-nothing; never uncover a previously hit witness."""
        counts=self.counts.copy()
        for p in old:counts[self.hits(p)]-=1
        for p in new:counts[self.hits(p)]+=1
        if np.any(counts<0) or np.any(self.original&(counts==0)):return False
        self.counts=counts
        return True


def keeps_gui_samples(before,after):
    a,b=before['sample_hits'],after['sample_hits']
    return bool(a.shape==b.shape and not np.any(a&~b) and
                np.isfinite([before['percent'],after['percent']]).all() and
                after['percent']+1e-9>=before['percent'])
