"""Mesh Flow-only geometric predicates; no spatial-index dependency required.
All distances are in the application's mesh coordinate units (expected mm).
"""
from __future__ import annotations

from collections import OrderedDict
from time import perf_counter

import numpy as np
import trimesh

from .spatial_index import SpatialIndex

EPS = 1e-7


def unit(v):
    v = np.asarray(v, dtype=float)
    l = np.linalg.norm(v)
    if v.shape != (3,) or not np.isfinite(l) or l < EPS:
        raise ValueError('Mesh Flow: invalid direction vector')
    return v / l


class Geometry:
    def __init__(self, mesh):
        self.mesh = mesh
        self.tri = np.asarray(mesh.triangles, dtype=float)
        if not len(self.tri) or not np.isfinite(self.tri).all():
            raise ValueError('Mesh Flow: empty or invalid mesh')
        self.lo = self.tri.min(axis=1)
        self.hi = self.tri.max(axis=1)
        self.e1 = self.tri[:, 1] - self.tri[:, 0]
        self.e2 = self.tri[:, 2] - self.tri[:, 0]
        self.scale = max(float(np.ptp(self.tri.reshape(-1, 3), axis=0).max()), 1.)
        self.eps = max(EPS, self.scale * 1e-10)
        self.index = SpatialIndex(self.lo,self.hi)
        self._watertight = bool(mesh.is_watertight)
        self._bounds_cache = {}
        self._exterior_cache = OrderedDict()
        self.cache_hits = 0
        self.cache_misses = 0
        self.deadline = None
        self.stage = 'geometry'
        self._last_report = perf_counter()

    def checkpoint(self, stage=None):
        now = perf_counter()
        if stage is not None:
            from app.factory.c24_support import report
            report("Mesh Flow: "+stage)
            self.stage = stage
            print(f'Mesh Flow: {stage}', flush=True)
            self._last_report = now
        elif now - self._last_report >= 5:
            print(f'Mesh Flow: still processing {self.stage}; clearance checks={self.cache_misses}, reused={self.cache_hits}', flush=True)
            self._last_report = now
        if self.deadline is not None and now >= self.deadline:
            raise TimeoutError(f'Mesh Flow: search budget exceeded at {self.stage}; no incomplete route published. Try one region or increase SMARTGRID_MESH_FLOW_TIMEOUT_S.')

    def ray_hits(self, origin, direction, max_dist=np.inf, ids=None):
        """Two-sided Moller-Trumbore ray hits. No mesh winding dependency."""
        o = np.asarray(origin, float); d = unit(direction)
        if ids is None:
            ids = self.index.ray(o,d,max_dist,self.eps)
        ids = np.asarray(ids, dtype=int)
        if not len(ids):
            return np.empty(0), ids
        e1, e2 = self.e1[ids], self.e2[ids]
        p = np.cross(d, e2)
        det = np.einsum('ij,ij->i', e1, p)
        good = np.abs(det) > 1e-12 * np.linalg.norm(e1, axis=1) * np.linalg.norm(e2, axis=1)
        inv = np.divide(1., det, out=np.zeros_like(det), where=good)
        s = o - self.tri[ids, 0]
        u = np.einsum('ij,ij->i', s, p) * inv
        q = np.cross(s, e1)
        v = (np.einsum("ij,j->i",q,d)) * inv
        t = np.einsum('ij,ij->i', e2, q) * inv
        good &= (u >= -1e-9) & (v >= -1e-9) & (u+v <= 1+1e-9) & (t >= -self.eps) & (t <= max_dist+self.eps)
        t, ids = t[good], ids[good]
        order = np.argsort(t, kind='stable')
        return t[order], ids[order]

    def first_hit(self, origin, direction):
        t, ids = self.ray_hits(origin, direction)
        return (float(t[0]), int(ids[0])) if len(t) else None

    def inside(self, point):
        if not self._watertight:
            return None
        # Multiple skew rays, parity with coincident edge hits deduplicated.
        votes = []
        for d in ([1,.371,.193], [.217,1,.419], [.313,.117,1]):
            t, _ = self.ray_hits(point, d)
            t = t[t > self.eps]
            votes.append(bool(len(t) and (1+np.count_nonzero(np.diff(t)>self.eps))%2))
        return votes[0] if all(v == votes[0] for v in votes) else None

    @staticmethod
    def _point_segment_sq(p, a, b):
        v = b-a
        vv = np.einsum('ij,ij->i', v, v)
        t = np.clip(np.divide(np.einsum('ij,ij->i', p-a, v), vv, out=np.zeros_like(vv), where=vv>0),0,1)
        return np.sum((p-a-t[:,None]*v)**2,axis=1)

    def segment_clear(self, a, b, clearance=0.):
        """Segment/triangle distance test, including coplanar and tangent contact.
        Endpoints, triangle edges, and interior plane crossing are considered.
        AABB filtering is conservative; no fixed-distance collision sampling.
        """
        a,b = np.asarray(a,float),np.asarray(b,float)
        if not np.isfinite([a,b]).all() or not np.isfinite(clearance) or clearance < 0:
            return False
        c = max(float(clearance), self.eps)
        ids = self.index.box(np.minimum(a,b)-c,np.maximum(a,b)+c)
        v = b-a; length = np.linalg.norm(v)
        if length <= self.eps:
            return False
        if not len(ids):
            return True
        t,_ = self.ray_hits(a,v,length,ids)
        if len(t):
            return False
        tri = self.tri[ids]
        # A triangle with repeated/collinear vertices is still an obstacle.
        # Use plane projection for well-conditioned faces and the edge tests
        # below for collapsed faces. For thin faces, inflate the edge clearance
        # by the maximum altitude to the longest edge (conservative envelope).
        e1=tri[:,1]-tri[:,0]; e2=tri[:,2]-tri[:,0]
        normal=np.cross(e1,e2)
        area2=np.linalg.norm(normal,axis=1)
        longest=np.sqrt(np.maximum.reduce([np.sum(e1*e1,axis=1),
            np.sum(e2*e2,axis=1),np.sum((e2-e1)**2,axis=1)]))
        regular=(longest>0)&(area2>1e-10*longest**2)
        altitude=np.divide(area2,longest,out=np.zeros_like(area2),where=longest>0)
        edge_c2=(c+np.where(regular,0.,altitude))**2
        if not np.isfinite(edge_c2).all(): return False
        if np.any(regular):
            tr=tri[regular]; nn=normal[regular]/area2[regular,None]
            for p in (a,b):
                h=np.einsum('ij,ij->i',p-tr[:,0],nn)
                q=p-h[:,None]*nn
                inside=np.ones(len(tr),dtype=bool)
                for i,j in ((0,1),(1,2),(2,0)):
                    edge=tr[:,j]-tr[:,i]
                    side=np.einsum('ij,ij->i',np.cross(edge,q-tr[:,i]),nn)
                    inside &= side >= -self.eps*np.linalg.norm(edge,axis=1)
                if not np.isfinite(h).all() or not np.isfinite(q).all(): return False
                if np.any(inside & (np.abs(h)<=c)): return False
        vv = float(v@v)
        for i,j in ((0,1),(1,2),(2,0)):
            e,f=tri[:,i],tri[:,j]; w=f-e
            for p in (a,b):
                if np.any(self._point_segment_sq(p,e,f)<=edge_c2): return False
            for p in (e,f):
                t0=np.clip(np.einsum("ij,j->i",p-a,v)/vv,0,1)
                if np.any(np.sum((p-a-t0[:,None]*v)**2,axis=1)<=edge_c2): return False
            # Interior closest pair on two segments.
            ww=np.sum(w*w,axis=1); vw=np.einsum("ij,j->i",w,v); r=a-e
            vr=np.einsum("ij,j->i",r,v); wr=np.sum(w*r,axis=1); den=vv*ww-vw*vw
            good=den>1e-14*vv*ww
            s=np.divide(vw*wr-ww*vr,den,out=np.zeros_like(den),where=good)
            t1=np.divide(vv*wr-vw*vr,den,out=np.zeros_like(den),where=good)
            good &= (s>=0)&(s<=1)&(t1>=0)&(t1<=1)
            if np.any(good & (np.sum((r+s[:,None]*v-t1[:,None]*w)**2,axis=1)<=edge_c2)):
                return False
        return True

    def path_clear(self, pts, clearance=0.):
        pts=np.asarray(pts,float)
        return (len(pts)>=2 and all(self.segment_clear(a,b,clearance) for a,b in zip(pts[:-1],pts[1:])))

    def upper_bound(self, n):
        key=tuple(n)
        if key not in self._bounds_cache:
            self._bounds_cache[key]=float(np.einsum('ijk,k->ij',self.tri,n).max())
        return self._bounds_cache[key]

    def exterior_segment(self,a,b,n,clearance=0.):
        # Exact floating-point keys only; no coordinate rounding or relaxed clearance.
        # Geometry is immutable for the lifetime of a generation job.
        self.checkpoint()
        a,b,n = np.asarray(a,float),np.asarray(b,float),np.asarray(n,float)
        key=(a.tobytes(),b.tobytes(),n.tobytes(),float(clearance))
        if key in self._exterior_cache:
            self.cache_hits += 1
            self._exterior_cache.move_to_end(key)
            return self._exterior_cache[key]
        self.cache_misses += 1
        result = self._exterior_segment_uncached(a,b,n,clearance)
        self._exterior_cache[key] = result
        if len(self._exterior_cache)>32768:
            self._exterior_cache.popitem(last=False)
        return result

    def _exterior_segment_uncached(self,a,b,n,clearance=0.):
        """Directional exterior certificate: no triangle in outward curtain.
        Includes coplanar triangles. This is not absolute solid classification
        for an open shell. Clearance is independently checked in 3D.
        """
        a,b=np.asarray(a,float),np.asarray(b,float); n=unit(n)
        if not self.segment_clear(a,b,clearance): return False
        if self._watertight and self.inside(a) is not False: return False
        v=b-a; w=v-n*(v@n); length=np.linalg.norm(w)
        top=self.upper_bound(n)+max(clearance,1.)
        if length<=self.eps:
            low=a if a@n<=b@n else b
            return self.first_hit(low,n) is None
        d=w/length; side=np.cross(n,d)
        c=a+n*max(0.,top-a@n); e=b+n*max(0.,top-b@n)
        corners=np.array([a,b,c,e]); eps=self.eps*4
        ids=self.index.box(corners.min(axis=0)-eps,corners.max(axis=0)+eps)
        if not len(ids): return True
        t=self.tri[ids]-a
        x=np.einsum('ijk,k->ij',t,d); y=np.einsum('ijk,k->ij',t,side)
        z=np.einsum('ijk,k->ij',t,n)-x*(v@n)/length
        # Clip triangle in the vertical slice to x in [0,length], z>=0.
        # Ordinary crossing: two edge intersections; coplanar triangles:
        # include all three vertices and edges. For a linear height, maxima
        # on clipped intersection occur at endpoints or x boundaries.
        eligible=(y.min(axis=1)<=eps)&(y.max(axis=1)>=-eps)&(x.max(axis=1)>=-eps)&(x.min(axis=1)<=length+eps)&(z.max(axis=1)>=-eps)
        x,y,z=x[eligible],y[eligible],z[eligible]
        if not len(x): return True
        for xx,yy,zz in zip(x,y,z):
            pts=[]
            for i,j in ((0,1),(1,2),(2,0)):
                if abs(yy[i])<=eps: pts.append((xx[i],zz[i]))
                if yy[i]*yy[j]<0:
                    f=yy[i]/(yy[i]-yy[j]); pts.append((xx[i]+f*(xx[j]-xx[i]),zz[i]+f*(zz[j]-zz[i])))
            for u,h in pts:
                if -eps<=u<=length+eps and h>=-eps: return False
            for i,(u,h) in enumerate(pts):
                for v2,h2 in pts[i+1:]:
                    if abs(v2-u)<=eps: continue
                    for boundary in (0.,length):
                        f=(boundary-u)/(v2-u)
                        if 0<=f<=1 and h+f*(h2-h)>=-eps: return False
        return True
