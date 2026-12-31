"""Conservative vertical contact columns, using the actual source triangles.

A rectangular contact is accepted only if its underside is a single oriented
height field, covering the complete rectangle without holes, overlapping
sheets or unproved seams. The source is never repaired or approximated.
The pad is a watertight extrusion of this exact piecewise-linear surface.
Every source triangle crossing the column is screened against the cap.
This is virtual geometry, not a structural design or a load rating.
"""
from collections import OrderedDict
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class ContactFootprint:
    xy: tuple
    width: float
    face_ids: tuple
    bottom: float


def _cross(a,b):
    return a[...,0]*b[...,1]-a[...,1]*b[...,0]


def _clip(poly, normal, offset):
    """Clip a 3-D polygon by an XY half-plane; interpolate real XYZ."""
    if not len(poly): return poly
    d=poly[:,:2]@normal-offset
    if np.all(d>=0.): return poly
    if np.all(d<0.): return np.empty((0,3))
    out=[]
    for i in range(len(poly)):
        a,b=poly[i-1],poly[i]; da,db=d[i-1],d[i]
        if (da>=0.) != (db>=0.):
            out.append(a+(b-a)*(da/(da-db)))
        if db>=0.: out.append(b)
    return np.asarray(out,float).reshape(-1,3)


def _rect_clip(tri,half):
    poly=tri
    for normal in (np.array([1.,0.]),np.array([-1.,0.]),np.array([0.,1.]),np.array([0.,-1.])):
        poly=_clip(poly,normal,-half)
        if not len(poly): break
    return poly


def _area(poly):
    if len(poly)<3: return 0.
    return float(_cross(poly[1:-1,:2]-poly[0,:2],poly[2:,:2]-poly[0,:2]).sum()/2.)


def _z_at(tri,xy):
    a,b,c=tri
    u=b-a; v=c-a; den=_cross(u[:2],v[:2])
    if abs(den)<1e-14: raise ValueError('Vertical contact face')
    delta=np.asarray(xy)-a[:2]
    return a[2]+_cross(delta,v[:2])/den*u[2]+_cross(u[:2],delta)/den*v[2]


class ContactAnalysis:
    """Per-orientation reusable triangle bounds and local column queries."""
    def __init__(self,mesh,R,contact,height):
        self.mesh=mesh
        self.vertices=(np.asarray(mesh.vertices,float)-contact)@R.T+[0.,0.,height]
        self.tri=self.vertices[np.asarray(mesh.faces,int)]
        self.lo=self.tri.min(axis=1); self.hi=self.tri.max(axis=1)
        self.normals=np.asarray(mesh.face_normals)@R.T
        self.centres=self.tri.mean(axis=1)
        self.tol=max(1e-6,min(1e-4,float(np.ptp(np.asarray(mesh.vertices),axis=0).max())*1e-9))
        self.source_faces=np.asarray(mesh.faces,int)
        # Successful first-hit results are immutable for this analysis pose.
        # Keep only a small per-instance cache: never share across poses or meshes.
        self._first_hit_cache=OrderedDict()
        # Bucket triangles by projected extent before building spatial trees.
        # Each tree uses its own conservative radius: a single very large face
        # must not make every small-face lookup a full mesh scan.
        from scipy.spatial import cKDTree
        half=(self.hi[:,:2]-self.lo[:,:2])/2
        centre=(self.hi[:,:2]+self.lo[:,:2])/2
        radius=half.max(axis=1)
        groups=np.floor(np.log2(np.maximum(radius,1.e-9))).astype(int)
        self._index=[]
        for group in np.unique(groups):
            ids=np.flatnonzero(groups==group)
            self._index.append((cKDTree(centre[ids]),ids,float(radius[ids].max())))

    def nearby(self,xy,width):
        xy=np.asarray(xy,float); half=width/2
        candidates=[]
        for tree,ids,radius in self._index:
            found=tree.query_ball_point(xy,half+radius+2*self.tol,p=np.inf)
            if found: candidates.append(ids[np.asarray(found,int)])
        if not candidates: return np.empty(0,dtype=int)
        ids=np.concatenate(candidates)
        keep=np.all(self.hi[ids,:2]>=xy-half-self.tol,axis=1)&np.all(self.lo[ids,:2]<=xy+half+self.tol,axis=1)
        return np.sort(ids[keep])

    def contact_at(self,xy):
        """First surface from floor; ties cannot hide a lower surface."""
        xy=np.asarray(xy,float)
        # Exact coordinates only; do not round, quantize or cache failures.
        # Non-finite coordinates retain the original query/error semantics.
        cache_key=tuple(xy) if xy.shape==(2,) and np.isfinite(xy).all() else None
        if cache_key is not None and cache_key in self._first_hit_cache:
            self._first_hit_cache.move_to_end(cache_key)
            return self._first_hit_cache[cache_key]
        ids=self.nearby(xy,0.)
        if not len(ids): raise ValueError('No downward first-hit contact')
        t=self.tri[ids]; a=t[:,0]; u=t[:,1]-a; v=t[:,2]-a
        den=_cross(u[:,:2],v[:,:2]); nonvertical=np.abs(den)>=1e-14
        ids=ids[nonvertical]; a=a[nonvertical]; u=u[nonvertical]; v=v[nonvertical]; den=den[nonvertical]
        delta=xy-a[:,:2]
        alpha=_cross(delta,v[:,:2])/den; beta=_cross(u[:,:2],delta)/den
        valid=(alpha>=-1e-10)&(beta>=-1e-10)&(alpha+beta<=1.+1e-10)
        if not np.any(valid): raise ValueError('No downward first-hit contact')
        z=a[valid,2]+alpha[valid]*u[valid,2]+beta[valid]*v[valid,2]
        hits=ids[valid]; first=int(np.lexsort((hits,z))[0]); face=int(hits[first])
        if self.normals[face,2]>-np.cos(np.deg2rad(75.)):
            raise ValueError('No downward first-hit contact')
        result=(float(z[first]),face)
        if cache_key is not None:
            self._first_hit_cache[cache_key]=result
            if len(self._first_hit_cache)>256:
                self._first_hit_cache.popitem(last=False)
        return result

    def cap(self,xy,width,seed=None,cancelled=lambda:False):
        """Construct and independently prove the exact contact-column geometry."""
        xy=np.asarray(xy,float); width=float(width); half=width/2
        if not np.isfinite([*xy,width]).all() or width<8.: raise ValueError('Invalid contact width')
        z,first=self.contact_at(xy)
        if seed is not None and abs(z-seed)>self.tol: raise ValueError('Selected contact is obstructed from floor')
        ids=self.nearby(xy,width); shift=np.array([xy[0],xy[1],z])
        if len(ids)>4096: raise ValueError('Local footprint exceeds bounded contact analysis budget')
        polygons={}; eligible={}
        for count,i in enumerate(ids):
            if count%64==0 and cancelled(): raise InterruptedError('Mounting cancelled')
            # The top is a graph of sufficiently downward-facing source faces.
            poly=_rect_clip(self.tri[i]-shift,half)
            if not len(poly): continue
            i=int(i); polygons[i]=poly
            if self.normals[i,2]<=-np.cos(np.deg2rad(75.)) and _area(poly)<-1e-12:
                eligible[i]=poly
        if first not in eligible: raise ValueError('No contact patch at first hit')
        # Only connected source faces can constitute one cap. Projected but
        # disconnected sheets are tested separately as potential obstructions.
        edges={}
        for i in eligible:
            f=self.source_faces[i]
            for a,b in zip(f,np.roll(f,-1)):
                edges.setdefault(tuple(sorted((int(a),int(b)))),[]).append(i)
        neighbours={}
        for fs in edges.values():
            if len(fs)>2: raise ValueError('Nonmanifold local contact patch')
            if len(fs)==2:
                a,b=fs; neighbours.setdefault(a,[]).append(b); neighbours.setdefault(b,[]).append(a)
        component={first}; queue=[first]
        while queue:
            for j in neighbours.get(queue.pop(),()):
                if j not in component: component.add(j); queue.append(j)
        # Weld only numerical duplicates; check the actual projected mesh,
        # including orientation, boundary and area. No hole filling.
        verts=[]; lookup={}; faces=[]
        def index(p):
            key=tuple(np.round(p,8))
            if key not in lookup: lookup[key]=len(verts); verts.append(p.copy())
            return lookup[key]
        for i in sorted(component):
            poly=eligible[i][::-1]
            vi=[index(p) for p in poly]
            for j in range(1,len(vi)-1):
                f=(vi[0],vi[j],vi[j+1]); t=np.asarray([verts[k] for k in f])
                if len(set(f))==3 and _area(t)>1e-12: faces.append(f)
        if not faces: raise ValueError('Empty contact cap')
        top=np.asarray(verts,float); f=np.asarray(faces,int)
        # Discard unused vertices from degenerate clipped edges.
        used=np.unique(f); remap=np.full(len(top),-1,int); remap[used]=np.arange(len(used)); top=top[used]; f=remap[f]
        edge_map={}
        for a,b,c in f:
            for u,v in ((a,b),(b,c),(c,a)):
                edge_map.setdefault(tuple(sorted((int(u),int(v)))),[]).append((int(u),int(v)))
        boundary=[]; degree={}
        for entries in edge_map.values():
            if len(entries)==2:
                if entries[0]!=entries[1][::-1]: raise ValueError('Overlapping/folded contact cap')
            elif len(entries)==1:
                a,b=entries[0]; points=top[[a,b],:2]
                if not any(np.all(np.abs(points[:,axis]-sign*half)<=1e-7) for axis in (0,1) for sign in (-1,1)):
                    raise ValueError('Contact footprint has a gap or interior boundary')
                boundary.append((a,b)); degree[a]=degree.get(a,0)+1; degree[b]=degree.get(b,0)+1
            else: raise ValueError('Nonmanifold contact cap')
        if not boundary or any(v!=2 for v in degree.values()): raise ValueError('Contact boundary is not a closed loop')
        # Require one boundary loop, not coincident sheets or extra components.
        linked={a:b for a,b in boundary}; start=boundary[0][0]; seen=set(); cur=start
        while cur not in seen and cur in linked:
            seen.add(cur); cur=linked[cur]
        if cur!=start or len(seen)!=len(boundary): raise ValueError('Contact cap has multiple boundaries')
        tri=top[f]; area=float(_cross(tri[:,1,:2]-tri[:,0,:2],tri[:,2,:2]-tri[:,0,:2]).sum()/2)
        if abs(area-width**2)>max(1e-7,width*1e-7): raise ValueError('Incomplete or overlapping contact footprint')
        # Screen every other source polygon over the actual piecewise-linear
        # cap, including vertical/degenerate projections. A linear height
        # difference attains its extrema at clipped polygon vertices.
        tl=tri[:,:,:2].min(axis=1); th=tri[:,:,:2].max(axis=1)
        for count,(i,poly) in enumerate(polygons.items()):
            if count%64==0 and cancelled(): raise InterruptedError('Mounting cancelled')
            if i in component: continue
            if poly[:,2].min()>top[:,2].max()+self.tol: continue
            if poly[:,2].max()<top[:,2].min()-self.tol:
                raise ValueError('Support column obstructed below contact')
            lo,hi=poly[:,:2].min(axis=0),poly[:,:2].max(axis=0)
            for j in np.flatnonzero(np.all(th>=lo-self.tol,axis=1)&np.all(tl<=hi+self.tol,axis=1)):
                t=tri[j]; q=poly
                for a,b in zip(t,np.roll(t,-1,axis=0)):
                    d=b[:2]-a[:2]; n=np.array([-d[1],d[0]])
                    q=_clip(q,n,float(n@a[:2]))
                    if not len(q): break
                if len(q):
                    delta=q[:,2]-_z_at(t,q[:,:2])
                    if np.min(delta)<-self.tol:
                        raise ValueError('Support column obstructed below contact')
                    # Additional contact inside the footprint is ambiguous,
                    # even if it is only a line or point on a different sheet.
                    if np.any((np.abs(delta)<=self.tol)&np.all(np.abs(q[:,:2])<half-1e-7,axis=1)):
                        raise ValueError('Non-designated source contact inside footprint')
                # Positive-area coincident faces not part of the designated
                # patch are ambiguous, not valid contact.
                if len(q) and abs(_area(q))>1e-10 and np.max(np.abs(q[:,2]-_z_at(t,q[:,:2])))<=self.tol:
                    raise ValueError('Overlapping source contact faces')
        # A vertical extrusion of a proven graph is a closed solid; make the
        # base plane entirely below its lowest point.
        top=top+shift; bottom=float(top[:,2].min()-max(3.,min(12.,width*.12)))
        n=len(top); lower=top.copy(); lower[:,2]=bottom
        sides=[]
        for a,b in boundary: sides.extend(((b,a,a+n),(b,a+n,b+n)))
        vertices=np.vstack((top,lower)); faces=np.vstack((f,f[:,::-1]+n,np.asarray(sides,int)))
        import trimesh
        solid=trimesh.Trimesh(vertices=vertices,faces=faces,process=False)
        if not solid.is_watertight or not solid.is_winding_consistent or solid.volume<=0:
            raise ValueError('Contact extrusion is not a closed oriented solid')
        return vertices,faces,ContactFootprint(tuple(float(x) for x in xy),width,tuple(sorted(component)),bottom)


def part_clear(analysis,part,allowed=(),cancelled=lambda:False):
    """Conservative source-triangle vs convex fixture solid screening.

    This checks surface interference, not closed-mesh containment. Exact
    containment and independent contact proof remain in Lock & Validate.
    Only the designated planar contact face may touch the source.
    """
    from scipy.spatial import ConvexHull
    v=np.asarray(part.vertices,float); lo=v.min(axis=0); hi=v.max(axis=0)
    ids=analysis.nearby((lo[:2]+hi[:2])/2,float(np.max(hi[:2]-lo[:2])))
    tol=analysis.tol
    ids=ids[np.all(analysis.hi[ids]>=lo-tol,axis=1)&np.all(analysis.lo[ids]<=hi+tol,axis=1)]
    if not len(ids): return True
    if part.name=='pad' and len(allowed):
        plane=part.centre-part.rotation[:,2]*part.half[2]
        on_plane=np.max(np.abs((analysis.tri[ids]-plane)@part.rotation[:,2]),axis=1)<=max(tol,1e-5)
        ids=ids[~(on_plane & np.isin(ids,allowed))]
    if not len(ids): return True
    planes=ConvexHull(v).equations
    t=analysis.tri[ids]
    dist=t@planes[:,:3].T+planes[:,3]
    # Reject a triangle if all three vertices are outside one common plane.
    candidates=np.flatnonzero(~np.any(np.all(dist>tol,axis=1),axis=1))
    for k in candidates:
        if cancelled(): raise InterruptedError('Mounting cancelled')
        poly=t[k]
        for plane in planes:
            if not len(poly): break
            d=tol-(poly@plane[:3]+plane[3]); out=[]
            for i in range(len(poly)):
                a,b=poly[i-1],poly[i]; da,db=d[i-1],d[i]
                if (da>=0)!=(db>=0): out.append(a+(b-a)*(da/(da-db)))
                if db>=0: out.append(b)
            poly=np.asarray(out,float).reshape(-1,3)
        if len(poly): return False
    return True


def planar_fixture_clear(model,T,fixture,cancelled=lambda:False,analysis=None):
    """A covered pad alone does not establish clear posts or heads."""
    from .validation import _pad_covered
    mesh=model.geometry.trimesh_mesh
    pads=[p for p in fixture.parts if p.name=='pad']
    if not pads or any(not _pad_covered(mesh,fixture.face_ids,T[:3,:3],fixture.contact,p,
                np.array([0.,0.,-fixture.spec.height]),1e-6) for p in pads): return False
    if analysis is None: analysis=ContactAnalysis(mesh,T[:3,:3],fixture.contact,fixture.spec.height)
    return all(part_clear(analysis,p,fixture.face_ids,cancelled) for p in fixture.parts)


def adaptive_fixture(model,T,fixture,cancelled=lambda:False,analysis=None):
    """Bounded deterministic contact-column search in final rotated coordinates.

    Exact cap coverage and obstruction proof are unchanged. A caller must not
    interpret the unchanged original fixture as successful adaptation.
    """
    from dataclasses import replace
    from itertools import combinations

    from .mounting import Part, box_part, side_vector, tapered_adapter
    spec=fixture.spec; mesh=model.geometry.trimesh_mesh
    # Manual triangle or dimensions retain their existing semantics. The
    # worker rejects unsafe conventional proposals instead of overriding them.
    if spec.seed is not None or spec.pad_width or spec.post_width: return fixture
    if cancelled(): raise InterruptedError('Mounting cancelled')
    if analysis is None: analysis=ContactAnalysis(mesh,T[:3,:3],fixture.contact,spec.height)
    base=next(p for p in fixture.parts if p.name=='base')
    bx,by=base.half[:2]; tb=float(base.vertices[:,2].max())
    post=next(p for p in fixture.parts if p.name=='post')
    minimum_post=8.  # geometric proposal floor, not a structural rating
    minimum_pad=10.
    pw=max(minimum_post,float(post.half[0]*2))  # independent of contact-pad width
    preferred=max(minimum_pad,min(30.,pw*1.3))
    if pw>min(2*bx,2*by): return fixture
    count={'Pedestal':1,'Dual post':2,'Frame':4}[spec.stand]
    direction=side_vector(spec.side,model.geometry.up_axis) if spec.side!='Automatic' else None
    mid=(analysis.vertices.min(axis=0)+analysis.vertices.max(axis=0))/2
    span=np.maximum(np.ptp(analysis.vertices,axis=0),1e-6)
    # Area-weighted geometric surface centre, never a mass/stability claim.
    centre=np.average(analysis.centres,axis=0,weights=np.asarray(mesh.area_faces))
    target=centre[:2].copy()
    # Named direction uses the original side orientation and does not flip it.
    # Centrality is measured in the final horizontal support plane, independent
    # of the absolute size and the old contact anchor.
    dims=span[:2]; scale=max(float(dims.max()),1.)
    def check():
        if cancelled(): raise InterruptedError('Mounting cancelled')
    def first(xy):
        try: return analysis.contact_at(xy)
        except ValueError: return None
    # Cache both successful and rejected exact queries within this pose.
    memo={}; hits={}
    def build_pad(xy,width):
        check(); xy=np.asarray(xy,float); key=(*np.round(xy,7),float(width))
        if key in memo: return memo[key]
        memo[key]=None
        hkey=tuple(np.round(xy,7)); hit=hits.get(hkey)
        if hkey not in hits: hit=first(xy); hits[hkey]=hit
        if hit is None: return None
        z,face=hit
        if z<=tb+5.: return None
        if direction is not None and float(np.asarray(mesh.face_normals)[face]@direction)<=0.: return None
        # Corners are a cheap necessary coverage screen, not the proof.
        half=width/2
        for dx,dy in ((-half,-half),(-half,half),(half,-half),(half,half)):
            if first(xy+[dx,dy]) is None: return None
        try: v,f,cap=analysis.cap(xy,width,cancelled=cancelled)
        except ValueError: return None
        if cap.bottom<=tb+1.: return None
        c=(v.min(axis=0)+v.max(axis=0))/2; half=np.ptp(v,axis=0)/2; r=np.eye(3)
        for a in (v,f,c,half,r): a.setflags(write=False)
        pad=Part('pad',v,f,c,half,r,cap)
        # Never reduce the main column to fit the pad. A short independent
        # taper is used when the column is wider than the pad or when a
        # direct wider column cannot clear the surrounding source surface.
        if pw<=width:
            column=box_part('post',[*xy,(tb+cap.bottom)/2],[pw,pw,cap.bottom-tb])
            if part_clear(analysis,column,cancelled=cancelled):
                memo[key]=(pad,(column,),cap); return memo[key]
        transition=max(5.,abs(pw-width)*.5)
        for length in (transition,transition*2.,transition*4.):
            lower=cap.bottom-length
            if lower<=tb+1.: continue
            adapter=tapered_adapter(xy,lower,cap.bottom,pw,width)
            if not part_clear(analysis,adapter,cancelled=cancelled): continue
            column=box_part('post',[*xy,(tb+lower)/2],[pw,pw,lower-tb])
            if not part_clear(analysis,column,cancelled=cancelled): continue
            memo[key]=(pad,(column,adapter),cap); return memo[key]
        return None

    def distinct(xy,width,chosen):
        return all(not np.all(np.abs(xy-np.array(c.xy))<(max(width,pw)+max(c.width,pw))/2+1e-6) for _,_,c in chosen)

    def assemble(chosen):
        # Shift the base to the contact-set centre rather than making the old
        # anchor a hard search boundary. User-specified dimensions are kept.
        lows=np.array([np.array(c.xy)-max(c.width,pw)/2 for _,_,c in chosen]); highs=np.array([np.array(c.xy)+max(c.width,pw)/2 for _,_,c in chosen])
        lo=lows.min(axis=0); hi=highs.max(axis=0); pos=(lo+hi)/2
        if np.any(hi-lo>2*base.half[:2]-1.e-6): return None
        new_base=box_part('base',[*pos,tb/2],[2*bx,2*by,tb])
        if not part_clear(analysis,new_base,cancelled=cancelled): return None
        ids=set(); parts=[new_base]
        for pad,support,cap in chosen:
            parts.extend((pad,*support)); ids.update(cap.face_ids)
        return replace(fixture,parts=tuple(parts),face_ids=tuple(sorted(ids)))

    def rank(chosen):
        xy=np.array([c.xy for _,_,c in chosen]); mean=xy.mean(axis=0)
        central=float(np.linalg.norm((mean-target)/dims))
        spread=0.
        if count==2:
            if np.linalg.norm(xy[0]-xy[1])<16.: return None
            spread=float(np.linalg.norm((xy[0]-xy[1])/dims))
        elif count==4:
            singular=np.linalg.svd(xy-mean,compute_uv=False)
            if singular[-1]<8.: return None
            spread=float(np.linalg.svd((xy-mean)/dims,compute_uv=False)[-1])
        area=sum(c.width**2 for _,_,c in chosen)/(count*preferred**2)
        # Penalize one-sided configurations in the normalized horizontal plane.
        # This is purely geometric balance, not a centre-of-mass/stability test.
        outside=np.maximum(np.maximum(xy.min(axis=0)-target,target-xy.max(axis=0)),0.)/dims
        balance=float(np.linalg.norm(outside))
        if count>1:
            radii=np.linalg.norm((xy-target)/dims,axis=1)
            balance+=float(np.std(radii))
        return central+.35*balance-.24*spread-.025*area

    widths=sorted({preferred,max(minimum_pad,preferred*.5),minimum_pad},reverse=True)
    def fit_at(xy,chosen):
        for width in widths:
            if distinct(xy,width,chosen):
                result=build_pad(xy,width)
                if result is not None: return result
        return None
    # Preserve the proven B5.2 named-face local path as the first option;
    # Automatic tries a geometry-centred pattern before the old anchor.
    offsets=[(0.,0.)] if count==1 else ([(s*bx*.5,0.) for s in (-1,1)] if bx>=by else [(0.,s*by*.5) for s in (-1,1)]) if count==2 else [(s*bx*.5,t*by*.5) for s in (-1,1) for t in (-1,1)]
    local_results=[]
    centres=[target,np.zeros(2)]
    for origin in centres:
        for factor in (1.,.6,.3):
            chosen=[]
            for dx,dy in offsets:
                result=None
                for delta in ((0.,0.),(-12.,0.),(12.,0.),(0.,-12.),(0.,12.)):
                    result=fit_at(origin+factor*np.array([dx,dy])+delta,chosen)
                    if result is not None: break
                if result is None: break
                chosen.append(result)
            if len(chosen)==count and rank(chosen) is not None:
                fitted=assemble(chosen)
                if fitted is not None:
                    local_results.append((rank(chosen),fitted))
            if count==1: break
        # Evaluate the centered patterns as a set, not just the first feasible
        # pad arrangement. Keep the bounded wide search for poor local fits.
        if local_results:
            best=min(local_results,key=lambda item:item[0])
            if best[0]<.05: return best[1]
    # Coarse-to-fine search over the transformed workpiece, independent of
    # the old anchor and old fixed ±height limit. Add triangle centres from
    # downward-facing regions so narrow strips are not missed by the grid.
    check()
    lo=analysis.vertices[:,:2].min(axis=0); hi=analysis.vertices[:,:2].max(axis=0)
    axes=[np.linspace(lo[i]+.04*dims[i],hi[i]-.04*dims[i],19) for i in range(2)]
    grid=np.array([(x,y) for x in axes[0] for y in axes[1]])
    eligible=analysis.normals[:,2]<=-np.cos(np.deg2rad(75.))
    if direction is not None: eligible &= np.asarray(mesh.face_normals)@direction>0.
    pts=analysis.centres[eligible,:2]; dist=np.linalg.norm((pts-target)/dims,axis=1)
    # Use at most one representative per spatial bin; select nearer-centre
    # triangles first within a bin. This bounds work even for dense tessellation.
    step=np.maximum(4.,dims/64.)
    bins=np.floor((pts-lo)/step).astype(int)
    order=np.argsort(dist,kind='stable')
    if len(order):
        _,idx=np.unique(bins[order],axis=0,return_index=True)
        pts=pts[order[np.sort(idx)]]
    pool=np.vstack((grid,pts,target[None,:]))
    distance=np.linalg.norm((pool-target)/dims,axis=1)
    order=np.argsort(distance,kind='stable')
    _,unique=np.unique(np.round(pool[order],5),axis=0,return_index=True)
    pool=pool[order[np.sort(unique)]]
    # Sample a balanced collection of potential support regions, not only
    # a cluster of neighbouring tiny triangles. At most 144 exact attempts.
    coarse_step=np.maximum(8.,dims/24.)
    keys=np.floor((pool-lo)/coarse_step).astype(int)
    seen={}; candidates=[]; tried=0
    for xy,key in zip(pool,keys):
        check(); k=tuple(key)
        if seen.get(k,0)>=3: continue
        if first(xy) is None: continue
        seen[k]=seen.get(k,0)+1; tried+=1
        result=build_pad(xy,minimum_pad)
        if result is not None:
            if count==1:
                fit=assemble([result])
                if fit is not None:
                    local_results.append((rank([result]),fit)); break
            elif distinct(xy,minimum_pad,candidates): candidates.append(result)
            if len(candidates)>=20: break
        if tried>=144: break
    if count>1 and len(candidates)>=count:
        ranked=[]
        for chosen in combinations(candidates,count):
            r=rank(chosen)
            if r is None: continue
            xy=np.array([c.xy for _,_,c in chosen])
            if np.any(np.ptp(xy,axis=0)+max(minimum_pad,pw)>2*base.half[:2]): continue
            ranked.append((r,chosen))
        for r,chosen in sorted(ranked,key=lambda v:v[0])[:12]:
            fit=assemble(chosen)
            if fit is not None: local_results.append((r,fit)); break
    return min(local_results,key=lambda item:item[0])[1] if local_results else fixture


def adaptive_assembly_issues(fixture,tolerance=1e-6):
    """Independent shape/connection review of the automatically built columns.

    Workpiece clearance is still checked separately in validate_model. This
    checks connected support geometry and dimensions, not structural strength.
    """
    pads=[p for p in fixture.parts if p.contact_footprint is not None]
    if not pads: return ()
    expected={'Pedestal':1,'Dual post':2,'Frame':4}.get(fixture.spec.stand,0)
    bases=[p for p in fixture.parts if p.name=='base']
    posts=[p for p in fixture.parts if p.name=='post']
    adapters=[p for p in fixture.parts if p.name=='adapter']
    if len(bases)!=1 or len(pads)!=expected or len(posts)!=expected or len(adapters)>expected:
        return ('Adaptive fixture has an incomplete support assembly',)
    if len(fixture.parts)!=1+len(pads)+len(posts)+len(adapters) or any(p.name!='pad' for p in pads):
        return ('Adaptive fixture contains an unexpected support component',)
    base=bases[0]; lo=base.vertices.min(axis=0); hi=base.vertices.max(axis=0)
    tol=max(float(tolerance),1e-8)
    width=max(15.,float(min((hi-lo)[:2]))*.12) if not fixture.spec.post_width else fixture.spec.post_width
    taken=set(); used_adapters=set(); spans=[]; issues=[]
    for pad in pads:
        cap=pad.contact_footprint; xy=np.asarray(cap.xy,float)
        matched=[(i,p) for i,p in enumerate(posts) if np.max(np.abs(p.centre[:2]-xy))<=tol]
        if len(matched)!=1 or matched[0][0] in taken:
            issues.append('Adaptive pad does not have one independent support post'); continue
        index,post=matched[0]; taken.add(index)
        plo,phi=post.vertices.min(axis=0),post.vertices.max(axis=0)
        if (np.max(np.abs((phi-plo)[:2]-width))>tol or abs(plo[2]-hi[2])>tol
                or phi[2]<=plo[2] or np.any(plo[:2]<lo[:2]-tol) or np.any(phi[:2]>hi[:2]+tol)):
            issues.append('Adaptive post dimensions or base connection changed')
        # Check the full box rather than relying only on the bounding width.
        from .mounting import box_part, tapered_adapter
        try:
            box=box_part('post',(plo+phi)/2,phi-plo)
            if (post.vertices.shape!=box.vertices.shape or
                    not np.allclose(post.vertices,box.vertices,rtol=0.,atol=tol) or not np.array_equal(post.faces,box.faces)):
                issues.append('Adaptive post no longer matches its column geometry')
        except ValueError:
            issues.append('Adaptive post geometry is invalid')
        attached=[(i,p) for i,p in enumerate(adapters) if np.max(np.abs(p.centre[:2]-xy))<=tol]
        if attached:
            if len(attached)!=1 or attached[0][0] in used_adapters:
                issues.append('Adaptive pad has an ambiguous transition connection'); continue
            ai,adapter=attached[0]; used_adapters.add(ai)
            try:
                target=tapered_adapter(xy,phi[2],cap.bottom,width,cap.width)
                import trimesh
                actual=trimesh.Trimesh(vertices=adapter.vertices,faces=adapter.faces,process=False)
                reference=trimesh.Trimesh(vertices=target.vertices,faces=target.faces,process=False)
                if (adapter.vertices.shape!=target.vertices.shape or not np.allclose(adapter.vertices,target.vertices,rtol=0.,atol=tol)
                        or not actual.is_watertight or not actual.is_winding_consistent or not actual.is_convex
                        or not np.isclose(actual.volume,reference.volume,rtol=1e-8,atol=tol)):
                    issues.append('Adaptive transition geometry or connection changed')
            except ValueError:
                issues.append('Adaptive transition is not connected to the column and pad')
        elif abs(phi[2]-cap.bottom)>tol or width>cap.width+tol:
            issues.append('Adaptive pad requires a connected transition to the main post')
        spans.append((xy,max(cap.width,width)))
    if len(taken)!=len(posts) or len(used_adapters)!=len(adapters):
        issues.append('Adaptive fixture contains an unconnected support component')
    for i,(a,wa) in enumerate(spans):
        if any(np.all(np.abs(a-b)<(wa+wb)/2-tol) for b,wb in spans[i+1:]):
            issues.append('Adaptive support footprints overlap'); break
    return tuple(dict.fromkeys(issues))
