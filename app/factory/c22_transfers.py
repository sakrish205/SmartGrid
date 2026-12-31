"""Factory geometric TCP transfer preview. No robot execution authority.
Reuse Mesh Flow's bounded exterior planner and full segment predicates.
Physical obstacles are detached from GUI objects and include hidden models.
"""
from dataclasses import dataclass
from time import perf_counter
from types import SimpleNamespace

import numpy as np

from .c1_state import fingerprint, immutable_array


@dataclass(frozen=True)
class Obstacle:
    name: str
    vertices: np.ndarray
    faces: np.ndarray
    transform: np.ndarray
    geometry_key: str


@dataclass(frozen=True)
class Cell:
    obstacles: tuple
    radius: float
    floor: float = 0.


@dataclass(frozen=True)
class Transfer:
    source: str
    target: str
    points: np.ndarray | None
    length_mm: float
    reason: str = ''
    gun_on: bool = False
    endpoint_frames: tuple = ()  # (normal, tangent) pairs; not robot trajectory orientations
    reference_length_mm: float | None = None
    candidate_count: int = 0
    search_limited: bool = False


def capture_cell(models, profile):
    from .workspace import rigid_matrix
    radius = float(profile.nozzle_radius_mm) if profile is not None else 0.
    if not np.isfinite(radius) or radius < 0:
        raise ValueError('Invalid nozzle clearance radius')
    obstacles=[]; cache={}
    def add(name,vertices,faces,transform):
        key=(id(vertices),id(faces))
        # Retain array objects in cache to prevent Python id reuse.
        if key not in cache:
            v=immutable_array(np.asarray(vertices,float)); f=immutable_array(np.asarray(faces,int))
            if v.ndim!=2 or v.shape[1]!=3 or not len(v) or f.ndim!=2 or f.shape[1]!=3 or not len(f) or f.min()<0 or f.max()>=len(v):
                raise ValueError('Invalid obstacle geometry: '+name)
            cache[key]=(vertices,faces,v,f,fingerprint((v,f)))
        _,_,v,f,digest=cache[key]
        obstacles.append(Obstacle(name,v,f,immutable_array(rigid_matrix(transform)),digest))
    for m in models:
        mesh=m.geometry.trimesh_mesh
        add(m.model_id,mesh.vertices,mesh.faces,m.transform)
        # Inferred solid components supplement source triangles, never replace them.
        topology=getattr(m.geometry,'topology_report',None)
        for component in getattr(topology,'solid_components',()):
            add(m.model_id+':solid:'+str(component.number),component.vertices,component.faces,m.transform)
        if m.fixture is None:
            raise ValueError('Missing physical fixture: '+m.model_id)
        t=np.eye(4); t[:3,3]=m.fixture.translation(m.transform)
        if not m.fixture.parts: raise ValueError('Empty fixture geometry: '+m.model_id)
        for i,part in enumerate(m.fixture.parts):
            add(m.model_id+':fixture:'+str(i),part.vertices,part.faces,t)
    if not obstacles: raise ValueError('No physical obstacles')
    return Cell(tuple(obstacles),radius)


class CellGeometry:
    """Adapter to the existing Mesh Flow _transfer(g) geometry contract."""
    def __init__(self,cell,cancel=lambda:False):
        import trimesh

        from app.meshflow.geometry import Geometry
        self.cell=cell; self.cancel=cancel; self.deadline=None; self.eps=1e-7
        self.items=[]; self.obstacle_bounds=[]; cache={}; bounds=[]
        for o in cell.obstacles:
            self.checkpoint()
            if o.geometry_key not in cache:
                cache[o.geometry_key]=Geometry(trimesh.Trimesh(vertices=o.vertices.copy(),faces=o.faces.copy(),process=False))
            g=cache[o.geometry_key]; self.eps=max(self.eps,g.eps)
            r=o.transform[:3,:3]; t=o.transform[:3,3]
            world=o.vertices@r.T+t; lo=world.min(axis=0); hi=world.max(axis=0)
            self.items.append((g,r,t,lo,hi)); bounds.append((lo,hi)); self.obstacle_bounds.append((o.name,lo,hi))
        bounds=np.asarray(bounds); self.mesh=SimpleNamespace(bounds=np.array([bounds[:,0].min(axis=0),bounds[:,1].max(axis=0)]))

    def checkpoint(self):
        if self.cancel(): raise InterruptedError('Cell transfer planning cancelled')
        if self.deadline is not None and perf_counter()>self.deadline:
            raise TimeoutError('Cell transfer search budget exceeded')

    def exterior_segment(self,a,b,n,c):
        self.checkpoint()
        a,b,n=np.asarray(a,float),np.asarray(b,float),np.asarray(n,float)
        if (not np.isfinite([a,b,n]).all() or not np.isfinite(c) or c<0 or
                np.linalg.norm(b-a)<=self.eps or np.linalg.norm(n)<=self.eps or
                min(a[2],b[2])<=self.cell.floor+c+self.eps):
            return False
        # Check both physical clearance and an outward curtain on every obstacle.
        # Directional exterior evidence is not a watertightness claim for open meshes.
        for g,r,t,lo,hi in self.items:
            self.checkpoint()
            x,y=(a-t)@r,(b-t)@r; v=n@r
            # A shared exterior support half-space proves both distance and
            # outward curtain separation from this obstacle. Otherwise use the
            # original exact predicate. No obstacle or clearance is dropped.
            if lo is not None and hi is not None:
                margin=max(c,self.eps)+4*self.eps
                if (np.any((np.minimum(a,b)>hi+margin)&(n>=0.)) or
                    np.any((np.maximum(a,b)<lo-margin)&(n<=0.))):
                    continue
            if not g.exterior_segment(x,y,v,c): return False
        return True

    def validate(self,points,cert,c):
        return (len(points)>=2 and len(cert)==len(points)-1 and
                all(self.exterior_segment(a,b,n,c) for a,b,n in zip(points[:-1],points[1:],cert)))


def endpoints(result):
    paint=[s for s in result.world if s.gun_on]
    if not paint: raise ValueError('Route has no paint endpoints')
    return paint[0].points[0],paint[0].normals[0],paint[-1].points[-1],paint[-1].normals[-1]


def plan_pair(a,b,g):
    from app.meshflow.global_route_planner import _transfer

    from .v74_exterior import prefer_exterior
    _,_,start,n=endpoints(a); end,m,_,_=endpoints(b)
    c=g.cell.radius+max(g.eps*8,1e-6)
    # Try true endpoint normals first, then bounded alternative outward directions.
    # All alternatives receive the identical full-cell exterior test.
    z=np.array([0.,0.,1.]); x=np.array([1.,0.,0.]); y=np.array([0.,1.,0.])
    directions=[(n,m),(z,m),(n,z),(z,z)]
    directions.extend((v,w) for v in (x,-x,y,-y) for w in (m,z))
    directions.extend((v,w) for v in (n,z) for w in (x,-x,y,-y))
    # Both endpoint normals can be obstructed (particularly on deep Mesh Flow
    # returns). Reuse the same exterior-box strategy with paired lateral escapes.
    original_directions={(tuple(u),tuple(v)) for u,v in directions}
    lateral=(x,-x,y,-y)
    directions.extend((u,v) for u in lateral for v in lateral)
    g.deadline=perf_counter()+30.
    reason='No certified exterior transfer in bounded search'
    best=None; reference=None; tested=0; limited=False
    # Try the unchanged full-cell box first. A tighter source/destination box
    # uses the same exterior routing algorithm; obstacle predicates still test ALL bodies.
    original_bounds=g.mesh.bounds
    pair_bounds=[(lo,hi) for name,lo,hi in getattr(g,'obstacle_bounds',())
                 if any(name==mid or name.startswith(mid+':') for mid in (a.model_id,b.model_id))]
    unique=[]; seen=set()
    for u,v in directions:
        key=(tuple(u),tuple(v))
        if key not in seen: seen.add(key); unique.append((u,v))
    candidates=[(original_bounds,u,v,False) for u,v in unique]
    if pair_bounds:
        bounds=np.asarray(pair_bounds)
        local=np.array([bounds[:,0].min(axis=0),bounds[:,1].max(axis=0)])
        if not np.array_equal(local,original_bounds):
            # Interleave tight-box alternatives so an expensive full-cell search
            # cannot consume the entire budget before trying a shorter route.
            candidates=[item for u,v in unique for item in ((original_bounds,u,v,False),(local,u,v,True))]
    # When the fixtures extend further than the parts, also try the same
    # routed planner using the two source-body envelopes. The full obstacle
    # geometry remains unchanged, so a closer envelope cannot bypass a stand.
    body_bounds=[(lo,hi) for name,lo,hi in getattr(g,'obstacle_bounds',()) if name in (a.model_id,b.model_id)]
    if len(body_bounds)==2:
        bounds=np.asarray(body_bounds)
        body_box=np.array([bounds[:,0].min(axis=0),bounds[:,1].max(axis=0)])
        if not any(np.array_equal(body_box,q[0]) for q in candidates):
            # Interleave the tighter candidate after each original/local group.
            candidates=[item for u,v in unique for item in
                        ([q for q in candidates if np.array_equal(q[1],u) and np.array_equal(q[2],v)]+[(body_box,u,v,True)])]
    # Mesh Flow alone gets an early checked upper-corridor search.
    # Adaptive and Conform keep the existing search and selection policy.
    meshflow = 'Mesh Flow' in (getattr(a,'animation_mode',''),getattr(b,'animation_mode',''))
    if meshflow:
        from .v74_exterior import meshflow_upper_search
        overall_deadline=g.deadline
        g.deadline=min(overall_deadline,perf_counter()+12.)
        try:
            pts,length,count,upper_reason,upper_limited=meshflow_upper_search(start,end,unique,g,c)
            tested+=count
            if pts is not None:
                first=next(s for s in b.world if s.gun_on); last=next(s for s in reversed(a.world) if s.gun_on)
                frames=((immutable_array(last.normals[-1]),immutable_array(last.tangents[-1])),
                        (immutable_array(first.normals[0]),immutable_array(first.tangents[0])))
                best=Transfer(a.model_id,b.model_id,pts,length,endpoint_frames=frames,candidate_count=tested,search_limited=upper_limited)
                limited=upper_limited
            reason=upper_reason
        except BaseException:
            overall_deadline=None
            raise
        finally:
            g.deadline=overall_deadline
            g.mesh.bounds=original_bounds
        # A failed preferred search must not starve the original checked search.
        g.deadline=perf_counter()+30.
    checked_paths=set()
    try:
        from .c24_support import report
        for index,(bounds,u,v,local) in enumerate(candidates):
            report("Transfer candidates",index,len(candidates))
            g.mesh.bounds=bounds
            g.checkpoint(); tested+=1
            try:
                pts,cert=_transfer(start,end,u,v,g,c)
                if not np.array_equal(pts[0],start) or not np.array_equal(pts[-1],end): continue
                if len(pts)==2 and (local or (tuple(u),tuple(v)) not in original_directions): continue
                # Identical polyline + certificate need not be validated again.
                # Include the local/full flag so original-reference accounting stays intact.
                signature=(bool(local),np.asarray(pts).tobytes(),np.asarray(cert).tobytes())
                if signature in checked_paths: continue
                checked_paths.add(signature)
                if not g.validate(pts,cert,c): continue
                length=float(np.linalg.norm(np.diff(pts,axis=0),axis=1).sum())
                if not np.isfinite(length) or length<=0: continue
                first=next(s for s in b.world if s.gun_on); last=next(s for s in reversed(a.world) if s.gun_on)
                frames=((immutable_array(last.normals[-1]),immutable_array(last.tangents[-1])),
                        (immutable_array(first.normals[0]),immutable_array(first.tangents[0])))
                candidate=Transfer(a.model_id,b.model_id,immutable_array(pts),length,endpoint_frames=frames)
                if not local and reference is None and (tuple(u),tuple(v)) in original_directions:
                    reference=candidate
                    # Preserve a direct path only when it was already the first
                    # valid original-planner result. Do not replace routed paths
                    # by newly discovered straight-line alternatives.
                    if len(pts)==2:
                        if not meshflow:
                            best=candidate; break
                        from .v74_transfer_efficiency import candidate_key
                        if best is None or candidate_key(candidate,original_bounds,c)<candidate_key(best,original_bounds,c): best=candidate
                if len(pts)>2:
                    if meshflow:
                        from .v74_transfer_efficiency import candidate_key
                        if best is None or candidate_key(candidate,original_bounds,c)<candidate_key(best,original_bounds,c): best=candidate
                    elif best is None or length < best.length_mm: best=candidate
            except ValueError as exc:
                reason=str(exc)
        # Preserve the original search, including its direct/fallback rules.
        # Only replace a successfully checked but low route. Reuse its deadline.
        g.mesh.bounds=original_bounds
        if best is not None and not meshflow:
            best, extra_tested, changed = prefer_exterior(best,start,end,unique,g,c)
            tested+=extra_tested
            if changed: reference=None
    except TimeoutError as exc:
        reason=str(exc); limited=True
    finally:
        g.mesh.bounds=original_bounds
        g.deadline=None
    # Do not publish a low route if an exterior replacement could not be checked.
    from .v74_exterior import exterior_rank
    if best is not None and exterior_rank(best.points,original_bounds,c)==2:
        if meshflow:
            # Existing candidate already passed full-cell validation. It is
            # preview-only, not a gun-body or robot clearance certification.
            from dataclasses import replace
            best=replace(best,reason='LOW TRANSFER WARNING: checked TCP route; preferred exterior corridor unavailable; gun-body clearance unverified. Geometric preview only.')
        else:
            best=None; reason='No checked upper or lateral exterior transfer available: '+reason
    if best is None: return Transfer(a.model_id,b.model_id,None,0.,reason,candidate_count=tested,search_limited=limited)
    from dataclasses import replace
    return replace(best,reference_length_mm=reference.length_mm if reference is not None else None,
                   candidate_count=tested,search_limited=limited)


def plan_transfers(cell,results,cancel=lambda:False):
    results=tuple(results)
    if len(results)<2: return ()
    g=CellGeometry(cell,cancel)
    transfers=[]
    for a,b in zip(results[:-1],results[1:]):
        g.checkpoint()
        transfers.append(plan_pair(a,b,g))
    return tuple(transfers)


def route_identity(results):
    return tuple((r.model_id,r.key,r.operation) for r in results)
