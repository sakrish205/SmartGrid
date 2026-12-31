"""Independent geometric preview routes; no execution or export authority."""
from dataclasses import dataclass, replace
from time import perf_counter
from types import SimpleNamespace

import numpy as np

from .c1_state import RouteState, fingerprint, immutable_array

REGIONS = ('TOP','BOTTOM','FRONT','REAR','LEFT','RIGHT')

@dataclass(frozen=True)
class Job:
    model_id: str
    vertices: np.ndarray
    faces: np.ndarray
    transform: np.ndarray
    up: int
    mode: str
    regions: tuple
    pitch: float
    standoff: float
    direction: str
    sweep: str
    excluded: tuple
    speed: float
    angle: float
    nozzle_radius: float | None
    footprint: float | None
    indexed: bool
    key: str
    operation: str = ""
    automatic: bool = False
    profile_key: str = ""
    source_unit: str | None = None

@dataclass(frozen=True)
class Segment:
    region: str
    points: np.ndarray
    normals: np.ndarray | None
    tangents: np.ndarray | None
    gun_on: bool
    kind: str
    route_index: int
    segment_id: int
    endpoints: tuple = ()
    speed_mmpm: float = 0.

@dataclass(frozen=True)
class Result:
    model_id: str
    key: str
    local: tuple
    world: tuple
    targets: np.ndarray
    diagnostics: tuple
    coverage: float | None
    seconds: float
    paint_length: float
    transit_length: float
    operation: str = ""
    requested_area: float = 0.
    excluded_area: float = 0.
    eligible_area: float = 0.
    covered_area: float | None = None
    requested_targets: np.ndarray | None = None
    contact_samples: int = 0
    coverage_states: np.ndarray | None = None
    discontinuities: tuple = ()
    contact_unresolved: int = 0
    animation_local: tuple = ()
    animation_world: tuple = ()
    animation_warnings: tuple = ()
    animation_mode: str = ""


def capture(model, profile, key):
    s=model.settings; mesh=model.geometry.trimesh_mesh
    names=tuple(r for r in REGIONS if not model.regions or r in model.regions)
    if set(model.regions)-set(REGIONS) or not names: raise ValueError('Invalid region selection')
    if s.mode not in ('Adaptive','Conform','Mesh Flow'): raise ValueError('Invalid mode')
    if s.direction not in ('horizontal','vertical','both') or s.sweep not in ('CW','CCW'): raise ValueError('Invalid direction')
    if s.mode!='Mesh Flow' and s.direction=='both': raise ValueError('Select horizontal or vertical in Paint Regions / Direction; Standard does not support both for this mode.')
    pitch,h=float(s.pitch_mm),float(s.standoff_mm)
    if not np.isfinite([pitch,h]).all() or pitch<=0 or h<0: raise ValueError('Invalid pitch/standoff')
    if s.mode=='Mesh Flow' and h<=0: raise ValueError('Mesh Flow requires positive standoff')
    from app.spray_speed import DEFAULT_SPRAY_SPEED_MMPM

    from .workspace import rigid_matrix
    speed=float(profile.tcp_spray_speed_mmps*60 if profile else DEFAULT_SPRAY_SPEED_MMPM)
    angle=float(profile.max_orientation_change_deg if profile else 15.)
    if not np.isfinite([speed,angle]).all() or speed<=0 or not 0<angle<=180: raise ValueError('Invalid process profile')
    radius=None if profile is None else float(profile.nozzle_radius_mm)
    if radius is not None and (not np.isfinite(radius) or radius<0): raise ValueError('Invalid nozzle radius')
    # Standard's geometric coverage convention: pitch is the estimator width.
    # Retain the legacy Job field for compatibility; do not recalculate a cone.
    footprint=pitch
    excluded=tuple(sorted(set(map(int,model.fixture.face_ids)))) if model.fixture is not None and not s.paint_mounting_face else ()
    if any(i<0 or i>=len(mesh.faces) for i in excluded): raise ValueError('Invalid mounting face IDs')
    return Job(model.model_id,immutable_array(mesh.vertices),immutable_array(mesh.faces),immutable_array(rigid_matrix(model.transform)),int(model.geometry.up_axis),s.mode,names,pitch,h,s.direction,s.sweep,excluded,speed,angle,radius,footprint,bool(mesh.metadata.get('_smartgrid_preserve_indexed_obj',False)),key,automatic=not bool(model.regions),profile_key=fingerprint(profile),source_unit=getattr(model,'source_unit',None))


def _array(x, shape=None):
    a=np.asarray(x,float)
    if shape is not None and a.shape!=shape: raise ValueError('Invalid frame shape')
    if a.ndim!=2 or a.shape[1]!=3 or len(a)<2: raise ValueError('Invalid segment')
    return immutable_array(a)


def validate_frames(n,t):
    if not (np.isfinite(n).all() and np.isfinite(t).all()): raise ValueError('Nonfinite frame')
    if not (np.allclose(np.linalg.norm(n,axis=1),1,atol=1e-6,rtol=0) and np.allclose(np.linalg.norm(t,axis=1),1,atol=1e-6,rtol=0) and np.allclose(np.sum(n*t,axis=1),0,atol=1e-6,rtol=0)):
        raise ValueError('Non-orthonormal paint frame')
    frame=np.stack((t,np.cross(n,t),n),axis=-1)
    if not np.allclose(np.linalg.det(frame),1,atol=3e-6,rtol=0): raise ValueError('Improper paint frame')


def length(points):
    return float(np.linalg.norm(np.diff(points,axis=0),axis=1).sum())


def freeze_routes(routes,speed=0., *, allow_discontinuities=False):
    out=[]; previous=None; connector_id=0; pass_id=0
    for r in routes:
        passes=list(r.passes); ids=[p.id for p in passes]
        if len(set(ids))!=len(ids): raise ValueError('Duplicate pass ID')
        if not passes: raise ValueError('Empty regional route')
        links={}; link_ids=set()
        for c in r.connections:
            pair=(c.from_pass_id,c.to_pass_id); kind=getattr(c.kind,'value',str(c.kind))
            if c.id in link_ids or pair in links: raise ValueError('Duplicate connector')
            if kind not in ('lane_connector','region_transit','approach','retract') or (c.process_state is not None and c.process_state.gun_on): raise ValueError('Invalid or painting connector')
            link_ids.add(c.id); links[pair]=(c,kind)
        if set(links)-set(zip(ids[:-1],ids[1:])): raise ValueError('Connector references nonadjacent passes')
        for i,p in enumerate(passes):
            pts=_array(p.points); n=_array(p.normals,pts.shape) if p.normals is not None else None; t=_array(p.tangent,pts.shape) if p.tangent is not None else None
            if n is None or t is None: raise ValueError('Missing paint frame')
            validate_frames(n,t)
            if length(pts)<=1e-9: raise ValueError('Zero-length paint pass')
            state=getattr(p,'process_state',None)
            if state is not None and not state.gun_on: raise ValueError('Unexpected gun-off paint pass')
            current=Segment(p.region_id,pts,n,t,True,'paint',0,pass_id,(),speed)
            if previous is not None:
                link=links.get((ids[i-1],p.id)) if i else None
                if link:
                    c,kind=link; cp=_array(c.points)
                    if not (np.allclose(cp[0],previous.points[-1],atol=1e-6,rtol=0) and np.allclose(cp[-1],pts[0],atol=1e-6,rtol=0)): raise ValueError('Connector endpoint mismatch')
                elif not np.allclose(previous.points[-1],pts[0],atol=1e-6,rtol=0):
                    if not allow_discontinuities: raise ValueError('Disconnected route')
                    cp=None
                else: cp=None
                if cp is not None:
                    out.append(Segment(p.region_id,cp,None,None,False,kind,0,connector_id,(previous.segment_id,pass_id),speed)); connector_id+=1
            out.append(current); previous=current; pass_id+=1
    if not out: raise ValueError('No paint passes')
    return tuple(out)


def contact_check(mesh,local,job,cancel=lambda:False, *, unresolved=None):
    """Sample actual TCP-to-surface rays, not just requested masks. Not a continuous clearance proof."""
    if not job.excluded: return 0
    from app.path.adaptive_refinement import FirstSurface
    locator=FirstSurface(mesh); excluded=set(job.excluded); count=0
    step=max(.5,min(5.,job.pitch/10.))
    for seg in local:
        if not seg.gun_on: continue
        for a,b,n0,n1 in zip(seg.points[:-1],seg.points[1:],seg.normals[:-1],seg.normals[1:]):
            count_step=max(1,int(np.ceil(np.linalg.norm(b-a)/step)))
            for f in np.linspace(0.,1.,count_step+1):
                if cancel(): raise InterruptedError('Cancelled')
                count+=1
                if count%256==0:
                    from .c24_support import report
                    report(f"Contact sampling ({count} rays)")
                if count>2_000_000: raise ValueError('Contact sampling budget exceeded')
                q=a+f*(b-a); n=n0+f*(n1-n0); norm=np.linalg.norm(n)
                if norm<1e-9: raise ValueError('Ambiguous interpolated normal')
                n=n/norm
                # First hit on a finite ray starting at TCP (tiny outward offset for zero standoff).
                core=locator.core; t=core.mutable(0.); sub=core.mutable(0); cid=core.mutable(-1); x=[0.,0.,0.]; pc=[0.,0.,0.]
                end=q-n*(job.standoff+max(5.,job.standoff*.2))
                ok=locator.loc.IntersectWithLine(q+n*1e-6,end,1e-8,t,x,pc,sub,cid,locator.cell)
                if not ok:
                    if unresolved is None: raise ValueError('Contact target ray unresolved')
                    unresolved[0]+=1
                    continue
                if int(cid) in excluded: raise ValueError('Sampled paint ray hits excluded mounting face')
    return count


def world_segments(segments,T):
    from dataclasses import replace

    from .workspace import rigid_matrix
    T=rigid_matrix(T)
    R,t=T[:3,:3],T[:3,3]
    return tuple(replace(s,points=immutable_array(s.points@R.T+t),normals=None if s.normals is None else immutable_array(s.normals@R.T),tangents=None if s.tangents is None else immutable_array(s.tangents@R.T)) for s in segments)


def missing_connections(segments):
    """Discontinuity metadata only: never manufacture points or a transfer."""
    previous=None; linked=False; gaps=[]
    for seg in segments:
        if seg.gun_on:
            if previous is not None and not linked and not np.allclose(
                    previous.points[-1],seg.points[0],atol=1e-6,rtol=0):
                gaps.append((previous.segment_id,seg.segment_id))
            previous=seg; linked=False
        else:
            linked=True
    return tuple(gaps)


def local_cache_key(job):
    # Cache only within one worker batch; the running algorithm version is fixed.
    # Geometry was normalized to mm before capture; indexed identity is included.
    return fingerprint((job.vertices,job.faces,job.indexed,job.source_unit,job.up,job.mode,
        tuple(sorted(job.regions)),job.automatic,job.pitch,job.standoff,job.direction,
        job.sweep,job.excluded,job.speed,job.angle,job.nozzle_radius,job.profile_key))


def reinstance(job,result):
    return replace(result,model_id=job.model_id,key=job.key,operation=job.operation,
        world=world_segments(result.local,job.transform),animation_world=world_segments(result.animation_local,job.transform),seconds=0.,
        diagnostics=(*result.diagnostics,"Identical local inputs: reused this batch's cached generation."))


def generate(job,cancel=lambda:False):
    import trimesh

    from app.path import generation_service as engine
    from app.path.adaptive_refinement import classify_adaptive_regions

    from .c24_support import report as progress_report
    progress_report("Preparing geometry")
    start=perf_counter()
    notes=['Geometric preview only; fixture, cell, robot and deposition not verified.']
    engine.check_cancel(cancel)
    mesh=trimesh.Trimesh(vertices=job.vertices.copy(),faces=job.faces.copy(),process=False)
    if not np.array_equal(mesh.faces,job.faces) or not np.array_equal(mesh.vertices,job.vertices):
        raise ValueError('Indexed geometry changed')
    mesh.metadata['_smartgrid_preserve_indexed_obj']=job.indexed
    data=engine.mesh_data_view(mesh,job.up)
    names=tuple(sorted(job.regions)); profile=None if job.nozzle_radius is None else SimpleNamespace(nozzle_radius_mm=job.nozzle_radius)
    allow_empty=job.automatic or bool(job.excluded)
    progress_report("Classifying regions")
    if job.mode=='Mesh Flow':
        route,dropped,requested=engine.generate_meshflow(data,names,job.pitch,0.,job.standoff,
            excluded=job.excluded,profile=profile,cancel=cancel)
        routes=[route]; target=np.asarray(route._meshflow_selected_faces,dtype=np.int64)
        original=requested
        notes.append('Mesh Flow uses existing automatic direction and sweep.')
    else:
        if job.direction not in ('horizontal','vertical'): raise ValueError('Select horizontal or vertical.')
        original=engine.original_region_ids(data,names)
        classified=classify_adaptive_regions(mesh,job.up)
        requested=engine.union_ids([original]+[classified[name] for name in names])
        target=np.setdiff1d(requested,job.excluded)
        if job.mode=='Adaptive':
            results,dropped=engine.generate_adaptive(mesh,job.up,names,job.pitch,int(job.sweep=='CCW'),
                0.,job.standoff,job.direction,excluded=job.excluded,allow_empty=allow_empty,cancel=cancel)
            routes=engine.merge_adaptive([r for r,_,_ in results])
        elif job.mode=='Conform':
            pairs,dropped=engine.region_pairs(mesh,job.up,names,job.excluded,allow_empty=allow_empty)
            regional=engine.generate_conform(mesh,job.up,pairs,job.pitch,int(job.sweep=='CCW'),0.,
                job.standoff,job.direction,job.angle,profile=profile,cancel=cancel,excluded=job.excluded)
            route,summary=engine.merge_conform(regional); routes=[route]
            dropped.extend(summary['empty_regions'])
            if summary['review_required']: notes.append('Conform coverage limitations: '+str(summary))
        else:
            raise ValueError('Unsupported mode: '+job.mode)
    notes.extend('No eligible passes: '+n for n in sorted(set(dropped)))
    engine.check_cancel(cancel)
    if not routes or not any(r.passes for r in routes): raise ValueError('No eligible routes')
    if job.excluded: notes.append('Mounting face IDs excluded from target masks; actual contact avoidance is not certified.')
    # The same unmodified paint routes feed the Standard estimator. Filtering a
    # connector cannot change paint coverage. Source mesh remains whole.
    states=None; coverage=None; covered_area=None
    from app.path.surface_domains import accepted_pairs
    requested=engine.union_ids([requested]+[ids for _,ids in accepted_pairs(routes)])
    requested=requested[mesh.area_faces[requested]>1e-12]
    progress_report("Coverage estimation")
    try:
        report=engine.estimate_route_coverage(mesh,original,job.standoff,job.pitch,job.mode,names,job.up,routes,excluded=job.excluded)
        raw=np.asarray(report['states'],dtype=np.int8)
        if raw.shape!=(len(mesh.faces),) or np.any((raw<0)|(raw>3)):
            raise ValueError('Invalid coverage face states')
        eligible=np.flatnonzero(raw)
        if np.intersect1d(eligible,job.excluded).size or not np.isin(eligible,requested).all():
            raise ValueError('Coverage states outside requested non-mounting targets')
        area=float(mesh.area_faces[eligible].sum())
        if not np.isclose(area,float(report['selected_area']),rtol=1e-8,atol=1e-6):
            raise ValueError('Coverage denominator mismatch')
        percent=float(report['percent'])
        if not np.isfinite(percent) or not 0<=percent<=100: raise ValueError('Invalid coverage percentage')
        target=eligible; states=immutable_array(raw)
        if area>0: coverage=percent; covered_area=area*coverage/100.
        notes.append('Coverage uses Standard geometric estimator and pitch-width convention; not calibrated deposition.')
        if coverage is None: notes.append('Coverage unavailable: no eligible visible area.')
    except Exception as exc:
        notes.append(f'Coverage unavailable: {type(exc).__name__}: {exc}. Area before visibility filtering is candidate area only.')
    engine.check_cancel(cancel)
    target=engine.union_ids([target]); target=target[mesh.area_faces[target]>1e-12]
    if not np.isin(target,requested).all() or np.intersect1d(target,job.excluded).size:
        raise ValueError('Invalid generation target scope')
    progress_report("Local connector checks")
    animation_local=freeze_routes(routes,job.speed,allow_discontinuities=True)
    routes,connection_notes=engine.checked_preview_routes(routes,mesh,job.mode,job.standoff,job.nozzle_radius)
    notes.extend(connection_notes); engine.check_cancel(cancel)
    local=freeze_routes(routes,job.speed,allow_discontinuities=job.mode!='Mesh Flow')
    gaps=missing_connections(local)
    if gaps: notes.append(f'{len(gaps)} discontinuities; no transfer has been invented.')
    unresolved=[0]
    progress_report("Contact sampling")
    contact_samples=contact_check(mesh,local,job,cancel,unresolved=unresolved)
    if contact_samples:
        notes.append(f'Contact rays: {contact_samples-unresolved[0]} resolved; {unresolved[0]} unresolved. Actual contact/footprint clearance is unverified.')
    if unresolved[0]: notes.append('Unresolved target rays do not reject this geometric preview; no execution clearance is implied.')
    world=world_segments(local,job.transform)
    requested_area=float(mesh.area_faces[requested].sum())
    eligible_area=float(mesh.area_faces[target].sum())
    excluded_area=float(mesh.area_faces[np.setdiff1d(requested,target)].sum())
    engine.check_cancel(cancel)
    return Result(job.model_id,job.key,local,world,immutable_array(target),tuple(notes),coverage,
        perf_counter()-start,sum(length(x.points) for x in local if x.gun_on),
        sum(length(x.points) for x in local if not x.gun_on),job.operation,requested_area,
        excluded_area,eligible_area,covered_area,immutable_array(requested),contact_samples,
        states,gaps,unresolved[0],animation_local,world_segments(animation_local,job.transform),
        tuple("COLLISION / NEAR-MISS WARNING — visualization only: "+n if "after source-mesh clearance check" in n else "ANIMATION ONLY — "+n for n in connection_notes),job.mode)


def validate_result(job,r):
    if not isinstance(r,Result) or (r.model_id,r.key,r.operation)!=(job.model_id,job.key,job.operation): raise ValueError('Result identity mismatch')
    if not isinstance(r.local,tuple) or not isinstance(r.world,tuple) or not r.local or len(r.local)!=len(r.world): raise ValueError('Empty or incomplete result')
    if not isinstance(r.diagnostics,tuple) or not all(isinstance(x,str) for x in r.diagnostics): raise ValueError('Invalid diagnostics')
    def frozen(a):
        if not isinstance(a,np.ndarray) or a.flags.writeable: raise ValueError('Mutable result array')
        try: a.setflags(write=True)
        except ValueError: return
        a.setflags(write=False); raise ValueError('Result array can be made writable')
    for ids in (r.targets,r.requested_targets):
        frozen(ids)
        if ids.ndim!=1 or ids.dtype.kind not in 'iu' or (len(ids) and (ids.min()<0 or ids.max()>=len(job.faces))) or not np.array_equal(ids,np.unique(ids)): raise ValueError('Invalid target IDs')
    if not len(r.requested_targets): raise ValueError('Empty requested scope')
    if np.intersect1d(r.targets,job.excluded).size or not np.isin(r.targets,r.requested_targets).all(): raise ValueError('Invalid target scope')
    expected=np.setdiff1d(r.requested_targets,job.excluded)
    if not np.isin(r.targets,expected).all(): raise ValueError('Target accounting mismatch')
    tri=job.vertices[job.faces]; areas=.5*np.linalg.norm(np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]),axis=1)
    ar=float(areas[r.requested_targets].sum()); ex=float(areas[np.setdiff1d(r.requested_targets,r.targets)].sum()); el=float(areas[r.targets].sum())
    if ar<=0 or el<0 or not np.allclose([r.requested_area,r.excluded_area,r.eligible_area],[ar,ex,el],rtol=1e-8,atol=1e-6): raise ValueError('Area accounting mismatch')
    if not np.isfinite([r.seconds,r.paint_length,r.transit_length]).all() or min(r.seconds,r.paint_length,r.transit_length)<0: raise ValueError('Invalid statistics')
    if (r.coverage is None)!=(r.covered_area is None): raise ValueError('Incomplete coverage')
    if r.coverage is not None and (not np.isfinite(r.coverage) or not 0<=r.coverage<=100 or not np.isclose(r.covered_area,el*r.coverage/100,rtol=1e-8,atol=1e-6)): raise ValueError('Invalid coverage')
    if type(r.contact_samples) is not int or r.contact_samples<0 or (job.excluded and r.contact_samples==0): raise ValueError('Missing contact sampling evidence')
    if type(r.contact_unresolved) is not int or not 0<=r.contact_unresolved<=r.contact_samples: raise ValueError('Invalid unresolved contact count')
    if r.coverage_states is not None:
        frozen(r.coverage_states)
        if r.coverage_states.dtype.kind not in 'iu' or r.coverage_states.shape!=(len(job.faces),) or np.any((r.coverage_states<0)|(r.coverage_states>3)) or not np.array_equal(np.flatnonzero(r.coverage_states),r.targets): raise ValueError('Invalid coverage states')
    elif r.coverage is not None: raise ValueError('Missing coverage states')
    if r.coverage is not None and el<=0: raise ValueError('Coverage without eligible area')
    if r.animation_local or r.animation_world:
        if len(r.animation_local)!=len(r.animation_world): raise ValueError('Animation segment count mismatch')
        for a,b,w in zip(r.animation_local,r.animation_world,world_segments(r.animation_local,job.transform)):
            for seg in (a,b):
                frozen(seg.points)
                if not np.isfinite(seg.points).all(): raise ValueError('Nonfinite animation segment')
                if seg.gun_on:
                    frozen(seg.normals); frozen(seg.tangents); validate_frames(seg.normals,seg.tangents)
            if not np.allclose(b.points,w.points,rtol=0,atol=1e-7): raise ValueError('Animation transform mismatch')
        paint=tuple(x for x in r.animation_local if x.gun_on)
        checked=tuple(x for x in r.local if x.gun_on)
        if len(paint)!=len(checked) or any(not np.array_equal(a.points,b.points) for a,b in zip(paint,checked)): raise ValueError('Animation paint mismatch')
    transformed=world_segments(r.local,job.transform)
    paint=[]; links=[]; last=None; pending=None
    for a,b,w in zip(r.local,r.world,transformed):
        if not isinstance(a,Segment) or not isinstance(b,Segment): raise ValueError('Invalid segment type')
        for seg in (a,b):
            frozen(seg.points); _array(seg.points)
            if seg.gun_on:
                frozen(seg.normals); frozen(seg.tangents); _array(seg.normals,seg.points.shape); _array(seg.tangents,seg.points.shape); validate_frames(seg.normals,seg.tangents)
            elif seg.normals is not None or seg.tangents is not None: raise ValueError('Unexpected transit frames')
        if (a.region,a.gun_on,a.kind,a.route_index,a.segment_id,a.endpoints,a.speed_mmpm)!=(b.region,b.gun_on,b.kind,b.route_index,b.segment_id,b.endpoints,b.speed_mmpm): raise ValueError('World metadata mismatch')
        for field in ('points','normals','tangents'):
            x,y=getattr(b,field),getattr(w,field)
            if (x is None)!=(y is None) or (x is not None and not np.allclose(x,y,rtol=0,atol=1e-7)): raise ValueError('World transform mismatch')
        if a.speed_mmpm!=job.speed or a.route_index!=0 or a.region not in job.regions: raise ValueError('Segment settings mismatch')
        if a.gun_on:
            if a.kind!='paint' or a.segment_id!=len(paint) or a.endpoints or length(a.points)<=1e-9: raise ValueError('Invalid paint segment')
            if last is not None:
                if pending is None:
                    if not np.allclose(last.points[-1],a.points[0],atol=1e-6,rtol=0) and (last.segment_id,a.segment_id) not in r.discontinuities: raise ValueError('Disconnected result without explicit discontinuity')
                elif pending.endpoints!=(last.segment_id,a.segment_id) or not np.allclose(pending.points[-1],a.points[0],atol=1e-6,rtol=0): raise ValueError('Transit endpoint mismatch')
            paint.append(a); last=a; pending=None
        else:
            if last is None or pending is not None or a.segment_id!=len(links) or a.kind not in ('lane_connector','region_transit','approach','retract'): raise ValueError('Invalid transit sequence')
            if not np.allclose(a.points[0],last.points[-1],atol=1e-6,rtol=0): raise ValueError('Transit start mismatch')
            links.append(a); pending=a
    if not paint or pending is not None: raise ValueError('Incomplete sequence')
    if not isinstance(r.discontinuities,tuple) or r.discontinuities!=missing_connections(r.local) or (job.mode=='Mesh Flow' and r.discontinuities): raise ValueError('Invalid discontinuity metadata')
    if not np.allclose([r.paint_length,r.transit_length],[sum(length(x.points) for x in paint),sum(length(x.points) for x in links)],rtol=1e-9,atol=1e-6): raise ValueError('Length mismatch')
    return True


class Repository:
    """GUI-owned per-model results. C1 ticket is the operation authority."""
    def __init__(self,state): self.state=state; self.results={}; self.errors={}; self._batch=None; self._published=set()
    def key(self,mid):
        s=self.state
        return fingerprint((s.physical[mid],s.paths[mid],s.profile,s.model_revisions[mid]))
    def current(self,mid):
        s=self.state; r=self.results.get(mid)
        if r is None or mid not in s.paths or s.route_states.get(mid)!=RouteState.READY: return None
        return r if r.key==self.key(mid) else None
    def prune(self):
        self.state.sync()
        for mid in tuple(self.results):
            if mid not in self.state.paths: self.results.pop(mid); self.errors.pop(mid,None)
    def clear(self):
        if self.state.active is not None: raise ValueError('Operation active')
        self.results.clear(); self.errors.clear()
        from .c1_state import TrajectoryState
        if self.state.trajectory!=TrajectoryState.EMPTY: self.state.trajectory=TrajectoryState.STALE
        for mid in self.state.route_states: self.state.route_states[mid]=RouteState.EMPTY
    def begin(self,models,profile):
        s=self.state
        if s.active is not None: raise ValueError('Operation already active')
        s.set_profile(profile)
        if not s.sync(): raise ValueError(s.error)
        if not models: raise ValueError('Select workpieces')
        allowed,reason=s.workspace.generation_eligibility()
        if not allowed: raise ValueError(reason)
        jobs=tuple(capture(m,profile,self.key(m.model_id)) for m in models)
        if len({j.model_id for j in jobs})!=len(jobs): raise ValueError('Duplicate workpiece job')
        ticket=s.begin('c2_batch')
        jobs=tuple(replace(j,operation=ticket.operation) for j in jobs); self._batch=jobs; self._published=set()
        for job in jobs: s.route_states[job.model_id]=RouteState.GENERATING; self.errors.pop(job.model_id,None)
        return ticket,jobs
    def _ticket_current(self,ticket):
        s=self.state
        try:
            return (ticket is not None and ticket is s.active and ticket.kind=='c2_batch' and
                    s.signature()==ticket.signature and s.revision==ticket.revision)
        except (ValueError,TypeError):
            return False

    def publish(self,ticket,jobs,result,closing=False):
        s=self.state
        if jobs is not self._batch or not self._ticket_current(ticket) or s.cancelled or closing:
            return False
        if not isinstance(result,Result): return False
        job=next((j for j in jobs if j.model_id==result.model_id),None)
        if job is None or job.model_id in self._published or job.key!=self.key(job.model_id): return False
        try:
            validate_result(job,result)
        except (ValueError,TypeError,AttributeError,IndexError) as exc:
            self.errors[job.model_id]=str(exc)
            return False
        self.results[job.model_id]=result
        s.route_states[job.model_id]=RouteState.READY
        self._published.add(job.model_id)
        return True

    def finish(self,ticket,jobs,results,errors,cancelled=False,closing=False):
        s=self.state
        if ticket is not s.active or ticket.kind!='c2_batch' or jobs is not self._batch: return False
        cancelled=cancelled or s.cancelled or closing
        matches=self._ticket_current(ticket)
        if matches and not cancelled:
            # Defensive fallback if a completed signal has not yet been delivered.
            for job in jobs:
                result=results.get(job.model_id)
                if isinstance(result,Result) and result.model_id==job.model_id:
                    self.publish(ticket,jobs,result)
        current=s.finish(ticket,closing,cancelled); self._batch=None
        from .c1_state import TrajectoryState
        if s.trajectory!=TrajectoryState.EMPTY: s.trajectory=TrajectoryState.STALE
        for job in jobs:
            mid=job.model_id
            if mid not in s.paths: continue
            if matches and not closing and job.key==self.key(mid) and mid in self._published:
                status=RouteState.READY
            elif not matches or job.key!=self.key(mid): status=RouteState.STALE
            elif cancelled: status=RouteState.CANCELLED
            else:
                status=RouteState.FAILED; self.errors.setdefault(mid,errors.get(mid,'No accepted result'))
            if status!=RouteState.READY: self.results.pop(mid,None)
            s.route_states[mid]=status
        self._published=set()
        return current
