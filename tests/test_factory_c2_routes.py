from dataclasses import dataclass, replace
from types import SimpleNamespace as NS

import numpy as np
import pytest
import trimesh

from app.factory.c1_state import RouteState, StateManager, fingerprint, immutable_array
from app.factory.c2_routes import (
    REGIONS,
    Job,
    Repository,
    Result,
    Segment,
    capture,
    freeze_routes,
    world_segments,
)
from app.factory.c2_snapshots import copy_models, detached, rebind_mount


@dataclass
class Settings:
    mode: str='Adaptive'
    pitch_mm: float=100.
    standoff_mm: float=150.
    direction: str='horizontal'
    sweep: str='CW'
    paint_mounting_face: bool=False
@dataclass
class Model:
    model_id: str
    geometry: object
    settings: object
    transform: np.ndarray
    regions: set
    fixture: object=None
    source_unit: str='mm'
    surface_intent: str='AUTO'
    individual_path: bool=False
    visible: bool=True

def model(mid):
    mesh=trimesh.creation.box(extents=[300,400,500]); mesh.metadata['_smartgrid_preserve_indexed_obj']=True
    return Model(mid,NS(trimesh_mesh=mesh,up_axis=2,bbox_min=mesh.bounds[0],bbox_max=mesh.bounds[1]),Settings(),np.eye(4),set())
class Workspace:
    def __init__(self): self.models=[model('a'),model('b')]; self.layout_config={'gap':100}; self.layout_locked=True; self.revision=1
    def ordered_models(self): return tuple(self.models)
    def get(self,mid): return next(m for m in self.models if m.model_id==mid)
    def generation_eligibility(self): return True,''
@pytest.fixture
def repo():
    s=StateManager(Workspace()); assert s.sync(); return Repository(s)

def result(job):
    ids=immutable_array(np.array([0],dtype=np.int64))
    tri=job.vertices[job.faces[0]]; area=float(np.linalg.norm(np.cross(tri[1]-tri[0],tri[2]-tri[0]))/2)
    seg=Segment('TOP',immutable_array(np.array([[0.,0.,0.],[1.,0.,0.]])),immutable_array(np.tile([0.,0.,1.],(2,1))),immutable_array(np.tile([1.,0.,0.],(2,1))),True,'paint',0,0,(),job.speed)
    local=(seg,)
    return Result(job.model_id,job.key,local,world_segments(local,job.transform),ids,(),None,0.,1.,0.,job.operation,area,0.,area,None,ids,0)

def test_automatic(repo):
    t,j=repo.begin(repo.state.workspace.models,None); assert j[0].regions==REGIONS
    assert j[0].indexed and not j[0].vertices.flags.writeable
    with pytest.raises(ValueError): j[0].vertices.setflags(write=True)
    repo.finish(t,j,{}, {},True)

def test_manual(repo):
    m=repo.state.workspace.models[0]; m.regions={'FRONT','REAR'}
    t,j=repo.begin([m],None); assert j[0].regions==('FRONT','REAR')
    repo.finish(t,j,{}, {},True)

def test_bad_region(repo):
    m=repo.state.workspace.models[0]; m.regions={'BACK'}
    with pytest.raises(ValueError): repo.begin([m],None)
    assert repo.state.active is None

@pytest.mark.parametrize('pitch',[0.,-1.,float('nan')])
def test_bad_pitch(repo,pitch):
    m=repo.state.workspace.models[0]; m.settings.pitch_mm=pitch
    with pytest.raises((ValueError,KeyError)): repo.begin([m],None)
    assert repo.state.active is None

def test_snapshot_isolation(repo):
    m=repo.state.workspace.models[0]; t,j=repo.begin([m],None); old=j[0].vertices.copy(); m.geometry.trimesh_mesh.vertices[:]+=20
    assert np.array_equal(j[0].vertices,old)
    assert not repo.finish(t,j,{'a':result(j[0])},{})
    assert repo.state.route_states['a']==RouteState.STALE

def test_independence(repo):
    t,j=repo.begin(repo.state.workspace.models,None); assert repo.finish(t,j,{x.model_id:result(x) for x in j},{})
    assert repo.current('a') is not None and repo.current('b') is not None
    repo.state.workspace.models[0].settings.pitch_mm=55; repo.prune()
    assert repo.current('a') is None and repo.current('b') is not None

def test_cancel_batch(repo):
    t,j=repo.begin(repo.state.workspace.models,None); repo.state.cancel()
    assert not repo.finish(t,j,{'a':result(j[0])},{})
    assert not repo.results and set(repo.state.route_states.values())=={RouteState.CANCELLED}

def test_duplicate_result(repo):
    t,j=repo.begin(repo.state.workspace.models,None); assert repo.finish(t,j,{'a':result(j[0])},{'b':'failed'})
    assert repo.current('a') is not None and repo.state.route_states['b']==RouteState.FAILED
    assert not repo.finish(t,j,{}, {})

def test_foreign_result(repo):
    t,j=repo.begin(repo.state.workspace.models,None); assert repo.finish(t,j,{'a':result(j[1])},{})
    assert repo.current('a') is None

def test_aba(repo):
    m=repo.state.workspace.models[0]; t,j=repo.begin([m],None); m.settings.pitch_mm=80; repo.prune(); m.settings.pitch_mm=100; repo.prune()
    assert not repo.finish(t,j,{'a':result(j[0])},{})

def test_clear(repo):
    t,j=repo.begin(repo.state.workspace.models,None)
    with pytest.raises(ValueError): repo.clear()
    repo.finish(t,j,{x.model_id:result(x) for x in j},{}); repo.clear()
    assert not repo.results and set(repo.state.route_states.values())=={RouteState.EMPTY}

def test_delete(repo):
    t,j=repo.begin(repo.state.workspace.models,None); repo.finish(t,j,{x.model_id:result(x) for x in j},{})
    repo.state.workspace.models.pop(); repo.prune(); assert set(repo.results)=={'a'}

@pytest.mark.parametrize('axis',[0,1,2])
def test_transform(axis):
    from scipy.spatial.transform import Rotation
    T=np.eye(4); T[:3,:3]=Rotation.from_rotvec(np.eye(3)[axis]*.7).as_matrix(); T[:3,3]=[50,80,100]
    points=np.array([[0.,0,0],[3,4,0]]); normal=np.tile([0.,0,1],(2,1)); tangent=np.tile([.6,.8,0],(2,1))
    s=Segment('TOP',points,normal,tangent,True,'paint',0,0)
    w=world_segments((s,),T)[0]
    assert np.allclose(w.points,points@T[:3,:3].T+T[:3,3]); assert np.allclose(w.normals,normal@T[:3,:3].T)
    assert np.isclose(np.linalg.norm(w.points[1]-w.points[0]),5.)
    assert np.allclose(np.sum(w.normals*w.tangents,axis=1),0.)
    with pytest.raises(ValueError): w.points.setflags(write=True)

def route(gun=False):
    pts=np.array([[0.,0,0],[1.,0,0]])
    p=NS(id=0,points=pts,normals=np.tile([0.,0,1],(2,1)),tangent=np.tile([1.,0,0],(2,1)),region_id='TOP',process_state=None)
    q=NS(**vars(p)); q.id=1; q.points=pts+np.array([2.,0,0])
    c=NS(id=0,points=np.array([pts[-1],q.points[0]]),kind='lane_connector',process_state=NS(gun_on=gun),from_pass_id=0,to_pass_id=1)
    return NS(region_id='TOP',passes=[p,q],connections=[c])

def test_gun_state():
    segments=freeze_routes([route()],27000.); assert [s.gun_on for s in segments]==[True,False,True]; assert segments[0].speed_mmpm==27000.

def test_reject_paint_connector():
    with pytest.raises(ValueError): freeze_routes([route(True)])

def test_frame_required():
    r=route(); r.passes[0].normals=None
    with pytest.raises(ValueError): freeze_routes([r])

def test_worker_copy(repo):
    a,b=repo.state.workspace.models; b.geometry=a.geometry
    copies=copy_models([a,b]); assert copies[0].geometry is copies[1].geometry and copies[0].geometry is not a.geometry
    old=copies[0].geometry.trimesh_mesh.vertices.copy(); a.geometry.trimesh_mesh.vertices[:]+=100
    assert np.array_equal(copies[0].geometry.trimesh_mesh.vertices,old)
    assert not copies[0].transform.flags.writeable

def test_mount_rebind(repo):
    w=repo.state.workspace; copies=copy_models(w.models)
    rebound,_,_=rebind_mount(w,(copies,{},None)); assert rebound[0].geometry is w.models[0].geometry
    w.models[0].geometry.trimesh_mesh.vertices[:]+=100
    with pytest.raises(ValueError): rebind_mount(w,(copies,{},None))


@pytest.mark.parametrize('normal,tangent', [([0,0,2],[0,0,2]),([0,0,1],[0,0,1]),([0,0,1],[2,0,0]),([0,0,1],[.8,0,.6])])
def test_bad_frame(normal,tangent):
    r=route(); r.passes[0].normals=np.tile(normal,(2,1)); r.passes[0].tangent=np.tile(tangent,(2,1))
    with pytest.raises(ValueError,match='frame'): freeze_routes([r])

@pytest.mark.parametrize('field,value',[('local',()),('world',()),('paint_length',100.),('operation','wrong'),('coverage',101.),('eligible_area',0.),('contact_samples',-1)])
def test_reject_malformed_result(repo,field,value):
    t,j=repo.begin([repo.state.workspace.models[0]],None)
    bad=replace(result(j[0]),**{field:value}); repo.finish(t,j,{'a':bad},{})
    assert repo.current('a') is None and repo.state.route_states['a']==RouteState.FAILED

def test_reject_replay(repo):
    m=repo.state.workspace.models[0]; t,j=repo.begin([m],None); old=result(j[0]); repo.finish(t,j,{'a':old},{})
    t,j=repo.begin([m],None); repo.finish(t,j,{'a':old},{})
    assert repo.current('a') is None

def test_foreign_batch(repo):
    t,j=repo.begin([repo.state.workspace.models[0]],None)
    assert not repo.finish(t,tuple(list(j)),{'a':result(j[0])},{})
    assert repo.state.active is t
    assert repo.finish(t,j,{'a':result(j[0])},{})

def test_preview_discontinuity():
    from app.factory.c2_routes import missing_connections
    a=route(); b=route()
    for p in b.passes: p.points=p.points+10
    for c in b.connections: c.points=c.points+10
    with pytest.raises(ValueError,match='Disconnected'): freeze_routes([a,b])
    segments=freeze_routes([a,b],allow_discontinuities=True)
    assert len(segments)==6 and missing_connections(segments)==((1,2),)
    assert all(x.kind!='unverified_preview_bridge' for x in segments)


def test_bad_connector_endpoint():
    r=route(); r.connections[0].points+=4
    with pytest.raises(ValueError,match='endpoint'): freeze_routes([r])

def test_reject_mutable_result(repo):
    t,j=repo.begin([repo.state.workspace.models[0]],None); r=result(j[0]); r=replace(r,targets=r.targets.copy())
    repo.finish(t,j,{'a':r},{})
    assert repo.current('a') is None

def test_reject_world_mismatch(repo):
    t,j=repo.begin([repo.state.workspace.models[0]],None); r=result(j[0]); seg=replace(r.world[0],points=immutable_array(r.world[0].points+10))
    repo.finish(t,j,{'a':replace(r,world=(seg,))},{})
    assert repo.current('a') is None

def test_active_batch_cannot_change_profile(repo):
    t,j=repo.begin([repo.state.workspace.models[0]],None)
    with pytest.raises(ValueError,match='active'): repo.begin([repo.state.workspace.models[0]],None)
    assert repo.finish(t,j,{'a':result(j[0])},{})


def test_area_exclusion_accounting(repo):
    from app.factory.c2_routes import validate_result
    t,j=repo.begin([repo.state.workspace.models[0]],None); job=replace(j[0],excluded=(1,)); r=result(job)
    tri=job.vertices[job.faces[1]]; area=float(np.linalg.norm(np.cross(tri[1]-tri[0],tri[2]-tri[0]))/2)
    r=replace(r,requested_targets=immutable_array(np.array([0,1])),requested_area=r.eligible_area+area,excluded_area=area,contact_samples=10)
    assert validate_result(job,r)
    with pytest.raises(ValueError,match='Area accounting'): validate_result(job,replace(r,excluded_area=0.))


def test_c21_progressive_cancel_retains_only_published(repo):
    t,j=repo.begin(repo.state.workspace.models,None)
    first=result(j[0]); second=result(j[1])
    assert repo.publish(t,j,first)
    assert repo.current('a') is first and repo.state.active is t
    repo.state.cancel()
    assert not repo.publish(t,j,second)
    assert not repo.finish(t,j,{'a':first,'b':second},{})
    assert repo.current('a') is first and repo.state.route_states['b']==RouteState.CANCELLED


def test_c21_progressive_stale_after_mutation(repo):
    t,j=repo.begin(repo.state.workspace.models,None)
    first=result(j[0]); assert repo.publish(t,j,first)
    repo.state.workspace.models[0].settings.pitch_mm=80
    assert not repo.publish(t,j,result(j[1]))
    assert not repo.finish(t,j,{'a':first,'b':result(j[1])},{})
    assert repo.current('a') is None and repo.current('b') is None


def test_c21_batch_cache_key_and_reinstance(repo):
    from app.factory.c2_routes import local_cache_key, reinstance, validate_result
    t,j=repo.begin(repo.state.workspace.models,None)
    first,second=j
    T=np.eye(4); T[:3,3]=[100.,0.,0.]
    second=replace(second,transform=immutable_array(T))
    assert local_cache_key(first)==local_cache_key(second)
    assert local_cache_key(first)!=local_cache_key(replace(second,pitch=90.))
    assert local_cache_key(first)!=local_cache_key(replace(second,excluded=(0,)))
    assert local_cache_key(first)!=local_cache_key(replace(second,profile_key='another'))
    initial=result(first); other=reinstance(second,initial)
    assert other.local is initial.local and other.model_id==second.model_id
    assert np.allclose(other.world[0].points,initial.local[0].points+[100,0,0])
    assert validate_result(second,other)
    repo.finish(t,j,{}, {},True)


def test_c21_coverage_state_identity(repo):
    from app.factory.c2_routes import validate_result
    t,j=repo.begin([repo.state.workspace.models[0]],None)
    r=result(j[0]); states=np.zeros(len(j[0].faces),np.int8); states[0]=3
    good=replace(r,coverage=100.,covered_area=r.eligible_area,coverage_states=immutable_array(states))
    assert validate_result(j[0],good)
    states[1]=1
    with pytest.raises(ValueError,match='coverage states'):
        validate_result(j[0],replace(good,coverage_states=immutable_array(states)))
    with pytest.raises(ValueError,match='coverage states'):
        validate_result(j[0],replace(good,coverage_states=None))
    repo.finish(t,j,{}, {},True)


def test_c21_discontinuity_requires_exact_metadata(repo):
    from app.factory.c2_routes import validate_result
    t,j=repo.begin([repo.state.workspace.models[0]],None)
    job=replace(j[0],mode='Adaptive'); r=result(job)
    second=replace(r.local[0],points=immutable_array(r.local[0].points+20),segment_id=1)
    local=(r.local[0],second)
    candidate=replace(r,local=local,world=world_segments(local,job.transform),paint_length=2.,discontinuities=((0,1),))
    assert validate_result(job,candidate)
    with pytest.raises(ValueError,match='Disconnected'): validate_result(job,replace(candidate,discontinuities=()))
    repo.finish(t,j,{}, {},True)
