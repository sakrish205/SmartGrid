"""Real existing engines: mandatory Windows acceptance, no mocked generators."""
from dataclasses import replace
from types import SimpleNamespace as NS

import numpy as np
import pytest
import trimesh

from app.factory.c2_routes import capture, generate, validate_result
from app.factory.workspace import PaintSettings
from app.robot.robot_profile import RobotProfile


def job(mode,regions,excluded=()):
    mesh=trimesh.creation.box(extents=[300.,400.,500.]); mesh.metadata['_smartgrid_preserve_indexed_obj']=True
    m=NS(model_id='native',geometry=NS(trimesh_mesh=mesh,up_axis=2),settings=PaintSettings(mode=mode,pitch_mm=100.,standoff_mm=150.),regions=set(regions),transform=np.eye(4),fixture=NS(face_ids=excluded) if excluded else None)
    m.transform[:3,3]=[300.,500.,800.]
    return replace(capture(m,RobotProfile(name='C2 test'),'native'),operation='native-op')

@pytest.mark.parametrize('mode',['Adaptive','Conform','Mesh Flow'])
def test_native_top(mode):
    j=job(mode,['TOP']); r=generate(j)
    assert validate_result(j,r)
    assert r.paint_length>0 and r.eligible_area>0
    assert r.coverage is not None and 0<=r.coverage<=100
    assert all(s.region=='TOP' for s in r.local if s.gun_on)

@pytest.mark.parametrize('mode',['Adaptive','Conform','Mesh Flow'])
def test_native_multiple_regions(mode):
    j=job(mode,['TOP','FRONT']); r=generate(j)
    assert validate_result(j,r)
    assert {s.region for s in r.local if s.gun_on}=={'TOP','FRONT'}
    from app.factory.c2_routes import missing_connections
    assert r.discontinuities==missing_connections(r.local)
    if mode=='Mesh Flow': assert not r.discontinuities
    assert all(s.kind!='unverified_preview_bridge' for s in r.local)

def test_native_cancel_before_generation():
    with pytest.raises(InterruptedError): generate(job('Adaptive',['TOP']),lambda:True)


@pytest.mark.parametrize('excluded_top',[False,True])
def test_native_contact_ray(excluded_top):
    from app.factory.c1_state import immutable_array
    from app.factory.c2_routes import Segment, contact_check
    mesh=trimesh.creation.box(extents=[300.,400.,500.]); ids=tuple(np.flatnonzero(mesh.face_normals[:,2]>(.9))) if excluded_top else tuple(np.flatnonzero(mesh.face_normals[:,2]<(-.9)))
    j=job('Adaptive',['TOP'],ids)
    points=immutable_array(np.array([[-50.,0.,400.],[50.,0.,400.]])); n=immutable_array(np.tile([0.,0.,1.],(2,1))); t=immutable_array(np.tile([1.,0.,0.],(2,1)))
    seg=Segment('TOP',points,n,t,True,'paint',0,0,(),j.speed)
    if excluded_top:
        with pytest.raises(ValueError,match='excluded mounting face'): contact_check(mesh,(seg,),j)
    else: assert contact_check(mesh,(seg,),j)>0


@pytest.mark.parametrize('mode',['Adaptive','Conform','Mesh Flow'])
def test_c21_standard_factory_single_region_equivalence(mode):
    from app.path import generation_service as engine
    j=job(mode,['TOP']); r=generate(j)
    mesh=trimesh.Trimesh(vertices=j.vertices.copy(),faces=j.faces.copy(),process=False)
    mesh.metadata['_smartgrid_preserve_indexed_obj']=j.indexed
    data=engine.mesh_data_view(mesh,j.up); profile=NS(nozzle_radius_mm=j.nozzle_radius)
    if mode=='Adaptive':
        raw,_=engine.generate_adaptive(mesh,j.up,j.regions,j.pitch,0,0.,j.standoff,j.direction)
        routes=engine.merge_adaptive([x[0] for x in raw]); ids=engine.original_region_ids(data,j.regions)
    elif mode=='Conform':
        pairs,_=engine.region_pairs(mesh,j.up,j.regions)
        raw=engine.generate_conform(mesh,j.up,pairs,j.pitch,0,0.,j.standoff,j.direction,j.angle,profile=profile)
        merged,_=engine.merge_conform(raw); routes=[merged]; ids=engine.original_region_ids(data,j.regions)
    else:
        merged,_,ids=engine.generate_meshflow(data,j.regions,j.pitch,0.,j.standoff,profile=profile); routes=[merged]
    paint=[p for route in routes for p in route.passes]; frozen=[s for s in r.local if s.gun_on]
    assert len(paint)==len(frozen)
    for p,s in zip(paint,frozen):
        np.testing.assert_allclose(p.points,s.points,atol=1e-7,rtol=0)
        np.testing.assert_allclose(p.normals,s.normals,atol=1e-7,rtol=0)
        np.testing.assert_allclose(p.tangent,s.tangents,atol=1e-7,rtol=0)
    report=engine.estimate_route_coverage(mesh,ids,j.standoff,j.pitch,mode,j.regions,j.up,routes)
    assert r.coverage==pytest.approx(report['percent'])
    assert np.array_equal(r.coverage_states,report['states'])


def test_c21_unresolved_ray_is_diagnostic_not_contact_proof():
    from app.factory.c1_state import immutable_array
    from app.factory.c2_routes import Segment, contact_check
    mesh=trimesh.creation.box(extents=[300.,400.,500.]); j=job('Adaptive',['TOP'],(0,))
    points=immutable_array(np.array([[5000.,0.,400.],[5010.,0.,400.]]))
    n=immutable_array(np.tile([0.,0.,1.],(2,1))); t=immutable_array(np.tile([1.,0.,0.],(2,1)))
    seg=Segment('TOP',points,n,t,True,'paint',0,0,(),j.speed)
    unresolved=[0]; count=contact_check(mesh,(seg,),j,unresolved=unresolved)
    assert count==unresolved[0]>0


def test_c23_standard_width_not_legacy_footprint():
    j=job('Adaptive',['TOP']); a=generate(j); b=generate(replace(j,footprint=1.))
    assert a.coverage is not None and a.coverage==pytest.approx(b.coverage)
    assert np.array_equal(a.coverage_states,b.coverage_states)
