"""R5 dual gates: pattern continuity, actual geometry, independent coverage."""
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest
import trimesh

from app.meshflow import core_generator as mf
from app.meshflow.curve_conditioner import fit_external_linear_path
from app.meshflow.geometry import Geometry
from app.meshflow.open_decisions import LanePitchStrategy
from app.meshflow.r5_support import fit_directional_support
from app.meshflow.region_manager import build_regions
from app.path import conform_refinement as cf
from app.path.adaptive_refinement import (
    FirstSurface,
    classify_adaptive_regions,
    projected_lane_support,
)
from app.path.local_normals import build_tcp_frames
from app.path.path_model import Connection, PaintPass, PaintRoute
from app.path.r5_conform import fit_target_chords
from app.path.r5_conform_planner import NewMotionGuard
from app.path.r5_coverage import FootprintWitness, keeps_gui_samples
from app.path.r5_pattern import (
    better_route,
    choose_positions,
    placement_valid,
    route_metrics,
)


def plate(x0=0.,x1=100.,y0=0.,y1=100.,z=0.):
    return trimesh.Trimesh(vertices=[[x0,y0,z],[x1,y0,z],[x1,y1,z],[x0,y1,z]],faces=[[0,1,2],[0,2,3]],process=False)


def stroke(points,id=0,lane=50.):
    p=np.asarray(points,float);n=np.repeat([[0.,0.,1.]],len(p),axis=0)
    return PaintPass(id,'TOP','horizontal',p,True,0,lane,n,build_tcp_frames(p,n))


def route(passes,connectors=()):
    return PaintRoute('TOP',list(passes),list(connectors),'mm',50.,len(passes),0.,np.array([0.,0.,1.]))


@pytest.mark.parametrize('direction',['horizontal','vertical'])
def test_conform_exact_v6_fast_path_on_broad_panel(direction):
    mesh=trimesh.creation.box(extents=[400,300,40]).subdivide();ids=classify_adaptive_regions(mesh,2)['TOP'];loc=FirstSurface(mesh)
    args=('TOP',ids,mesh,2,50.)
    base=cf._generate_raster(*args,standoff_mm=20.,direction=direction,locator=loc)
    result=cf.generate_improved_conform_route(*args,standoff_mm=20.,direction=direction,locator=loc)
    assert len(base.passes)==len(result.passes)>0
    for a,b in zip(base.passes,result.passes):
        np.testing.assert_array_equal(a.points,b.points);np.testing.assert_array_equal(a.normals,b.normals)
    assert not result._conform_diagnostics.get('r5_verified')


@pytest.mark.parametrize('direction',['horizontal','vertical'])
def test_conform_preserves_true_opening(direction):
    mesh=trimesh.util.concatenate([plate(0,40),plate(60,100)])
    ids=classify_adaptive_regions(mesh,2)['TOP']
    r=cf.generate_improved_conform_route('TOP',ids,mesh,2,25.,standoff_mm=20.,direction=direction)
    assert r.passes
    assert all(p.points[:,0].max()<=40+1e-7 or p.points[:,0].min()>=60-1e-7 for p in r.passes)


@pytest.mark.parametrize('uniform',[False,True])
def test_adaptive_lane_family_retains_pitch_and_reduces_projected_fragmentation(uniform):
    # Narrow slots at the original two raster levels; all other levels are broad.
    strips=[plate(0,100,0,23),plate(0,30,23,27),plate(40,100,23,27),
        plate(0,100,27,73),plate(0,30,73,77),plate(40,100,73,77),plate(0,100,77,100)]
    # Make the two left/right intervals include an actual short feature.
    strips=[plate(0,10,23,27) if i==1 else plate(0,10,73,77) if i==4 else x for i,x in enumerate(strips)]
    mesh=trimesh.util.concatenate(strips);ids=np.arange(len(mesh.faces));d=np.array([1.,0.,0.]);s=np.array([0.,1.,0.]);base=np.array([25.,75.]);pitch=60.
    new=choose_positions(mesh,ids,d,s,base,pitch,uniform=uniform)
    assert placement_valid(new,0.,100.,pitch,uniform=uniform)
    assert not np.array_equal(base,new)
    uv=mesh.triangles[ids];u=uv@d;v=uv@s
    assert sum(len(projected_lane_support(u,v,x,0.,100.)) for x in new)<sum(len(projected_lane_support(u,v,x,0.,100.)) for x in base)
    np.testing.assert_array_equal(new,choose_positions(mesh,ids,d,s,base,pitch,uniform=uniform))


def test_simple_panel_does_not_shift_lanes():
    m=plate();base=np.array([25.,75.]);d=np.array([1.,0.,0.]);s=np.array([0.,1.,0.])
    np.testing.assert_array_equal(base,choose_positions(m,np.arange(2),d,s,base,60.,uniform=False))


def test_incremental_witness_keeps_unique_coverage():
    m=plate();a=stroke([[5,50,20],[95,50,20]],0);b=replace(a,id=1)
    w=FootprintWitness(m,np.arange(2),m.face_normals,100.,20.,[a,b])
    assert w.original.any() and w.replace([a],[])
    assert not w.replace([b],[])
    assert np.all(w.counts[w.original]>0)


def test_independent_gui_gate_detects_equal_percent_relocated_hit():
    a={'percent':50.,'sample_hits':np.array([[True,False]])};b={'percent':50.,'sample_hits':np.array([[False,True]])}
    assert not keeps_gui_samples(a,b)
    assert keeps_gui_samples(a,{'percent':100.,'sample_hits':np.array([[True,True]])})


def test_new_motion_guard_rejects_collision_and_preserves_old_motion_kind():
    m=plate();a=stroke([[5,50,20],[95,50,20]])
    old=route([a]);g=NewMotionGuard(old,m,10.)
    assert g.accepts(old)
    assert not g.clear(np.array([50,50,20.]),np.array([50,50,-20.]))
    assert not g.clear(np.array([10,50,5.]),np.array([90,50,5.]),connector=True)


def test_conform_decoupled_chord_removes_position_jiggle_on_plane():
    m=plate();loc=FirstSurface(m);g=Geometry(m);p=stroke([[5,50,20],[20,51,20],[35,49,20],[50,51,20],[65,49,20],[95,50,20]])
    q=fit_target_chords(p,loc,g,np.ones(2,bool),m.face_normals,np.array([1.,0.,0.]),np.array([0.,1.,0.]),np.array([0.,0.,1.]),100.,20.,15.,10.,side_axis=2,side_sign=1,half=0.)
    assert q is not p and len(q.points)==2
    np.testing.assert_array_equal(q.points,p.points[[0,-1]])
    np.testing.assert_allclose(q.normals,[[0,0,1],[0,0,1]])
    assert g.segment_clear(*q.points,10.)


def test_conform_chord_does_not_cross_hole_or_unselected_surface():
    # An original path skirts a 20x20 opening; a straight shortcut at y=50 would hit no target.
    m=trimesh.util.concatenate([plate(0,100,0,40),plate(0,40,40,60),plate(60,100,40,60),plate(0,100,60,100)])
    p=stroke([[10,50,20],[35,50,20],[38,38,20],[62,38,20],[65,50,20],[90,50,20]])
    loc=FirstSurface(m);g=Geometry(m)
    out=fit_target_chords(p,loc,g,np.ones(len(m.faces),bool),m.face_normals,np.array([1.,0.,0.]),np.array([0.,1.,0.]),np.array([0.,0.,1.]),100.,20.,15.,10.)
    for a,b in zip(out.points[:-1],out.points[1:]):
        # Samples in the open central window may not be a shortcut.
        x=a+np.linspace(0,1,101)[:,None]*(b-a)
        assert not np.any((x[:,0]>40+1e-7)&(x[:,0]<60-1e-7)&(x[:,1]>40+1e-7)&(x[:,1]<60-1e-7))
    denied=fit_target_chords(p,loc,g,np.zeros(len(m.faces),bool),m.face_normals,np.array([1.,0.,0.]),np.array([0.,1.,0.]),np.array([0.,0.,1.]),100.,20.,15.,10.)
    assert denied is p


def test_meshflow_support_has_exact_directional_envelope():
    x=np.linspace(0,100,41);h=5*np.sin(x/16)+.6*np.random.default_rng(0).normal(size=len(x));N=len(x)
    v=np.vstack([np.c_[x,np.full(N,-10.),h],np.c_[x,np.full(N,10.),h]])
    faces=[f for i in range(N-1) for f in ([i,i+1,N+i+1],[i,N+i+1,N+i])]
    mesh=trimesh.Trimesh(v,faces,process=False);g=Geometry(mesh);source=np.c_[x,np.zeros(N),h];normal=np.array([0.,0.,1.])
    old=fit_external_linear_path(source,normal,20.,2.,g);p=fit_directional_support(source,normal,20.,2.,g,old)
    np.testing.assert_array_equal(p[[0,-1]],old[[0,-1]])
    assert len(p)<=len(old)
    assert np.all(np.diff(p[:,0])>0)
    delta=np.interp(x,p[:,0],p[:,2])-20.-h
    assert delta.min()>=-g.eps and delta.max()<=2.+g.eps
    assert all(g.exterior_segment(a,b,normal,.5) for a,b in zip(p[:-1],p[1:]))


def test_meshflow_exact_v6_fast_path_and_global_certificates():
    from app.meshflow.global_route_planner import generate_global_route
    mesh=trimesh.creation.box(extents=[160,100,40]).subdivide();data=SimpleNamespace(trimesh_mesh=mesh,up_axis=2)
    a=build_regions(data,['TOP'])[0];b=build_regions(data,['TOP'])[0]
    base=mf._generate_raster(data,a,LanePitchStrategy.EXPLICIT_SETTING,30.,standoff_mm=20.)
    new=mf._generate(data,b,LanePitchStrategy.EXPLICIT_SETTING,30.,standoff_mm=20.)
    assert len(new.passes)==len(base.passes)
    for p,q in zip(base.passes,new.passes):np.testing.assert_array_equal(p.points,q.points)
    regions=build_regions(data,['TOP','FRONT']);r=generate_global_route(data,regions,LanePitchStrategy.EXPLICIT_SETTING,30.,standoff_mm=20.)
    assert {p.region_id for p in r.passes}=={'TOP','FRONT'}
    assert all(not c.process_state.gun_on and c.id in r._meshflow_connector_normals for c in r.connections)


def test_quality_gate_rejects_added_turn_and_extra_strokes():
    a=stroke([[0,50,20],[100,50,20]]);b=stroke([[0,50,20],[50,51,20],[100,50,20]])
    assert not better_route(route([a]),route([b]))
    assert not better_route(route([a]),route([a,replace(a,id=1)]))
    assert better_route(route([b]),route([a]))
