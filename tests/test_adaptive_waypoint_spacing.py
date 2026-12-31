"""Verify output knots, not raw geometry sampling or just marker counts."""
import numpy as np
import pytest
import trimesh

from app.path.adaptive_refinement import (
    classify_adaptive_regions,
    generate_improved_adaptive_route,
    resample_adaptive_pass,
)


@pytest.mark.parametrize('spacing',[25,50,100,200])
@pytest.mark.parametrize('reverse',[False,True])
def test_dense_flat_probes_are_not_robot_knots(spacing,reverse):
    u=np.linspace(0,1000,4001)
    raw=np.column_stack([u,np.zeros_like(u),np.full_like(u,200)])
    if reverse: raw=raw[::-1]
    out=resample_adaptive_pass(raw,spacing,np.array([0,0,1]),np.array([1,0,0]),200)
    assert len(out)==int(np.ceil(1000/spacing))+1
    np.testing.assert_allclose(out[[0,-1]],raw[[0,-1]])
    np.testing.assert_allclose(np.linalg.norm(np.diff(out,axis=0),axis=1),spacing)


def test_dense_curved_probes_resampled_with_sampled_depth_bound():
    u=np.linspace(0,1000,4001)
    z=200+20*np.sin(u/140)
    raw=np.column_stack([u,np.zeros_like(u),z])
    out=resample_adaptive_pass(raw,50,np.array([0,0,1]),np.array([1,0,0]),200)
    assert len(out)<100
    assert np.max(np.linalg.norm(np.diff(out,axis=0),axis=1))<=50+1e-8
    assert np.max(np.abs(np.interp(u,out[:,0],out[:,2])-z))<=0.5+1e-8
    np.testing.assert_allclose(out[[0,-1]],raw[[0,-1]])


def test_sharp_bend_and_short_interval_endpoints_retained():
    raw=np.array([[0.,0,10],[12.,0,30],[24.,0,10]])
    out=resample_adaptive_pass(raw,100,np.array([0,0,1]),np.array([1,0,0]),10)
    np.testing.assert_allclose(out,raw)


@pytest.mark.parametrize('pitch',[50,100,200])
@pytest.mark.parametrize('direction',['horizontal','vertical'])
def test_pitch_independent_final_flat_waypoints(pitch,direction):
    mesh=trimesh.creation.box(extents=[400,400,400])
    ids=classify_adaptive_regions(mesh,2)['FRONT']
    r,g=generate_improved_adaptive_route('FRONT',ids,mesh,2,pitch,waypoint_spacing_mm=50,standoff_mm=20,direction=direction)
    assert all(len(p.points)==9 for p in r.passes)
    assert all(np.max(np.linalg.norm(np.diff(p.points,axis=0),axis=1))<=50+1e-8 for p in r.passes)
    assert len(r.connections)==len(r.passes)-1


def test_actual_cylinder_route_respects_interval_and_keeps_regions():
    mesh=trimesh.creation.cylinder(radius=500,height=600,sections=256)
    ids=classify_adaptive_regions(mesh,2)['FRONT']
    r1,g1=generate_improved_adaptive_route('FRONT',ids,mesh,2,100,waypoint_spacing_mm=25,standoff_mm=100)
    r2,g2=generate_improved_adaptive_route('FRONT',ids,mesh,2,100,waypoint_spacing_mm=100,standoff_mm=100)
    np.testing.assert_allclose(g1,g2,equal_nan=True)
    assert len(r1.passes)==len(r2.passes)
    assert sum(len(p.points) for p in r2.passes)<sum(len(p.points) for p in r1.passes)
    for a,b in zip(r1.passes,r2.passes):
        np.testing.assert_allclose(a.points[[0,-1]],b.points[[0,-1]])
        assert np.max(np.linalg.norm(np.diff(b.points,axis=0),axis=1))<=100+1e-8
