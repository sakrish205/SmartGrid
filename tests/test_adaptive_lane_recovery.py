"""Recovery must yield spray geometry, not just more connectors."""
import numpy as np
import pytest
import trimesh

from app.path.adaptive_refinement import (
    generate_improved_adaptive_route,
    visible_coverage_faces,
)
from app.path.face_grid_coverage import estimate_visible_adaptive_coverage


def plate(x,y0,y1,z0,z1,ny=1,nz=1):
    ys=np.linspace(y0,y1,ny+1); zs=np.linspace(z0,z1,nz+1)
    verts=[[x,y,z] for y in ys for z in zs]
    faces=[]
    for i in range(ny):
        for j in range(nz):
            a=i*(nz+1)+j; b=a+nz+1
            faces.extend([[a,b,b+1],[a,b+1,a+1]])
    return trimesh.Trimesh(vertices=verts,faces=faces,process=False)


@pytest.mark.parametrize('offset',[0,1])
def test_singleton_extends_across_many_triangles_into_real_pass(offset):
    # Original grid has only one anchor on the narrow disconnected strip. Its
    # actual usable lane crosses dozens of tiny triangles, not one triangle.
    mesh=trimesh.util.concatenate([plate(0,0,400,0,200,40,20),plate(0,72,128,210,300,56,9)])
    r,g=generate_improved_adaptive_route('FRONT',np.arange(len(mesh.faces)),mesh,2,100,
                                        direction_offset=offset,standoff_mm=20)
    strip=[p for p in r.passes if np.all(p.points[:,2]>200)]
    assert len(strip)==1
    assert np.ptp(strip[0].points[:,1])>55.9
    assert r._adaptive_recovery['recovered']==1
    assert np.allclose(strip[0].points[:,0],20)
    assert all(72-1e-7<=q<=128+1e-7 for q in strip[0].points[:,1])
    assert len(r.connections)==len(r.passes)-1
    for i,c in enumerate(r.connections):
        np.testing.assert_allclose(c.points[0],r.passes[i].points[-1])
        np.testing.assert_allclose(c.points[-1],r.passes[i+1].points[0])
        assert not c.is_air_move


@pytest.mark.parametrize('direction',['horizontal','vertical'])
def test_projected_narrow_opening_not_bridged(direction):
    # Gap is narrower than a regular pitch/8 probe interval.
    if direction=='horizontal':
        mesh=trimesh.util.concatenate([plate(0,0,41,0,100),plate(0,42,100,0,100)])
        axis=1
    else:
        mesh=trimesh.util.concatenate([plate(0,0,100,0,41),plate(0,0,100,42,100)])
        axis=2
    r,_=generate_improved_adaptive_route('FRONT',np.arange(len(mesh.faces)),mesh,2,50,direction=direction)
    assert len(r.passes)==4
    for p in r.passes:
        coords=p.points[:,axis]
        assert coords.max()<=41+1e-7 or coords.min()>=42-1e-7


def test_narrow_interval_with_no_original_anchor_is_recovered():
    mesh=trimesh.util.concatenate([plate(0,0,400,0,200),plate(0,23,27,210,300,4,3)])
    r,g=generate_improved_adaptive_route('FRONT',np.arange(len(mesh.faces)),mesh,2,100)
    assert not np.isfinite(g[2]).any()
    strip=[p for p in r.passes if np.all(p.points[:,2]>200)]
    assert len(strip)==1 and np.ptp(strip[0].points[:,1])>3.99


@pytest.mark.parametrize('direction',['horizontal','vertical'])
def test_open_shell_opposite_side_through_opening_is_excluded(direction):
    # Two outer side strips and a same-facing opposite wall visible through gap.
    mesh=trimesh.util.concatenate([plate(100,0,40,0,100),plate(100,60,100,0,100),plate(0,0,100,0,100)])
    ids=np.arange(len(mesh.faces))
    r,_=generate_improved_adaptive_route('FRONT',ids,mesh,2,25,standoff_mm=10,direction=direction)
    assert all(np.allclose(p.points[:,0],110) for p in r.passes)
    for p in r.passes:
        y=p.points[:,1]
        assert y.max()<=40+1e-7 or y.min()>=60-1e-7
    assert r._adaptive_refinement['excluded_faces']==2
    eligible=visible_coverage_faces(mesh,[('FRONT',ids)],2)
    np.testing.assert_array_equal(eligible,np.arange(4))
    report=estimate_visible_adaptive_coverage(mesh,ids,['FRONT'],2,[r],40,10)
    assert report['eligible_faces']==4
    assert report['excluded_faces']==2
    assert report['excluded_area']==pytest.approx(10000)
    assert report['selected_area']==pytest.approx(8000)
    assert np.all(report['states'][4:]==0)
    assert report['reference_percent']<report['percent']
