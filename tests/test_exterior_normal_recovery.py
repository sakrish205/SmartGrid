"""Regression for reversed, visible open-shell panels; no model-specific rules."""
import numpy as np
import pytest
import trimesh

from app.path.adaptive_refinement import (
    classify_adaptive_regions,
    exterior_normals,
    generate_improved_adaptive_route,
)
from app.path.conform_refinement import generate_improved_conform_route
from app.path.face_grid_coverage import estimate_visible_adaptive_coverage


def plate(x, y0, y1, reverse=False):
    faces=np.array([[0,1,2],[0,2,3]])
    if reverse: faces=faces[:,::-1]
    return trimesh.Trimesh(vertices=[[x,y0,0],[x,y1,0],[x,y1,100],[x,y0,100]], faces=faces, process=False)


@pytest.mark.parametrize('mode',['adaptive','conform'])
@pytest.mark.parametrize('direction',['horizontal','vertical'])
def test_reversed_exterior_panel_recovers_without_bridging_opening(mode,direction):
    m=trimesh.util.concatenate([plate(100,0,40,True),plate(100,60,100,True),plate(0,0,100,True)])
    raw=m.face_normals.copy(); vertices=m.vertices.copy(); faces=m.faces.copy()
    ids=classify_adaptive_regions(m,2)['FRONT']
    assert set(ids)=={0,1,2,3}
    if mode=='adaptive':
        r,_=generate_improved_adaptive_route('FRONT',ids,m,2,20,standoff_mm=10,direction=direction)
    else:
        r=generate_improved_conform_route('FRONT',ids,m,2,20,standoff_mm=10,direction=direction)
    assert r.passes
    for p in r.passes:
        np.testing.assert_allclose(p.points[:,0],110,atol=1e-6)
        assert p.points[:,1].max()<=40+1e-6 or p.points[:,1].min()>=60-1e-6
        np.testing.assert_allclose(p.normals[:,0],1,atol=1e-6)
    report=estimate_visible_adaptive_coverage(m,ids,['FRONT'],2,[r],20,10)
    assert report['percent']>85
    np.testing.assert_array_equal(m.face_normals,raw)
    np.testing.assert_array_equal(m.vertices,vertices)
    np.testing.assert_array_equal(m.faces,faces)


def test_hidden_reversed_face_is_not_reoriented():
    m=trimesh.util.concatenate([plate(100,0,100),plate(90,0,100,True),plate(0,0,100,True)])
    n=exterior_normals(m)
    np.testing.assert_array_equal(n[2:4],m.face_normals[2:4])
    assert set(classify_adaptive_regions(m,2)['FRONT'])=={0,1}


def test_closed_mesh_normal_field_unchanged():
    m=trimesh.creation.icosphere(subdivisions=2,radius=50)
    np.testing.assert_array_equal(exterior_normals(m),m.face_normals)


def test_cache_invalidated_when_mesh_changes():
    m=trimesh.util.concatenate([plate(100,0,100,True),plate(0,0,100,True)])
    n=exterior_normals(m)
    assert exterior_normals(m) is n
    m.vertices[:,0]*=-1
    assert exterior_normals(m) is not n
