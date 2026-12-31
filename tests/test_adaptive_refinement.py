import numpy as np
import pytest
import trimesh

from app.path.adaptive_refinement import (
    classify_adaptive_regions,
    generate_improved_adaptive_route,
)
from app.path.face_grid_generator import _resolve_face_map, generate_adaptive_grid_route


@pytest.mark.parametrize('side', ['FRONT','REAR','TOP','BOTTOM','LEFT','RIGHT'])
@pytest.mark.parametrize('direction', ['horizontal','vertical'])
def test_box_visible_side_pitch_standoff_and_original_connectors(side,direction):
    mesh=trimesh.creation.box(extents=[100,100,100]); axis,sign=_resolve_face_map(2)[side]
    ids=np.flatnonzero(mesh.face_normals[:,axis]*sign>0.9)
    route,grid=generate_improved_adaptive_route(side,ids,mesh,2,20,waypoint_spacing_mm=8,standoff_mm=10,direction=direction)
    assert len(route.passes)==5
    assert len(route.connections)==4
    assert np.allclose(np.diff([p.slice_position for p in route.passes]),20)
    for i,p in enumerate(route.passes):
        assert p.is_forward==(i%2==0)
        assert np.allclose(p.points[:,axis]*sign,60)
        assert np.allclose(p.normals[:,axis]*sign,1)
        assert np.allclose(np.einsum('ij,ij->i',p.normals,p.tangent),0)
        lengths=np.linalg.norm(np.diff(p.points,axis=0),axis=1)
        assert np.max(lengths)<=8+1e-8
        assert np.ptp(lengths)<1e-8
    for i,c in enumerate(route.connections):
        assert not c.is_air_move
        assert np.allclose(c.points[0],route.passes[i].points[-1])
        assert np.allclose(c.points[-1],route.passes[i+1].points[0])
        assert np.allclose(np.cross(c.points-c.points[0],c.points[-1]-c.points[0]),0)

def test_hidden_same_facing_plate_is_not_selected():
    vertices=np.array([[x,y,z] for x in [0.,10.] for y,z in [(-50,-50),(50,-50),(50,50),(-50,50)]])
    mesh=trimesh.Trimesh(vertices=vertices,faces=[[0,1,2],[0,2,3],[4,5,6],[4,6,7]],process=False)
    route,_=generate_improved_adaptive_route('FRONT',np.arange(4),mesh,2,20,standoff_mm=5)
    assert all(np.allclose(p.points[:,0],15) for p in route.passes)
    with pytest.raises(ValueError,match='no visible'):
        generate_improved_adaptive_route('FRONT',np.array([0,1]),mesh,2,20,standoff_mm=5)

def test_original_generator_still_works():
    mesh=trimesh.creation.box(extents=[100,100,100]); ids=np.flatnonzero(mesh.face_normals[:,0]>.9)
    route,grid=generate_adaptive_grid_route('FRONT',ids,mesh,2,20,standoff_mm=10)
    assert len(route.passes)==5 and grid.shape==(5,5,3)
    assert all(p.normals is None for p in route.passes)

def test_invalid_pitch_rejected():
    mesh=trimesh.creation.box(); ids=np.flatnonzero(mesh.face_normals[:,0]>.9)
    with pytest.raises(ValueError,match='Pitch'):
        generate_improved_adaptive_route('FRONT',ids,mesh,2,0)

def test_adaptive_region_assignment_all_valid_once():
    mesh=trimesh.creation.icosphere(subdivisions=2,radius=50)
    regions=classify_adaptive_regions(mesh,2)
    assert np.array_equal(np.sort(np.concatenate(list(regions.values()))),np.arange(len(mesh.faces)))
    for side,ids in regions.items():
        axis,sign=_resolve_face_map(2)[side]
        assert np.all(mesh.face_normals[ids,axis]*sign>0)

@pytest.mark.parametrize('direction', ['horizontal','vertical'])
def test_cylinder_directional_standoff_and_sweep(direction):
    mesh=trimesh.creation.cylinder(radius=50,height=200,sections=128)
    ids=classify_adaptive_regions(mesh,2)['FRONT']
    r,g=generate_improved_adaptive_route('FRONT',ids,mesh,2,15,standoff_mm=10,direction=direction,direction_offset=1)
    assert len(r.passes)>1 and not r.passes[0].is_forward
    assert np.isfinite(np.vstack([p.points for p in r.passes])).all()
    # At grid anchors the spray target lies on the faceted cylinder.
    points=g[np.isfinite(g).all(axis=2)]-10*r.spray_normal
    radii=np.linalg.norm(points[:,:2],axis=1)
    assert np.all((radii>=50*np.cos(np.pi/128)-1e-7)&(radii<=50+1e-7))
    assert all(np.allclose(p.normals,r.spray_normal) for p in r.passes)

def test_coverage_estimate_flat_target():
    from app.path.face_grid_coverage import estimate_coverage
    mesh=trimesh.creation.box(extents=[100,100,100]); ids=np.flatnonzero(mesh.face_normals[:,0]>.9)
    r,_=generate_improved_adaptive_route('FRONT',ids,mesh,2,20,standoff_mm=10)
    result=estimate_coverage(mesh,ids,[r],40,10)
    assert result['percent']==pytest.approx(100)
    assert result['missed_faces']==0

def test_multiple_selected_sides_keep_existing_merge_strategy():
    from app.path.adaptive_refinement import FirstSurface
    from app.path.bbox_generator import merge_routes
    mesh=trimesh.creation.box(extents=[100,100,100]); regions=classify_adaptive_regions(mesh,2)
    locator=FirstSurface(mesh)
    routes=[generate_improved_adaptive_route(side,regions[side],mesh,2,20,standoff_mm=10,_locator=locator)[0]
            for side in ('FRONT','TOP')]
    merged=merge_routes(routes)
    assert {p.region_id for p in merged.passes}=={'FRONT','TOP'}
    assert len(merged.passes)==10 and len(merged.connections)==9
    assert sum(c.is_air_move for c in merged.connections)==1


def test_automatic_straight_path_retains_endpoints_not_grid_probes():
    mesh=trimesh.creation.box(extents=[100,100,100]); ids=classify_adaptive_regions(mesh,2)['FRONT']
    r,g=generate_improved_adaptive_route('FRONT',ids,mesh,2,20,standoff_mm=10)
    assert len(r.passes[0].points)==2
    np.testing.assert_allclose(r.passes[0].points,g[0][[0,-1]])
