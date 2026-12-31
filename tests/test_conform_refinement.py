"""Headless Improved Conform tests: real slices, local offsets, actual output knots."""
import numpy as np
import pytest
import trimesh

from app.path.adaptive_refinement import FirstSurface, classify_adaptive_regions
from app.path.conform_refinement import (
    generate_improved_conform_route,
    merge_improved_conform_routes,
)
from app.path.face_grid_coverage import estimate_visible_adaptive_coverage
from app.path.face_grid_generator import generate_conform_route as original


def make(mesh, region='FRONT', pitch=100, spacing=50, h=20, direction='horizontal', offset=0, up=2):
    ids=classify_adaptive_regions(mesh,up)[region]
    return generate_improved_conform_route(region,ids,mesh,up,pitch,direction_offset=offset,
        waypoint_spacing_mm=spacing,standoff_mm=h,direction=direction)


@pytest.mark.parametrize('direction',['horizontal','vertical'])
@pytest.mark.parametrize('spacing',[25,50,100,200])
def test_flat_waypoints_and_frames(direction,spacing):
    mesh=trimesh.creation.box(extents=[400,400,400])
    route=make(mesh,direction=direction,spacing=spacing)
    assert len(route.passes)==4
    for p in route.passes:
        assert len(p.points)==400//spacing+1
        np.testing.assert_allclose(np.linalg.norm(np.diff(p.points,axis=0),axis=1),spacing,atol=1e-7)
        np.testing.assert_allclose(p.points[:,0],220)
        np.testing.assert_allclose(np.linalg.norm(p.normals,axis=1),1.)
        np.testing.assert_allclose(np.linalg.norm(p.tangent,axis=1),1.)
        np.testing.assert_allclose((p.normals*p.tangent).sum(axis=1),0,atol=1e-8)
        assert p.standoff_deviation_mm<1e-6
    assert len(route.connections)==len(route.passes)-1
    for c,a,b in zip(route.connections,route.passes[:-1],route.passes[1:]):
        np.testing.assert_allclose(c.points[0],a.points[-1])
        np.testing.assert_allclose(c.points[-1],b.points[0])
        assert not c.is_air_move


@pytest.mark.parametrize('up',[0,1,2])
@pytest.mark.parametrize('region',['TOP','BOTTOM','FRONT','REAR','LEFT','RIGHT'])
def test_region_and_up_axis(up,region):
    mesh=trimesh.creation.box(extents=[200,200,200])
    r=make(mesh,region=region,up=up)
    assert r.passes
    assert all(p.region_id==region for p in r.passes)
    for p in r.passes:
        np.testing.assert_allclose(p.points@r.spray_normal,120,atol=1e-7)
        np.testing.assert_allclose(p.normals,np.broadcast_to(r.spray_normal,p.points.shape),atol=1e-7)


@pytest.mark.parametrize('direction',['horizontal','vertical'])
def test_cylinder_actual_nearest_standoff(direction):
    mesh=trimesh.creation.cylinder(radius=50,height=200,sections=64)
    r=make(mesh,pitch=20,h=10,direction=direction)
    assert r.passes
    assert r._conform_rejected_chains==0
    for p in r.passes:
        _,dist,_=trimesh.proximity.closest_point_naive(mesh,p.points)
        assert np.max(np.abs(dist-10))<1.0
        assert np.allclose(np.linalg.norm(p.normals,axis=1),1)
        assert np.allclose(np.linalg.norm(p.tangent,axis=1),1)
        assert np.max(np.abs(np.sum(p.normals*p.tangent,axis=1)))<1e-8
        assert np.max(np.linalg.norm(np.diff(p.points,axis=0),axis=1))<=50.1
    baseline=original('FRONT',classify_adaptive_regions(mesh,2)['FRONT'],mesh,2,20,standoff_mm=10,direction=direction)
    assert baseline.passes and baseline.passes[0].normals is None


def plate(x,y0,y1,z0,z1):
    return trimesh.Trimesh(vertices=[[x,y0,z0],[x,y1,z0],[x,y1,z1],[x,y0,z1]],faces=[[0,1,2],[0,2,3]],process=False)


def test_opening_and_hidden_wall():
    mesh=trimesh.util.concatenate([plate(100,0,40,0,100),plate(100,41,100,0,100),plate(0,0,100,0,100)])
    r=make(mesh,pitch=50,h=10)
    assert len(r.passes)==4
    for p in r.passes:
        np.testing.assert_allclose(p.points[:,0],110)
        assert p.points[:,1].max()<=40+1e-6 or p.points[:,1].min()>=41-1e-6


def test_sweep_reverses_every_pass():
    mesh=trimesh.creation.box(extents=[200,200,200])
    a,b=make(mesh,offset=0),make(mesh,offset=1)
    assert len(a.passes)==len(b.passes)==2
    for p,q in zip(a.passes,b.passes):
        assert p.is_forward!=q.is_forward
        np.testing.assert_allclose(p.points,q.points[::-1])
        np.testing.assert_allclose(p.normals,q.normals[::-1])


def test_multi_region_merge_preserves_local_frames():
    mesh=trimesh.creation.box(extents=[200,200,200])
    routes=[make(mesh,r) for r in ['TOP','FRONT','RIGHT']]
    merged=merge_improved_conform_routes(routes)
    assert len(merged.passes)==sum(len(r.passes) for r in routes)
    assert len(merged.connections)==len(merged.passes)-1
    nmap={r.region_id:r.spray_normal for r in routes}
    for p in merged.passes:
        np.testing.assert_allclose(p.normals,np.broadcast_to(nmap[p.region_id],p.points.shape))
        np.testing.assert_allclose((p.normals*p.tangent).sum(axis=1),0,atol=1e-8)
    for c,a,b in zip(merged.connections,merged.passes[:-1],merged.passes[1:]):
        np.testing.assert_allclose(c.points[0],a.points[-1])
        np.testing.assert_allclose(c.points[-1],b.points[0])


def test_coverage_reference_and_local_normals():
    mesh=trimesh.creation.box(extents=[200,200,200])
    r=make(mesh,pitch=50)
    ids=classify_adaptive_regions(mesh,2)['FRONT']
    result=estimate_visible_adaptive_coverage(mesh,ids,['FRONT'],2,[r],50,20)
    assert result['percent']>90
    assert result['eligible_faces']==2


def test_empty_and_invalid_settings():
    mesh=trimesh.creation.box()
    r=generate_improved_conform_route('FRONT',[],mesh,2,10)
    assert not r.passes
    with pytest.raises(ValueError):
        generate_improved_conform_route('FRONT',[0],mesh,2,0)


def test_offset_recovery_retains_target_and_bounds_aim():
    from collections import Counter

    from app.path.adaptive_refinement import FirstSurface
    from app.path.conform_refinement import (
        _distance,
        _local_target_visible,
        _recover_offset_normals,
    )
    target=plate(0,-50,50,-50,50)
    obstacle=trimesh.Trimesh(vertices=[[15,18.5,-5],[25,18.5,-5],[25,18.5,5],[15,18.5,5]],faces=[[0,1,2],[0,2,3]],process=False)
    locator=FirstSurface(trimesh.util.concatenate([target,obstacle]))
    q=np.array([[0.,0.,0.],[0.,-30.,0.]])
    n=np.array([[1.,0.,0.],[1.,0.,0.]])
    assert _distance(locator,q[0]+20*n[0])<19
    d=Counter()
    corrected=_recover_offset_normals(q,n,20,locator,d,np.array([1.,0.,0.]),0,1,15.)
    assert d['corrected_offset_normal']==1
    assert abs(_distance(locator,q[0]+20*corrected[0])-20)<=1
    assert _local_target_visible(locator,q[0]+20*corrected[0],q[0],corrected[0])
    assert np.degrees(np.arccos(np.clip(corrected[0]@n[0],-1,1)))<=15+1e-8
    np.testing.assert_array_equal(corrected[1],n[1])
    d=Counter()
    limited=_recover_offset_normals(q,n,20,locator,d,np.array([1.,0.,0.]),0,1,.1)
    np.testing.assert_array_equal(limited,n)
    assert not d


def test_offset_recovery_never_trades_existing_intervals_for_more_length():
    from app.path.conform_refinement import _preserves_ranges
    assert _preserves_ranges([(0,2),(3,4)],[(0,4)])
    assert not _preserves_ranges([(0,2),(3,4)],[(0,1),(2,6)])
    assert not _preserves_ranges([(0,2)],[(0,2)])
    assert _preserves_ranges([],[(0,1)])
    assert not _preserves_ranges([],[])


def test_alternate_azimuth_recovers_where_away_direction_fails():
    from collections import Counter

    from app.path.conform_refinement import (
        _distance,
        _local_target_visible,
        _recover_offset_normals,
    )
    target=plate(0,-50,50,-50,50)
    def strip(y):
        return trimesh.Trimesh(vertices=[[15,y,-.1],[25,y,-.1],[25,y,.1],[15,y,.1]],
                               faces=[[0,1,2],[0,2,3]],process=False)
    locator=FirstSurface(trimesh.util.concatenate([target,strip(18.5),strip(-18.6)]))
    q=np.array([[0.,0.,0.]])
    n=np.array([[1.,0.,0.]])
    diag=Counter()
    assert _distance(locator,q[0]+20*n[0])<19
    corrected=_recover_offset_normals(q,n,20,locator,diag,n[0],0,1,15.)
    assert diag['alternate_offset_normal']==1
    assert abs(_distance(locator,q[0]+20*corrected[0])-20)<=1
    assert _local_target_visible(locator,q[0]+20*corrected[0],q[0],corrected[0])
    assert np.degrees(np.arccos(np.clip(corrected[0]@n[0],-1,1)))<=15+1e-8


def test_conform_summary_distinguishes_empty_region_and_candidate_rejection():
    from types import SimpleNamespace

    from app.path.conform_refinement import conform_generation_summary
    a=SimpleNamespace(region_id='RIGHT',passes=[object()],_conform_rejected_chains=2,
        _conform_diagnostics={'partially_recovered_chains':3,'unrecovered_slice_length_mm':8.1,
            'fully_rejected_slice_length_mm':.04,'regional_visibility':10,
            'regional_visibility_rejected_length_mm':15.})
    b=SimpleNamespace(region_id='TOP',passes=[],_conform_rejected_chains=1,
        _conform_diagnostics={'unrecovered_slice_length_mm':5.,'fully_rejected_slice_length_mm':5.})
    summary=conform_generation_summary([a,b])
    assert summary['empty_regions']==['TOP']
    assert summary['rejected_chains']==3 and summary['partial_chains']==3
    assert summary['unrecovered_slice_length_mm']==pytest.approx(13.1)
    assert summary['fully_rejected_slice_length_mm']==pytest.approx(5.04)
    assert summary['review_required']
    assert conform_generation_summary([a])['empty_regions']==[]
    assert conform_generation_summary([a])['review_required']


def test_regional_visibility_exclusion_length_is_not_a_chain_count():
    from collections import Counter

    from app.path.conform_refinement import _sample_chains
    mesh=trimesh.util.concatenate([plate(0,-50,50,-50,50),plate(10,-50,50,-50,50)])
    diag=Counter()
    segments=np.array([[[0.,-5.,0.],[0.,5.,0.]]])
    runs=list(_sample_chains(segments,np.array([0]),mesh,FirstSurface(mesh),
                            np.array([1.,0.,0.]),0,1,None,5.,diag))
    assert not runs
    assert diag['regional_visibility']==2
    assert diag['regional_visibility_rejected_length_mm']==pytest.approx(10.)
