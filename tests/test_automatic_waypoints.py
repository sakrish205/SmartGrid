"""Automatic trajectories, chain salvage, region assembly and neutral export."""
import csv
import json
from collections import Counter
from itertools import permutations, product

import numpy as np
import pytest
import trimesh

from app.export.csv_export import export_route_csv
from app.export.json_export import export_route_json
from app.path.adaptive_refinement import (
    FirstSurface,
    classify_adaptive_regions,
    generate_improved_adaptive_route,
    resample_adaptive_pass,
)
from app.path.automatic_clearance import detect_automatic_clearance
from app.path.bbox_generator import generate_bbox_route
from app.path.conform_refinement import (
    _region_sequence,
    _validated_runs,
    generate_improved_conform_route,
    merge_improved_conform_routes,
)
from app.path.path_model import Connection, GenerationParams, PaintPass, PaintRoute


@pytest.mark.parametrize('pitch',[50,100,200])
@pytest.mark.parametrize('direction',['horizontal','vertical'])
def test_automatic_flat_routes_keep_only_essential_targets(pitch,direction):
    mesh=trimesh.creation.box(extents=[400,400,400])
    ids=classify_adaptive_regions(mesh,2)['FRONT']
    adaptive,_=generate_improved_adaptive_route('FRONT',ids,mesh,2,pitch,standoff_mm=20,direction=direction)
    conform=generate_improved_conform_route('FRONT',ids,mesh,2,pitch,standoff_mm=20,direction=direction)
    bbox=generate_bbox_route('FRONT',(-200,200,-200,200,-200,200),pitch,2,direction=direction)
    for r in (adaptive,conform,bbox):
        assert r.passes
        for p in r.passes:
            assert len(p.points)==2
            assert np.linalg.norm(p.points[1]-p.points[0])==pytest.approx(400)
        assert len(r.connections)==len(r.passes)-1
        assert all(len(c.points)==2 for c in r.connections)
        for c,a,b in zip(r.connections,r.passes[:-1],r.passes[1:]):
            np.testing.assert_allclose(c.points[0],a.points[-1])
            np.testing.assert_allclose(c.points[-1],b.points[0])


def test_automatic_adaptive_curved_geometry_preserves_sampled_depth():
    x=np.linspace(0,1000,4001)
    raw=np.column_stack([x,np.zeros_like(x),200+50*np.sin(x/140)])
    result=resample_adaptive_pass(raw,0,np.array([0,0,1]),np.array([1,0,0]),200)
    assert 2<len(result)<100
    np.testing.assert_allclose(result[[0,-1]],raw[[0,-1]])
    assert np.max(np.abs(np.interp(x,result[:,0],result[:,2])-raw[:,2]))<=.5+1e-8


@pytest.mark.parametrize('direction',['horizontal','vertical'])
def test_automatic_conform_cylinder_accuracy_and_frames(direction):
    mesh=trimesh.creation.cylinder(radius=50,height=200,sections=64)
    ids=classify_adaptive_regions(mesh,2)['FRONT']
    route=generate_improved_conform_route('FRONT',ids,mesh,2,20,standoff_mm=10,direction=direction)
    assert route.passes and route._conform_rejected_chains==0
    for p in route.passes:
        assert len(p.points)==len(p.normals)==len(p.tangent)
        np.testing.assert_allclose(np.linalg.norm(p.normals,axis=1),1,atol=1e-9)
        np.testing.assert_allclose((p.normals*p.tangent).sum(axis=1),0,atol=1e-9)
        # Check segment interiors independently of the generated waypoints.
        samples=np.vstack([a+np.linspace(0,1,17)[:,None]*(b-a) for a,b in zip(p.points[:-1],p.points[1:])])
        _,dists,_=trimesh.proximity.closest_point_naive(mesh,samples)
        assert np.max(np.abs(dists-10))<=1.0+1e-7


def test_chain_recovers_real_geometry_around_invalid_clearance_interval():
    # A small nearby obstacle is off the painting ray but compromises standoff.
    plate=trimesh.Trimesh(vertices=[[0,0,-50],[0,400,-50],[0,400,50],[0,0,50]],faces=[[0,1,2],[0,2,3]],process=False)
    blocker=trimesh.Trimesh(vertices=[[18,170,3],[22,170,3],[22,230,3],[18,230,3]],faces=[[0,1,2],[0,2,3]],process=False)
    mesh=trimesh.util.concatenate([plate,blocker])
    y=np.arange(0,401,5.)
    chain=np.column_stack([np.zeros_like(y),y,np.zeros_like(y)])
    normals=np.broadcast_to([1.,0.,0.],chain.shape)
    diag=Counter()
    result=_validated_runs(chain,normals,0,20,FirstSurface(mesh),5.,diag,15.)
    assert len(result)==2, (diag,result)
    assert result[0][0][0,1]==pytest.approx(0)
    assert result[-1][0][-1,1]==pytest.approx(400)
    assert result[0][0][-1,1]<170 and result[1][0][0,1]>230
    assert sum(v for k,v in diag.items() if k.startswith('rejected_'))>0
    assert all(dev<=1 for _,_,dev in result)


def _route(name,start,end,normal=(0.,0.,1.)):
    pts=np.asarray([start,end],float)
    n=np.broadcast_to(normal,pts.shape).copy()
    t=np.broadcast_to((pts[-1]-pts[0])/np.linalg.norm(pts[-1]-pts[0]),pts.shape).copy()
    p=PaintPass(0,name,'horizontal',pts,True,0,0.,normals=n,tangent=t)
    return PaintRoute(name,[p],[],'mm',50,1,float(np.linalg.norm(pts[-1]-pts[0])),np.asarray(normal))


def test_regional_order_optimal_and_coincident_pass_removed():
    routes=[_route('TOP',(0,0,100),(5,0,100)),_route('RIGHT',(10,30,100),(20,30,100)),
            _route('LEFT',(40,0,100),(25,0,100)),_route('FRONT',(40,40,100),(35,40,100))]
    def cost(order):
        ends=[(routes[i].passes[0].points[-1 if flip else 0],routes[i].passes[0].points[0 if flip else -1]) for i,flip in order]
        return sum(np.linalg.norm(a[1]-b[0]) for a,b in zip(ends,ends[1:]))
    optimal=min(cost(((0,False),)+tuple(zip(seq,flips))) for seq in permutations(range(1,len(routes))) for flips in product([False,True],repeat=len(routes)-1))
    assert cost(_region_sequence(routes))==pytest.approx(optimal)
    duplicate=_route('REAR',(5,0,100),(0,0,100))
    merged=merge_improved_conform_routes(routes+[duplicate])
    assert len(merged.passes)==4
    assert merged._conform_diagnostics['duplicate_pass']==1
    assert len(merged.connections)==3
    assert all(c.is_air_move for c in merged.connections)
    assert len({p.id for p in merged.passes})==4
    for c,a,b in zip(merged.connections,merged.passes[:-1],merged.passes[1:]):
        np.testing.assert_allclose(c.points[0],a.points[-1]);np.testing.assert_allclose(c.points[-1],b.points[0])
        assert c.from_pass_id==a.id and c.to_pass_id==b.id


def test_sparse_connector_crossing_is_flagged_between_endpoints():
    mesh=trimesh.creation.box(extents=[20,20,20])
    a=_route('LEFT',(-30,-20,0),(-30,0,0))
    b=_route('RIGHT',(30,0,0),(30,20,0))
    merged=merge_improved_conform_routes([a,b])
    flags,_=detect_automatic_clearance([merged],mesh,0.)
    assert flags[0]=='collision'


def test_neutral_exports_preserve_targets_precision_and_process_states(tmp_path):
    mesh=trimesh.creation.box(extents=[400.12345,400.56789,400.9])
    ids=classify_adaptive_regions(mesh,2)['FRONT']
    route=generate_improved_conform_route('FRONT',ids,mesh,2,100,standoff_mm=20)
    params=GenerationParams('test.stl','Conform',['FRONT'],'Z',100,20,0,'horizontal','CW')
    jp,cp=tmp_path/'path.json',tmp_path/'path.csv'
    export_route_json([route],str(jp),params)
    export_route_csv([route],str(cp),params)
    data=json.loads(jp.read_text())
    assert data['generation_params']['waypoint_interval_mm']=='automatic (geometry-based)'
    jroute=data['routes'][0]
    for item,p in zip(jroute['passes'],route.passes):
        assert len(item['tcp_waypoints'])==len(p.points)
        np.testing.assert_allclose(item['tcp_waypoints'],p.points,atol=5.1e-5,rtol=0)
    rows=list(csv.DictReader(line for line in cp.read_text().splitlines() if line and not line.startswith('#')))
    assert len(rows)==sum(len(p.points) for p in route.passes)+sum(len(c.points) for c in route.connections)
    assert all(row['Trigger']==('ON' if row['segment_type']=='pass' else 'OFF') for row in rows)
    first=rows[0]
    np.testing.assert_allclose([float(first[k]) for k in ('X','Y','Z')],route.passes[0].points[0],atol=5.1e-5,rtol=0)


@pytest.mark.parametrize('axis,sign',[(a,s) for a in range(3) for s in (-1,1)])
def test_short_slice_recovers_valid_interior_in_all_directions(axis,sign):
    # A single raw interval has one invalid endpoint. Previously the entire
    # interval disappeared, even though most of its length is paintable.
    plate=trimesh.Trimesh(vertices=[[0,-10,-10],[0,10,-10],[0,10,10],[0,-10,10]],
                         faces=[[0,1,2],[0,2,3]],process=False)
    obstacle=trimesh.Trimesh(vertices=[[1.9,-1,1],[2.1,-1,1],[2.1,.2,1],[1.9,.2,1]],
                            faces=[[0,1,2],[0,2,3]],process=False)
    mesh=trimesh.util.concatenate([plate,obstacle])
    basis=np.roll(np.eye(3),axis,axis=1); basis[0]*=sign
    mesh.vertices=mesh.vertices@basis
    chain=np.array([[0.,0.,0.],[0.,5.,0.]])@basis
    normals=np.broadcast_to(np.array([1.,0.,0.])@basis,chain.shape)
    diag=Counter()
    runs=_validated_runs(chain,normals,0,2,FirstSurface(mesh),5.,diag,15.)
    assert len(runs)==1
    p,n,dev=runs[0]
    local=p@basis.T
    assert 1.5<local[0,1]<4
    assert local[-1,1]==pytest.approx(5.)
    assert dev<=.2+1e-8
    assert diag['rejected_waypoint_standoff']>0
    samples=np.vstack([a+np.linspace(0,1,51)[:,None]*(b-a) for a,b in zip(p[:-1],p[1:])])
    _,dist,_=trimesh.proximity.closest_point_naive(mesh,samples)
    assert np.max(np.abs(dist-2))<=.2+1e-8


def test_short_slice_wholly_unsafe_still_rejected():
    plate=trimesh.Trimesh(vertices=[[0,-10,-10],[0,10,-10],[0,10,10],[0,-10,10]],
                         faces=[[0,1,2],[0,2,3]],process=False)
    obstacle=trimesh.Trimesh(vertices=[[1.9,-1,.1],[2.1,-1,.1],[2.1,6,.1],[1.9,6,.1]],
                            faces=[[0,1,2],[0,2,3]],process=False)
    mesh=trimesh.util.concatenate([plate,obstacle])
    chain=np.array([[0.,0.,0.],[0.,5.,0.]])
    diag=Counter()
    assert _validated_runs(chain,np.broadcast_to([1.,0.,0.],chain.shape),0,2,
                           FirstSurface(mesh),5.,diag,15.)==[]
    assert diag['rejected_waypoint_standoff']>0


def test_clearance_details_identify_connector_without_changing_flags():
    mesh=trimesh.creation.box(extents=[20,20,20])
    a=_route('LEFT',(-30,-20,0),(-30,0,0))
    b=_route('RIGHT',(30,0,0),(30,20,0))
    merged=merge_improved_conform_routes([a,b])
    details=[]
    plain=detect_automatic_clearance([merged],mesh,0.)
    detailed=detect_automatic_clearance([merged],mesh,0.,details=details)
    assert detailed==plain
    assert details==[{'route':'merged','kind':'connector','id':0,'from_pass':0,'to_pass':1,'segment':0,'flag':'collision'}]
