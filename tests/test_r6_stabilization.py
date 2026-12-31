"""Regression checks for R6's exact broad phase, scoring cache and overlay geometry."""
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest
import trimesh

from app.path.r5_coverage import FootprintWitness
from app.path.r5_pattern import RouteScorer, better_route, route_metrics
from app.ui.view_cube_overlay import label_fits, overlay_origin


@pytest.mark.parametrize('size,expected', [((800,600),(654,28)), ((148,196),(10,20)), ((100,100),(10,20))])
def test_overlay_origin(size,expected):
    assert overlay_origin(10,20,*size,148,196)==expected


def test_face_labels_never_use_bounding_box_only():
    assert label_fits([(0,0),(60,0),(60,40),(0,40)],30,12)
    assert label_fits([(0,40),(60,40),(60,0),(0,0)],30,12)
    assert not label_fits([(0,20),(30,0),(60,20),(30,40)],50,25)
    assert not label_fits([(0,0),(30,1),(60,2)],10,5)


def test_route_cache_matches_uncached_for_reindexed_and_reversed_passes():
    p=SimpleNamespace(points=np.array([[0.,0.,20.],[10.,2.,20.],[20.,0.,20.]]),normals=np.tile([0.,0.,1.],(3,1)),is_forward=True)
    r=SimpleNamespace(passes=[p],connections=[])
    scorer=RouteScorer(np.array([1.,0.,0.]))
    for candidate in (r,SimpleNamespace(passes=[SimpleNamespace(**vars(p))],connections=[]),SimpleNamespace(passes=[SimpleNamespace(points=p.points[::-1].copy(),normals=p.normals[::-1].copy(),is_forward=False)],connections=[])):
        assert scorer.metrics(candidate)==route_metrics(candidate,np.array([1.,0.,0.]))
        assert scorer.better(r,candidate)==better_route(r,candidate,np.array([1.,0.,0.]))


def test_sorted_footprint_broad_phase_matches_full_scan(monkeypatch):
    # Compare against the exact pre-R6 AABB and nearest-neighbor predicate.
    from scipy.spatial import cKDTree
    m=trimesh.creation.box(extents=[130,90,10]).subdivide().subdivide()
    p=SimpleNamespace(points=np.array([[-70.,-12.,25.],[0.,12.,25.],[70.,-12.,25.]]),normals=np.tile([0.,0.,1.],(3,1)))
    w=FootprintWitness(m,np.arange(len(m.faces)),m.face_normals,50.,20.,[p])
    q=p.points-20*p.normals;track=np.concatenate([a+(np.arange(max(1,int(np.ceil(np.linalg.norm(b-a)/(50/12)))))[:,None]/max(1,int(np.ceil(np.linalg.norm(b-a)/(50/12)))))*(b-a) for a,b in zip(q[:-1],q[1:])]+[q[-1:]])
    ids=np.flatnonzero(np.all((w.xyz>=track.min(axis=0)-25)&(w.xyz<=track.max(axis=0)+25),axis=1))
    d,j=cKDTree(track).query(w.xyz[ids],k=min(12,len(track)),distance_upper_bound=25)
    expected=ids[np.any(np.isfinite(d.reshape(len(ids),-1)) & (w.normals[ids,2,None]>.5),axis=1)]
    np.testing.assert_array_equal(w.hits(p),expected)
