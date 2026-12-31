from types import SimpleNamespace as NS

import numpy as np
import trimesh

from app.path.face_grid_coverage import estimate_coverage


def test_masked_candidate_matches_full_hits():
    mesh=trimesh.creation.box(extents=[100,100,100]).subdivide().subdivide()
    ids=np.arange(len(mesh.faces))
    p=NS(points=np.array([[0.,-50,70],[0,50,70]]),normals=np.array([[0.,0,1],[0,0,1]]))
    route=NS(passes=[p],spray_normal=np.array([0.,0,1]))
    for unsigned in (True,False):
        full=estimate_coverage(mesh,ids,[route],40,20,unsigned_facing=unsigned,return_sample_hits=True)['sample_hits']
        for mask in (np.ones_like(full),np.zeros_like(full),np.random.default_rng(42).random(full.shape)>.7):
            actual=estimate_coverage(mesh,ids,[route],40,20,unsigned_facing=unsigned,return_sample_hits=True,_candidate_mask=mask)['sample_hits']
            np.testing.assert_array_equal(actual,full & mask)

def test_masked_candidate_reduces_query_count(monkeypatch):
    from app.path import coverage_candidates as cc
    original=cc.compatible_hits; counts=[]
    def count(tree,ns,pts,*args):
        counts.append(len(pts)); return original(tree,ns,pts,*args)
    monkeypatch.setattr(cc,'compatible_hits',count)
    mesh=trimesh.creation.box().subdivide(); ids=np.arange(len(mesh.faces))
    p=NS(points=np.array([[0.,0,2],[1,0,2]]),normals=np.array([[0.,0,1],[0,0,1]]))
    route=NS(passes=[p]); mask=np.zeros((len(ids),7),bool);mask[::4,0]=True
    estimate_coverage(mesh,ids,[route],1,1,return_sample_hits=True,_candidate_mask=mask)
    assert sum(counts)==mask.sum()
