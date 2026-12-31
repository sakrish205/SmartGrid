from types import SimpleNamespace

import numpy as np
import pytest

from app.animation.coverage import first_hits
from app.animation.preparation import local_cache_key
from app.animation.timeline import Segment, Timeline, frame


def scene():
    vertices=np.array([[0.,0,0],[1,0,0],[0,1,0],[0,0,-.1],[1,0,-.1],[0,1,-.1]])
    faces=np.arange(6).reshape(2,3)
    mesh=SimpleNamespace(vertices=vertices,faces=faces,triangles=vertices[faces],face_normals=np.array([[0.,0,1],[0,0,1]]))
    pts=np.array([[0.,0,1],[.5,0,1],[1,0,1]])
    matrices=np.stack([frame([0,0,1],[1,0,0])]*3)
    return mesh,Segment(pts,matrices,1.,True,2.,1.,'part','paint')


def test_optimized_equivalence():
    mesh,seg=scene(); timeline=Timeline([seg]); args=(mesh,np.eye(4),[3,3],timeline,'part')
    ids,a=first_hits(*args,sided=True,face_only=True)
    metrics={}; other,b=first_hits(*args,sided=True,face_only=True,optimized=True,metrics=metrics)
    np.testing.assert_array_equal(ids,other)
    np.testing.assert_allclose(a.min(axis=-1),b.min(axis=-1))
    assert np.isfinite(b[0,0]).any() and not np.isfinite(b[:,1]).any()
    assert metrics['rays']>0


def test_partial_retains_verified_hits(monkeypatch):
    import app.animation.occlusion as occ
    class Locator:
        def __init__(self,mesh): pass
        def visible(self,tcp,sample,face): return face==0
    monkeypatch.setattr(occ,'SurfaceLocator',Locator)
    mesh,seg=scene(); args=(mesh,np.eye(4),[3,3],Timeline([seg]),'part')
    warnings=[]
    _,hits=first_hits(*args,budget=14,sided=True,face_only=True,optimized=True,partial=warnings)
    assert warnings and np.isfinite(hits[:,0]).any() and not np.isfinite(hits[:,1]).any()
    with pytest.raises(ValueError): first_hits(*args,budget=14,sided=True,face_only=True)


def test_cache_identity_and_settings():
    from dataclasses import replace
    mesh,seg=scene(); T=np.eye(4); states=np.array([3,3]); tl=Timeline([seg])
    k,_=local_cache_key(mesh,T,states,tl,'part','Adaptive',True)
    shift=np.array([8.,0,0]); T2=T.copy(); T2[:3,3]=shift
    seg2=replace(seg,owner='other',points=seg.points+shift)
    k2,_=local_cache_key(mesh,T2,states,Timeline([seg2]),'other','Adaptive',True)
    assert k==k2
    assert k!=local_cache_key(mesh,T,[3,0],tl,'part','Adaptive',True)[0]
    assert k!=local_cache_key(mesh,T,states,Timeline([replace(seg,width=3.)]),'part','Adaptive',True)[0]
