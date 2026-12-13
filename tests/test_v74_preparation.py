import numpy as np
import pytest
from app.animation.coverage import first_hits
from app.animation.timeline import Segment,Timeline,frame


def test_cancel_before_surface_index():
    from types import SimpleNamespace
    mesh=SimpleNamespace(triangles=np.zeros((1,3,3)))
    with pytest.raises(InterruptedError):
        first_hits(mesh,np.eye(4),[3],None,'part',cancel=lambda:True)


def test_face_only_matches_sample_minimum(monkeypatch):
    from types import SimpleNamespace
    import app.animation.occlusion as occlusion
    class Locator:
        def __init__(self,mesh): pass
        def visible(self,*args): return True
    monkeypatch.setattr(occlusion,'SurfaceLocator',Locator)
    mesh=SimpleNamespace(triangles=np.array([[[0,0,0],[1,0,0],[0,1,0]]]),face_normals=np.array([[0,0,1.]]))
    pts=np.array([[0,0,1.],[1,0,1.]])
    matrices=np.stack([frame([0,0,1],[1,0,0])]*2)
    timeline=Timeline([Segment(pts,matrices,1.,True,2.,1.,'part','paint')])
    _,a=first_hits(mesh,np.eye(4),[3],timeline,'part',sided=True)
    _,b=first_hits(mesh,np.eye(4),[3],timeline,'part',sided=True,face_only=True)
    np.testing.assert_array_equal(a.min(axis=-1),b.min(axis=-1))
