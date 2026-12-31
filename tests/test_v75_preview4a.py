"""Preview.4A -- no changes to fixture validity or geometric tolerances."""
import numpy as np
import pytest
import trimesh

from app.factory.contact_geometry import ContactAnalysis


def _analysis():
    mesh=trimesh.Trimesh(
        vertices=[[-50.,-50.,10.],[-50.,50.,10.],[50.,-50.,10.],[50.,50.,10.]],
        faces=[[0,1,2],[1,3,2]],process=False)
    return ContactAnalysis(mesh,np.eye(3),np.zeros(3),800.)


def test_identical_first_hit_avoids_repeating_spatial_query(monkeypatch):
    a=_analysis()
    baseline=a.contact_at(np.array([5.,5.]))
    calls=[]
    original=a.nearby
    def instrument(xy,width):
        calls.append(1)
        return original(xy,width)
    monkeypatch.setattr(a,'nearby',instrument)
    assert a.contact_at((5.,5.))==baseline
    assert len(calls)==0
    assert a.contact_at((5.00001,5.))==baseline
    assert len(calls)==1


def test_cache_is_bounded_and_pose_local():
    a=_analysis(); b=_analysis()
    for x in np.linspace(-40.,40.,300):
        a.contact_at((float(x),0.))
    assert len(a._first_hit_cache)==256
    assert len(b._first_hit_cache)==0


def test_failed_first_hit_not_cached():
    a=_analysis()
    for _ in range(2):
        with pytest.raises(ValueError):
            a.contact_at((1000.,1000.))
    assert not a._first_hit_cache


def test_first_hit_matches_uncached_on_1000_points():
    a=_analysis()
    points=np.random.default_rng(75).uniform(-45.,45.,(1000,2))
    for xy in points:
        expected=a.contact_at(xy)
        a._first_hit_cache.clear()
        assert a.contact_at(xy)==expected
