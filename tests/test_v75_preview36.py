import numpy as np
import trimesh

from app.path.adaptive_refinement import FirstSurface
from app.path.conform_queries import closest_evidence
from app.path.conform_refinement import _directional_clearance, _distance
from app.path.generation_cache import _state, generation_cache
from app.path.r5_witness import _first_target


def test_shared_conform_evidence():
    loc=FirstSurface(trimesh.creation.box(extents=[100,100,20]))
    p=np.array([0.,0.,30.]); n=np.array([0.,0.,1.])
    @generation_cache
    def check():
        assert _distance(loc,p)==20.
        q,f,d=closest_evidence(loc,p)
        assert d==20. and f>=0
        assert _directional_clearance(loc,p,n,20.,1.)
        hit=_first_target(loc,p,n,20.,1.)
        np.testing.assert_array_equal(hit[0],q)
        assert _state.get().misses==2 and _state.get().hits==2
        hit[0][:]=999
        np.testing.assert_array_equal(_first_target(loc,p,n,20.,1.)[0],q)
        assert not _directional_clearance(loc,p,-n,20.,1.)
        assert _first_target(loc,p,-n,20.,1.) is None
    check(); check()


def test_evidence_separates_locator_and_tolerance():
    a=FirstSurface(trimesh.creation.box(extents=[100,100,20]))
    b=FirstSurface(trimesh.creation.box(extents=[100,100,40]))
    p=np.array([0.,0.,30.]); n=np.array([0.,0.,1.])
    @generation_cache
    def check():
        assert _distance(a,p)==20. and _distance(b,p)==10.
        assert _first_target(a,p,n,19.,.1) is None
        assert _first_target(a,p,n,19.,1.) is not None
    check()
