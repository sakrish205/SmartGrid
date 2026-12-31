import numpy as np
import pytest

from app.path.adaptive_refinement import compensated_lane_positions

N=np.array([0.,0.,1.]); S=np.array([0.,1.,0.])
def lanes(fn):
    return compensated_lane_positions(0,100,20,0,100,fn,S,N)

def test_flat_and_missing_preserve_pitch():
    for fn in (lambda u,v:N, lambda u,v:None):
        p,g=lanes(fn); np.testing.assert_allclose(p,[10,30,50,70,90]); assert g==1

def test_cross_slope_compensates_but_along_slope_does_not():
    p,g=lanes(lambda u,v:np.array([0.,1.,1.])/np.sqrt(2))
    assert g==pytest.approx(np.sqrt(2)); assert len(p)==8
    assert np.max(np.diff(p))*g<=20
    p,g=lanes(lambda u,v:np.array([1.,0.,1.])/np.sqrt(2)); assert len(p)==5 and g==1

def test_variable_spacing_and_cap():
    p,g=lanes(lambda u,v:N if v<50 else np.array([0.,1.,.01]))
    assert g==2 and len(p)==8
    assert np.diff(p)[-1]<np.diff(p)[0]
    assert np.all(np.diff(p)>0)
