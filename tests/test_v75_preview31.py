import numpy as np

from app.meshflow.local_recovery import clip_interval, patch_windows


def test_clip_interval():
    chain=np.array([[0.,0,0],[5,0,2],[10,0,0]])
    result=clip_interval(chain,np.array([1.,0,0]),2,8,1e-8)
    np.testing.assert_allclose(result,[[2,0,.8],[5,0,2],[8,0,.8]])

def test_clip_rejects_disjoint():
    assert clip_interval(np.array([[0.,0,0],[1,0,0]]),np.array([1.,0,0]),2,3,1e-8) is None

def test_windows_keep_longitudinal_location():
    result=patch_windows(np.array([[0.,0,0],[200,0,0]]),np.ones(2),np.array([1.,0,0]),np.array([0.,1,0]),100)
    assert len(result)==2 and result[0][2]<result[1][1]
