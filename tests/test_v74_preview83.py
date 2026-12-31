from types import SimpleNamespace as NS

import numpy as np

from app.factory.v74_transfer_efficiency import candidate_key

BOUNDS=np.array([[0.,0.,0.],[10.,10.,10.]])
def route(points):
    p=np.asarray(points,float)
    return NS(points=p,length_mm=float(np.linalg.norm(np.diff(p,axis=0),axis=1).sum()))

def test_shorter_lateral_beats_long_upper():
    upper=route([[0,0,5],[0,0,30],[10,0,30],[10,0,5]])
    lateral=route([[0,0,5],[0,-2,5],[10,-2,5],[10,0,5]])
    assert candidate_key(lateral,BOUNDS,1)<candidate_key(upper,BOUNDS,1)

def test_low_remains_fallback_not_preferred():
    low=route([[0,0,5],[10,0,5]])
    upper=route([[0,0,5],[0,0,12],[10,0,12],[10,0,5]])
    assert candidate_key(upper,BOUNDS,1)<candidate_key(low,BOUNDS,1)
    assert min([low],key=lambda x:candidate_key(x,BOUNDS,1)) is low
