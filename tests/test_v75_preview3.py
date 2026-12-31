import numpy as np

from app.meshflow.coverage_recovery import recovery_positions


def test_recovery_preserves_original_stations_and_budget():
    base=np.array([25.,75.,125.,175.]); low=np.array([0.,100.]); high=np.array([100.,200.]); n=np.array([[0.,0.,1.],[0.,0.,1.]])
    out=recovery_positions(base,low,high,n,np.array([0.,0.,1.]),np.array([0.,1.,0.]),50.,np.array([50.,150.]),np.array([1.,2.]))
    assert np.isin(base,out).all() and len(out)<=6 and len(out)>4
    assert np.all(np.diff(out)>=10.)

def test_recovery_no_missed_weight():
    base=np.array([25.,75.]); n=np.array([[0.,0.,1.]])
    assert np.array_equal(base,recovery_positions(base,np.array([0.]),np.array([100.]),n,n[0],np.array([0.,1.,0.]),50.,np.array([50.]),np.array([0.])))
