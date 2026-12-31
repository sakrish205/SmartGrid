import numpy as np

from app.path.surface_spacing import redistribute_lanes, supplement_lanes


def test_redistribution_flat():
    b=np.array([50.,150.,250.]);n=np.array([0.,0.,1.]);s=np.array([1.,0.,0.])
    np.testing.assert_array_equal(redistribute_lanes(b,[0.],[300.],[n],n,s,100.,cap=4.,min_alignment=1e-8),b)

def test_redistribution_steep():
    b=np.array([50.,150.,250.]);a=np.deg2rad(70);n=np.array([0.,0.,1.]);s=np.array([1.,0.,0.]);f=[[np.sin(a),0.,np.cos(a)]]
    old=supplement_lanes(b,[0.],[300.],f,n,s,100.,cap=4.,min_alignment=1e-8)
    new=redistribute_lanes(b,[0.],[300.],f,n,s,100.,cap=4.,min_alignment=1e-8)
    assert len(new)<=len(old)
    assert np.max(np.diff(new))/np.cos(a)<=100.+1e-8
    assert np.ptp(np.diff(new))<1e-8
    assert new[0]/np.cos(a)<=50.+1e-8

def test_redistribution_rejects_adaptive_steep():
    b=np.array([50.,150.]);a=np.deg2rad(70);n=np.array([0.,0.,1.]);s=np.array([1.,0.,0.])
    np.testing.assert_array_equal(redistribute_lanes(b,[0.],[200.],[[np.sin(a),0.,np.cos(a)]],n,s,100.,cap=2.,min_alignment=.5),b)


def test_meshflow_uniform_candidate_pitch():
    from app.path.surface_spacing import meshflow_candidate_pitch
    a=np.deg2rad(45); n=np.array([0.,0.,1.]);s=np.array([1.,0.,0.]);f=np.array([[np.sin(a),0.,np.cos(a)]])
    assert abs(meshflow_candidate_pitch(f,n,s,100.)-100.*np.cos(a))<1e-8
    assert meshflow_candidate_pitch(-f,n,s,100.)==meshflow_candidate_pitch(f,n,s,100.)
    assert meshflow_candidate_pitch([n],n,s,100.)==100.


from types import SimpleNamespace

import pytest


@pytest.mark.parametrize('excluded', [(), [], np.array([], dtype=int), [2]])
def test_exclusion_summary_indices_and_area(monkeypatch, excluded):
    from app.path import adaptive_refinement
    from app.path.surface_quality import exclusion_summary
    monkeypatch.setattr(adaptive_refinement, 'exterior_side_candidates',
                        lambda mesh, name, ids, up: np.array([0, 2, 4], dtype=int))
    mesh=SimpleNamespace(area_faces=np.array([1.,2.,3.,4.,0.]))
    result=exclusion_summary(mesh, [0,1,2,3,4], [('TOP', [0,1,2,4])],
                             np.array([0]), excluded, 2)
    mounted=bool(len(excluded))
    assert result['mounting_excluded']=={'faces':int(mounted),'area_mm2':3. if mounted else 0.}
    assert result['region_assignment']=={'faces':1,'area_mm2':4.}
    assert result['side_or_normal_rejected']=={'faces':1,'area_mm2':2.}
    assert result['visibility_or_regional_alignment']=={'faces':int(not mounted),'area_mm2':0. if mounted else 3.}
    assert sum(x['area_mm2'] for x in result.values())==9.
