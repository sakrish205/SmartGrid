import numpy as np
from scipy.spatial import cKDTree

from app.path.coverage_candidates import compatible_hits
from app.path.surface_spacing import supplement_lanes


def test_flat_spacing_is_unchanged():
    base=np.array([50.,150.,250.])
    out=supplement_lanes(base,[0.],[300.],[[0.,0.,1.]],np.array([0.,0.,1.]),np.array([1.,0.,0.]),100.,cap=4.,min_alignment=1e-8)
    np.testing.assert_array_equal(out,base)


def test_steep_conform_spacing_preserves_original_and_adds_lanes():
    base=np.array([50.,150.,250.]); a=np.deg2rad(70.)
    out=supplement_lanes(base,[0.],[300.],[[np.sin(a),0.,np.cos(a)]],np.array([0.,0.,1.]),np.array([1.,0.,0.]),100.,cap=4.,min_alignment=1e-8)
    assert set(base)<=set(out)
    assert np.diff(out).max()/np.cos(a)<=100.+1e-8
    assert out[0]/np.cos(a)<=50.+1e-8
    assert (300.-out[-1])/np.cos(a)<=50.+1e-8


def test_adaptive_does_not_densify_orientation_rejected_faces():
    base=np.array([50.,150.]); a=np.deg2rad(70.)
    out=supplement_lanes(base,[0.],[200.],[[np.sin(a),0.,np.cos(a)]],np.array([0.,0.,1.]),np.array([1.,0.,0.]),100.,cap=2.,min_alignment=.5)
    np.testing.assert_array_equal(out,base)


def test_coverage_candidate_beyond_nearest_twelve():
    xyz=np.c_[np.linspace(.01,.13,13),np.zeros((13,2))]
    normals=np.tile([0.,0.,-1.],(13,1));normals[-1]=[0.,0.,1.]
    hit=compatible_hits(cKDTree(xyz),normals,np.zeros((1,3)),np.array([[0.,0.,1.]]),.2,False)
    assert hit.tolist()==[True]
    assert not compatible_hits(cKDTree(xyz),normals,np.zeros((1,3)),np.array([[0.,0.,1.]]),.12,False)[0]


def test_radius_and_orientation_unchanged():
    tree=cKDTree([[0.,0.,0.]])
    assert not compatible_hits(tree,np.array([[0.,0.,1.]]),np.array([[1.,0.,0.]]),np.array([[0.,0.,1.]]),1.,False)[0]
    assert not compatible_hits(tree,np.array([[0.,0.,.5]]),np.zeros((1,3)),np.array([[0.,0.,1.]]),1.,False)[0]
