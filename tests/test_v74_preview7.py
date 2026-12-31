import numpy as np
from scipy.sparse import csr_matrix

from app.animation.demo_surface import fill_local_gaps
from app.factory.v74_exterior import exterior_rank, upper_transfer


def test_gap_fill_requires_two_same_side_neighbours():
    graph=csr_matrix([[0,1,0],[1,0,1],[0,1,0]])
    c=np.array([[0.,0.,0.],[1.,0.,0.],[2.,0.,0.]])
    n=np.array([[0.,0.,1.]]*3); seeds=np.array([True,False,True])
    assert fill_local_gaps(graph,np.arange(3),c,n,np.zeros(3),seeds).all()
    assert not fill_local_gaps(graph,np.arange(3),c,n,np.array([0,1,0]),seeds)[1]
    c[1,2]=2.
    assert not fill_local_gaps(graph,np.arange(3),c,n,np.zeros(3),seeds)[1]


def test_upper_candidate_checks_every_segment():
    from types import SimpleNamespace as NS
    checked=[]
    bounds=np.array([[0.,0.,0.],[10.,10.,10.]])
    g=NS(mesh=NS(bounds=bounds),eps=1e-7,checkpoint=lambda:None,
         validate=lambda pts,cert,c: checked.append((pts,cert)) or True)
    a=np.array([0.,2.,5.]); b=np.array([10.,8.,5.])
    points,cert=upper_transfer(a,b,[-1.,0.,0.],[1.,0.,0.],g,1.)
    assert np.array_equal(points[0],a) and np.array_equal(points[-1],b)
    assert len(checked)==len(cert)==len(points)-1
    assert exterior_rank(points,bounds,1.)==0
    import pytest
    g.validate=lambda *args:False
    with pytest.raises(ValueError): upper_transfer(a,b,[-1.,0.,0.],[1.,0.,0.],g,1.)


def test_preferred_transfer_keeps_existing_upper_route_and_refines_low():
    from dataclasses import dataclass
    from types import SimpleNamespace as NS

    from app.factory.v74_exterior import prefer_exterior
    @dataclass(frozen=True)
    class Transfer:
        points: object
        length_mm: float
        reference_length_mm: float | None = None
    bounds=np.array([[0.,0.,0.],[10.,10.,10.]])
    calls=[]
    g=NS(mesh=NS(bounds=bounds),eps=1e-7,checkpoint=lambda:None,
         validate=lambda pts,cert,c: calls.append(pts) or True)
    a=np.array([0.,2.,5.]); b=np.array([10.,8.,5.])
    dirs=[(np.array([-1.,0.,0.]),np.array([1.,0.,0.]))]
    upper=Transfer(np.array([a,[0.,2.,12.],[10.,8.,12.],b]),30.,40.)
    assert prefer_exterior(upper,a,b,dirs,g,1.)==(upper,0,False)
    assert not calls
    low=Transfer(np.array([a,[0.,2.,2.],[10.,8.,2.],b]),20.)
    result,count,changed=prefer_exterior(low,a,b,dirs,g,1.)
    assert changed and count==1 and exterior_rank(result.points,bounds,1.)==0
    assert not result.points.flags.writeable
    g.validate=lambda *args:False
    assert prefer_exterior(low,a,b,dirs,g,1.)==(low,1,False)
