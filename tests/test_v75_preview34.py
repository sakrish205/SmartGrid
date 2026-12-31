from dataclasses import dataclass, replace
from types import SimpleNamespace

import numpy as np

from app.meshflow.local_recovery import insertion_connections
from app.meshflow.transition_planner import plan_transitions


@dataclass
class Stroke:
    id:int
    points:np.ndarray

class Geometry:
    eps=1e-7
    def __init__(self):self.calls=0
    def exterior_segment(self,a,b,n,c):self.calls+=1;return True

region=SimpleNamespace(primary_direction=np.array([1.,0,0]),spacing_direction=np.array([0.,1,0]))

def verify(g,passes):
    old=plan_transitions(passes,None,region,geometry=g,clearance=.1)
    base=SimpleNamespace(passes=passes,connections=old)
    for slot in range(1,len(passes)):
        p=Stroke(-1,np.array([[slot,.2,2.],[slot,.8,2.]]))
        ordered=[replace(q,id=i) for i,q in enumerate([*passes[:slot],p,*passes[slot:]])]
        expected=plan_transitions(ordered,None,region,geometry=g,clearance=.1)
        actual=insertion_connections(base,ordered,slot,None,region,100.,g,.1)
        assert len(actual)==len(expected)
        for a,b in zip(actual,expected):
            assert (a.id,a.from_pass_id,a.to_pass_id,a.kind,a.process_state)==(b.id,b.from_pass_id,b.to_pass_id,b.kind,b.process_state)
            np.testing.assert_array_equal(a.points,b.points)

def test_exact_equivalence_including_coincident():
    passes=[Stroke(i*3,np.array([[i,0.,2.],[i+1,0.,2.]])) for i in range(8)]
    verify(Geometry(),passes)
    verify(Geometry(),[replace(p,points=p.points+np.array([0,i,0])) for i,p in enumerate(passes)])

def test_only_two_new_transition_queries():
    g=Geometry(); passes=[Stroke(i,np.array([[i,0.,2.],[i,1.,2.]])) for i in range(100)]
    base=SimpleNamespace(passes=passes,connections=plan_transitions(passes,None,region,geometry=g,clearance=.1))
    ordered=[replace(q,id=i) for i,q in enumerate([*passes[:50],Stroke(-1,np.array([[49.5,0.,2.],[49.5,1.,2.]])),*passes[50:]])]
    g.calls=0; insertion_connections(base,ordered,50,None,region,100.,g,.1); assert g.calls==2
    g.calls=0; plan_transitions(ordered,None,region,geometry=g,clearance=.1); assert g.calls==100
