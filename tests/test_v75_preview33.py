from types import SimpleNamespace

import numpy as np

from app.meshflow.local_recovery import insertion_slots


def stroke(a,b):
    return SimpleNamespace(points=np.array([a,b],float))

def test_insertion_prefers_nearby_gap():
    passes=[stroke([0,0,0],[1,0,0]),stroke([2,0,0],[3,0,0]),stroke([100,0,0],[101,0,0])]
    assert insertion_slots(passes,stroke([1.2,0,0],[1.8,0,0]))[0]==1

def test_insertion_preserves_ends():
    p=stroke([0,0,0],[1,0,0])
    assert insertion_slots([p],p)==[]
    assert insertion_slots([p,p,p],p)==[1,2]
