import numpy as np
from scipy.sparse import csr_matrix

from app.animation.demo_surface import fill_swept_gaps


def test_swept_gap_is_bounded_and_blocked():
    graph=csr_matrix(np.eye(7,k=1)+np.eye(7,k=-1))
    centres=np.column_stack((np.arange(7),np.zeros((7,2))))
    normals=np.tile([0.,0.,1.],(7,1)); seeds=np.arange(7)==0
    blocked=np.arange(7)==3
    result=fill_swept_gaps(graph,np.arange(7),centres,normals,np.zeros(7),seeds,blocked)
    assert result.tolist()==[True,True,True,False,False,False,False]

def test_swept_gap_side_guard():
    graph=csr_matrix([[0,1],[1,0]])
    result=fill_swept_gaps(graph,np.arange(2),np.array([[0,0,0],[1,0,0]]),np.array([[0,0,1],[0,0,1.]]),np.array([0,1]),np.array([True,False]),np.zeros(2,bool))
    assert result.tolist()==[True,False]
