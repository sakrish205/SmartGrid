import numpy as np

from app.meshflow.local_recovery import clip_pieces


def test_reversing_chain_preserves_intervals():
    chain=np.array([[0.,0,0],[5,0,1],[3,0,2],[9,0,3]])
    pieces=clip_pieces(chain,np.array([1.,0,0]),2,8,1e-8)
    assert len(pieces)==3
    for part in pieces:
        assert np.all(np.diff(part[:,0])>0)
        assert part[:,0].min()>=2 and part[:,0].max()<=8


def test_disjoint_chain():
    assert not clip_pieces(np.array([[0.,0,0],[1,0,0]]),np.array([1.,0,0]),2,3,1e-8)


def test_reversed_chain():
    pieces=clip_pieces(np.array([[8.,0,0],[2,0,0]]),np.array([1.,0,0]),3,7,1e-8)
    np.testing.assert_allclose(pieces[0],[[3,0,0],[7,0,0]])
