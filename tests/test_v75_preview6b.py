"""Preview.6B bounded, verified, exact-endpoint transition selection."""
import numpy as np
import pytest

from app.meshflow.verified_region_order import choose_verified_transfer


def path(start, end, *via):
    pts = np.asarray([start, *via, end], dtype=float)
    return pts, [np.array([0., 0., 1.])] * (len(pts) - 1)


def test_better_verified_transfer_selected_over_nearer_endpoint():
    s = [0., 0., 0.]
    ends = [[1., 0., 0.], [2., 0., 0.]]
    seen = []
    def verify(k):
        seen.append(k)
        if k == 0:
            return path(s, ends[k], [0., 10., 0.], [1., 10., 0.])
        return path(s, ends[k])
    index, segment, info = choose_verified_transfer(s, ends, verify)
    assert seen == [0, 1]
    assert index == 1 and len(segment[0]) == 2
    assert info['improvement_mm'] >= 19.


def test_keep_nearest_when_alternative_is_not_better():
    s = [0., 0., 0.]
    ends = [[1., 0., 0.], [2., 0., 0.]]
    seen = []
    def verify(k):
        seen.append(k)
        return path(s, ends[k])
    index, _, info = choose_verified_transfer(s, ends, verify)
    assert index == 0 and seen == [0]
    assert info['improvement_mm'] == 0.


def test_fallback_searches_all_when_nearest_is_unsafe():
    s = [0., 0., 0.]
    ends = [[1., 0., 0.], [2., 0., 0.], [3., 0., 0.]]
    def verify(k):
        if k < 2:raise ValueError('blocked')
        return path(s, ends[k])
    k, _, info = choose_verified_transfer(s, ends, verify)
    assert k == 2 and info['rejected_attempts'] == 2


def test_no_safe_transfer_fails_closed():
    with pytest.raises(ValueError, match='no safe transfer'):
        choose_verified_transfer([0,0,0], [[1,0,0]], lambda k: (_ for _ in ()).throw(ValueError('unsafe')))


def test_bounded_extra_search_and_stable_ties():
    s=[0.,0.,0.]
    ends=[[1.,0.,0.],[2.,0.,0.],[3.,0.,0.],[4.,0.,0.]]
    seen=[]
    def verify(k):
        seen.append(k)
        if k == 0:return path(s, ends[k], [0., 50., 0.], [1., 50., 0.])
        return path(s, ends[k])
    index, _, _=choose_verified_transfer(s,ends,verify,max_extra=1)
    assert index == 1 and seen == [0,1]


def test_reject_malformed_unverified_candidate():
    s=[0.,0.,0.]
    ends=[[1.,0.,0.],[2.,0.,0.]]
    def verify(k):
        if k == 0:return np.array([[9.,0.,0.],[1.,0.,0.]]),[np.array([0.,0.,1.])]
        return path(s, ends[k])
    k,_,info=choose_verified_transfer(s,ends,verify)
    assert k == 1 and info['rejected_attempts'] == 1


def test_same_point_requires_no_connector():
    k,seg,info=choose_verified_transfer([0,0,0],[[0,0,0.],[1,0,0]],lambda k:None if k==0 else path([0,0,0],[1,0,0]))
    assert k==0 and seg is None and info['selected_transfer_mm']==0.


def test_invalid_arguments_fail_closed():
    with pytest.raises(ValueError):choose_verified_transfer([float('nan'),0,0],[[1,0,0]],lambda k:None)
    with pytest.raises(ValueError):choose_verified_transfer([0,0,0],[[1,0,0]],lambda k:None,max_extra=-1)
