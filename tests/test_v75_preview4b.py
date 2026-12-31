"""Preview.4B exact layout equivalence and safe cache tests."""
from dataclasses import replace

import numpy as np
import pytest

from app.factory.layout import (
    LayoutConfig,
    _grid_plan_cached,
    _grid_plan_uncached,
    clearance_violations,
    grid_plan,
)


def identical(a,b):
    np.testing.assert_array_equal(a.centres,b.centres)
    assert (a.columns,a.rows,a.extent,a.gaps,a.order,a.score)==(b.columns,b.rows,b.extent,b.gaps,b.order,b.score)


@pytest.mark.parametrize('n',[1,2,8,32,128,257])
def test_original_equivalence_across_batches(n):
    rng=np.random.default_rng(813+n)
    sizes=rng.uniform(20,1300,(n,2))
    for c in [LayoutConfig(gap_x=100.,gap_y=130.),LayoutConfig(columns=min(3,n),gap_x=75.,gap_y=50.)]:
        identical(grid_plan(sizes,c),_grid_plan_uncached(sizes,c))
        identical(grid_plan(sizes,c),_grid_plan_uncached(sizes,c))


def test_mutating_return_does_not_modify_cache():
    sizes=np.array([[10.,20.],[30.,20.],[12.,7.]])
    first=grid_plan(sizes)
    original=first.centres.copy();first.centres[:]=1e9
    other=grid_plan(sizes)
    np.testing.assert_array_equal(other.centres,original)
    assert not np.shares_memory(first.centres,other.centres)


def test_exact_geometry_and_configuration_cache_keys():
    sizes=np.array([[150.,120.],[100.,40.],[50.,200.]])
    options=[LayoutConfig(), LayoutConfig(gap_x=5.), LayoutConfig(gap_x=5.,gap_y=6.),LayoutConfig(aspect=1.3),LayoutConfig(balance=.1),LayoutConfig(columns=2),LayoutConfig(floor_x=1000.,floor_y=1000.,edge=1.)]
    for cfg in options:
        identical(grid_plan(sizes,cfg),_grid_plan_uncached(sizes,cfg))
    sizes[0,0]+=1e-9
    identical(grid_plan(sizes),_grid_plan_uncached(sizes))


def test_identical_footprints_different_instances_not_aliased():
    first=np.array([[200.,40.],[20.,40.],[300.,100.]])
    second=first.copy()
    p=grid_plan(first);q=grid_plan(second)
    identical(p,q)
    q.centres[0,0]+=999.
    identical(grid_plan(first),_grid_plan_uncached(first))


def test_invalid_inputs_preserved():
    for sizes,config in [([],LayoutConfig()),([[1.,-1.]],LayoutConfig()),([[1.,2.]],LayoutConfig(columns=2)),([[1.,float('nan')]],LayoutConfig()),([[1.,2.]],LayoutConfig(gap_x=-1.))]:
        with pytest.raises(ValueError):grid_plan(sizes,config)


def test_fixed_floor_feasibility_unchanged():
    sizes=np.array([[600.,500.],[400.,400.],[250.,200.]])
    cfg=LayoutConfig(floor_x=1200.,floor_y=1100.,gap_x=20.,gap_y=20.,edge=10.)
    identical(grid_plan(sizes,cfg),_grid_plan_uncached(sizes,cfg))
    with pytest.raises(ValueError):grid_plan(sizes,replace(cfg,floor_x=200.,floor_y=200.))


def test_cache_is_bounded_and_clearance_unchanged():
    _grid_plan_cached.cache_clear()
    for j in range(20):
        sizes=np.array([[float(20+j),31.],[41.,50.],[24.,35.]])
        result=grid_plan(sizes)
        lo=result.centres-sizes/2;hi=result.centres+sizes/2
        assert not clearance_violations([(str(i),lo[i],hi[i]) for i in range(3)],result.gaps)
    assert _grid_plan_cached.cache_info().currsize<=12
