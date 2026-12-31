"""Preview.6D: exact coverage witness equivalence, plus CPU scheduling guards."""
import importlib.util
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial import cKDTree

from app.path.coverage_candidates import _workers, compatible_hits


def exact_reference(tree, ns, pts, normals, radius, unsigned):
    result = []
    for q, n in zip(pts, normals):
        ids = np.asarray(tree.query_ball_point(q, radius), dtype=np.int64)
        if not len(ids):
            result.append(False)
            continue
        near = np.linalg.norm(tree.data[ids] - q, axis=1) < radius
        dot = ns[ids] @ n
        result.append(bool(np.any(near & ((np.abs(dot) if unsigned else dot) > .5))))
    return np.asarray(result, dtype=bool)


@pytest.mark.parametrize('unsigned', [False, True])
@pytest.mark.parametrize('constant_normal', [False, True])
@pytest.mark.parametrize('count', [1, 25, 256, 1000])
def test_compatible_hits_equal_exhaustive_radius(unsigned, constant_normal, count):
    rng = np.random.default_rng(55 + count)
    xyz = rng.uniform(-10, 10, (500, 3))
    ns = rng.normal(size=(500, 3))
    ns /= np.linalg.norm(ns, axis=1)[:, None]
    if constant_normal:
        ns[:] = [0, 0, 1]
    pts = rng.uniform(-10, 10, (count, 3))
    normals = rng.normal(size=(count, 3))
    normals /= np.linalg.norm(normals, axis=1)[:, None]
    tree = cKDTree(xyz)
    expect = exact_reference(tree, ns, pts, normals, 4.4, unsigned)
    assert np.array_equal(compatible_hits(tree, ns, pts, normals, 4.4, unsigned), expect)


def test_large_cpu_workers_cap():
    assert _workers(100) == 1
    assert _workers(8192) in (1, 2, 3, 4)


def test_strict_radius_boundary():
    xyz = np.array([[0., 0., 0.], [1., 0., 0.]] + [[100.+i, 0., 0.] for i in range(20)])
    ns = np.tile([0., 0., 1.], (len(xyz), 1))
    pts = np.array([[2., 0., 0.], [1.999999, 0., 0.]])
    normals = np.tile([0., 0., 1.], (2, 1))
    tree = cKDTree(xyz)
    assert np.array_equal(compatible_hits(tree, ns, pts, normals, 1., False), [False, True])
