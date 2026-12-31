"""Exact shared VTK evidence for sequential Conform generation.

The existing generation-local bounded cache owns all evidence. No rounded
coordinates, cross-generation reuse, or changes to acceptance predicates.
"""
import numpy as np

from app.path.generation_cache import cached_query


@cached_query
def closest_evidence(locator, p):
    c = locator.core
    x = [0., 0., 0.]
    cid, sub, d2 = c.mutable(-1), c.mutable(0), c.mutable(0.)
    locator.loc.FindClosestPoint(p, x, locator.cell, cid, sub, d2)
    return np.asarray(x), int(cid), np.sqrt(max(0., float(d2)))


@cached_query
def directional_evidence(locator, p, n, h, tol):
    c = locator.core
    t, sub, cid = c.mutable(0.), c.mutable(0), c.mutable(-1)
    x = [0., 0., 0.]; pc = [0., 0., 0.]
    ok = locator.loc.IntersectWithLine(p, p-n*(h+tol+1e-6), 1e-8,
                                      t, x, pc, sub, cid, locator.cell)
    if not ok:
        return None
    q = np.asarray(x)
    return q, int(cid), abs(np.linalg.norm(q-p)-h)
