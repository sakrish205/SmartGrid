"""Complete sampled proximity checks with bounded CPU-parallel KD-tree lookups.

Geometric thresholds and final strict-distance predicates are unchanged. No GPU
or paint-deposition model is implied. Only large batches use multiple CPU cores.
"""
from __future__ import annotations

import os

import numpy as np

_PARALLEL_MIN = 8192
_FALLBACK_BATCH = 64


def _workers(count):
    """Conservative cap to avoid oversubscribing mixed GUI/geometry workers."""
    return min(4, os.cpu_count() or 1) if count >= _PARALLEL_MIN else 1


def compatible_hits(tree, ns, pts, normals, radius, unsigned):
    """Fast 12-neighbour path plus complete exact radius fallback on misses."""
    k=min(12,tree.n)
    # cKDTree's workers process query points in native code. No shared-mesh
    # mutation and no change to nearest-neighbour order or threshold.
    dist,index=tree.query(pts,k=k,distance_upper_bound=radius,workers=_workers(len(pts)))
    dist,index=dist.reshape(len(pts),-1),index.reshape(len(pts),-1)
    safe=np.minimum(index,tree.n-1)
    align=np.einsum('ijk,ik->ij',ns[safe],normals)
    facing=(np.abs(align) if unsigned else align)>.5
    hit=np.any(np.isfinite(dist)&facing,axis=1)
    if tree.n>k:
        unresolved=~hit & np.isfinite(dist[:,-1])
        if np.all(ns == ns[0]) and np.isfinite(ns[0]).all():
            score=np.abs(align[:,0]) if unsigned else align[:,0]
            scale=np.sum(np.abs(normals)*np.abs(ns[0]),axis=1)
            margin=32*np.finfo(float).eps*np.maximum(1.,scale)
            unresolved &= ~(score < .5-margin)
        pending=np.flatnonzero(unresolved)
        # A fixed batch bounds returned-object allocation and avoids thousands
        # of Python->SciPy calls. Every candidate is still checked against
        # the exact strict radius and normal-facing predicates below.
        for start in range(0,len(pending),_FALLBACK_BATCH):
            subset=pending[start:start+_FALLBACK_BATCH]
            neighborhoods=tree.query_ball_point(pts[subset],radius,workers=1)
            for i,neighbor_ids in zip(subset,neighborhoods):
                ids=np.asarray(neighbor_ids,dtype=np.int64)
                if not len(ids):continue
                delta=tree.data[ids]-pts[i]
                near=np.linalg.norm(delta,axis=1)<radius
                a=ns[ids]@normals[i]
                hit[i]=np.any(near & ((np.abs(a) if unsigned else a)>.5))
    return hit
