"""Complete the existing sampled proximity predicate for dense track samples.
No change to footprint radius or orientation threshold; no deposition model.
"""
import numpy as np


def compatible_hits(tree, ns, pts, normals, radius, unsigned):
    """Fast 12-neighbour path plus bounded exact radius fallback for saturated misses."""
    k=min(12,tree.n)
    dist,index=tree.query(pts,k=k,distance_upper_bound=radius)
    dist,index=dist.reshape(len(pts),-1),index.reshape(len(pts),-1)
    safe=np.minimum(index,tree.n-1)
    align=np.einsum('ijk,ik->ij',ns[safe],normals)
    facing=(np.abs(align) if unsigned else align)>.5
    hit=np.any(np.isfinite(dist)&facing,axis=1)
    if tree.n>k:
        unresolved=~hit & np.isfinite(dist[:,-1])
        # Fixed regional spray directions are common in Mesh Flow and Adaptive.
        # All neighbours then have identical orientation. A radius search
        # cannot rescue a clearly incompatible normal. Near the threshold,
        # retain the original fallback to avoid floating-point boundary changes.
        if np.all(ns == ns[0]) and np.isfinite(ns[0]).all():
            score=np.abs(align[:,0]) if unsigned else align[:,0]
            scale=np.sum(np.abs(normals)*np.abs(ns[0]),axis=1)
            margin=32*np.finfo(float).eps*np.maximum(1.,scale)
            unresolved &= ~(score < .5-margin)
        pending=np.flatnonzero(unresolved)
        # Per-query fallback bounds transient memory, even for a dense track.
        for i in pending:
            ids=np.asarray(tree.query_ball_point(pts[i],radius),dtype=np.int64)
            if not len(ids):continue
            delta=tree.data[ids]-pts[i]
            # Preserve the strict distance_upper_bound semantics of query().
            near=np.linalg.norm(delta,axis=1)<radius
            a=ns[ids]@normals[i]
            hit[i]=np.any(near & ((np.abs(a) if unsigned else a)>.5))
    return hit
