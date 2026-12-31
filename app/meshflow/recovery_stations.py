"""Bounded supplementary stations supported by actual missed surface samples.

This is a proposal heuristic, not a coverage or clearance predicate.
"""
import numpy as np

from .recovery_topology import missed_components


def supported_windows(mesh, face_ids, points, weights, d, s, n, pitch, tried, limit=8):
    if not len(points) or limit <= 0:
        return []
    normals = mesh.face_normals[face_ids]
    # Same unsigned orientation eligibility as the legacy regional witness.
    eligible = (np.abs(normals @ n) > .5) & (weights > 0)
    if not eligible.any():
        return []
    face_ids, points, weights, normals = (a[eligible] for a in (face_ids, points, weights, normals))
    uv = np.column_stack((points @ d, points @ s))
    labels = missed_components(mesh, face_ids)
    bins = np.floor(uv / (pitch * .5)).astype(np.int64)
    _, inv = np.unique(np.column_stack((labels, bins)), axis=0, return_inverse=True)
    # Adaptive-inspired transverse metric, bounded to avoid grazing singularities.
    metric = 1 / np.sqrt(np.maximum(.25, 1 - np.clip(normals @ s, -1, 1)**2))
    mass = np.bincount(inv, weights=weights * metric)
    order = np.argsort(inv, kind='stable')
    offsets = np.r_[0, np.cumsum(np.bincount(inv))]
    result = []
    for k in np.argsort(-mass, kind='stable')[:24]:
        ix = order[offsets[k]:offsets[k+1]]
        v, w = uv[ix], weights[ix]
        sort = np.argsort(v[:,1], kind='stable')
        cumulative = np.cumsum(w[sort])
        lo, hi = float(v[:,0].min()-pitch*.25), float(v[:,0].max()+pitch*.25)
        for q in (.5, .2, .8):
            station = float(v[sort[np.searchsorted(cumulative, q*cumulative[-1])],1])
            if any(abs(station-a)<pitch*.05 and lo<=c and b<=hi for a,b,c in [*tried,*result]):
                continue
            result.append((station,lo,hi))
            if len(result)>=limit:
                return result
    return result
