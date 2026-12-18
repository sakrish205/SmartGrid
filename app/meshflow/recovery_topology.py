"""Rank missed-sample windows without mixing disconnected missed-face patches."""
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components


def missed_components(mesh, face_ids):
    ids, inverse = np.unique(np.asarray(face_ids, dtype=np.int64), return_inverse=True)
    if not len(ids):
        return inverse
    lookup = np.full(len(mesh.faces), -1, dtype=np.int64)
    lookup[ids] = np.arange(len(ids))
    edges = lookup[np.asarray(mesh.face_adjacency, dtype=np.int64).reshape(-1, 2)]
    edges = edges[np.all(edges >= 0, axis=1)]
    graph = coo_matrix((np.ones(len(edges), dtype=bool), (edges[:, 0], edges[:, 1])), shape=(len(ids), len(ids))).tocsr()
    _, labels = connected_components(graph, directed=False)
    return labels[inverse]


def topology_windows(mesh, face_ids, points, weights, d, s, pitch, limit=24):
    if not len(points):
        return []
    uv = np.column_stack((points @ d, points @ s))
    bins = np.floor(uv / (pitch * .5)).astype(np.int64)
    labels = missed_components(mesh, face_ids)
    _, inv = np.unique(np.column_stack((labels, bins)), axis=0, return_inverse=True)
    mass = np.bincount(inv, weights=weights)
    result = []
    order = np.argsort(inv, kind='stable')
    offsets = np.r_[0, np.cumsum(np.bincount(inv))]
    for k in np.argsort(-mass, kind='stable')[:limit]:
        ix = order[offsets[k]:offsets[k+1]]
        v, w = uv[ix], weights[ix]
        result.append((float(np.average(v[:, 1], weights=w)), float(v[:, 0].min()-pitch*.25), float(v[:, 0].max()+pitch*.25)))
    return result
