"""V7.5 Preview.6A: conservative, source-face-preserving region partition.

This module proposes only connected-component subdivisions of already selected
regions. It does not select new paintable faces, repair topology, modify the
mesh, or certify spray motion. The existing global planner and coverage gate
remain authoritative; a partition is always optional.
"""
from __future__ import annotations

from copy import copy
from dataclasses import dataclass

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components


@dataclass(frozen=True)
class PartitionReport:
    input_regions: int
    proposed_regions: int
    split_regions: tuple[str, ...]
    reason: str


def split_disconnected_regions(mesh, regions, *, min_component_faces=32,
                               max_region_parts=6, max_mesh_faces=350_000):
    """Return proposed regions and an auditable report without changing inputs.

    Only multi-component *existing* face masks may be split. Every selected
    triangle belongs to exactly one output region. Components smaller than the
    threshold, unsafe IDs, excessive complexity, or overlapping masks cause a
    complete fallback to the original set rather than partial painting.
    """
    original = list(regions)
    nfaces = len(mesh.faces)
    if nfaces > max_mesh_faces or len(original) > max_region_parts:
        return original, PartitionReport(len(original), len(original), (), 'bounded complexity fallback')
    if not original or min_component_faces < 1 or max_region_parts < 1:
        return original, PartitionReport(len(original), len(original), (), 'no eligible partition')
    seen = np.zeros(nfaces, dtype=bool)
    masks = []
    for region in original:
        raw = np.asarray(region.face_indices)
        if raw.ndim != 1 or not np.issubdtype(raw.dtype, np.integer):
            return original, PartitionReport(len(original), len(original), (), 'invalid selected face IDs')
        ids = np.asarray(raw, dtype=np.intp)
        if len(ids) == 0 or np.any(ids < 0) or np.any(ids >= nfaces) or len(np.unique(ids)) != len(ids) or np.any(seen[ids]):
            return original, PartitionReport(len(original), len(original), (), 'overlap, empty or invalid face mask')
        seen[ids] = True
        masks.append(ids)
    if not hasattr(mesh, 'face_adjacency'):
        return original, PartitionReport(len(original), len(original), (), 'mesh adjacency unavailable')
    adjacency = np.asarray(mesh.face_adjacency, dtype=np.intp)
    if adjacency.size == 0:
        return original, PartitionReport(len(original), len(original), (), 'no adjacency graph')
    if adjacency.ndim != 2 or adjacency.shape[1] != 2 or np.any(adjacency < 0) or np.any(adjacency >= nfaces):
        return original, PartitionReport(len(original), len(original), (), 'invalid adjacency graph')
    # One global selected-face graph; original region ownership is never merged.
    ownership = np.full(nfaces, -1, dtype=np.intp)
    for i, ids in enumerate(masks):
        ownership[ids] = i
    eligible = (ownership[adjacency[:, 0]] >= 0) & (ownership[adjacency[:, 0]] == ownership[adjacency[:, 1]])
    edges = adjacency[eligible]
    vertices = np.flatnonzero(seen)
    local_index = np.full(nfaces, -1, dtype=np.intp)
    local_index[vertices] = np.arange(len(vertices))
    if len(edges):
        a = local_index[edges[:, 0]]
        b = local_index[edges[:, 1]]
        graph = coo_matrix((np.ones(2 * len(a), dtype=np.bool_),
            (np.r_[a, b], np.r_[b, a])), shape=(len(vertices), len(vertices))).tocsr()
        _, labels = connected_components(graph, directed=False, return_labels=True)
    else:
        labels = np.arange(len(vertices), dtype=np.intp)
    output = []
    split_names = []
    for region_index, (region, ids) in enumerate(zip(original, masks)):
        codes = labels[local_index[ids]]
        parts = [np.sort(ids[codes == code]) for code in np.unique(codes)]
        if len(parts) < 2 or any(len(part) < min_component_faces for part in parts):
            output.append(region)
            continue
        if len(output) + len(parts) + (len(original) - region_index - 1) > max_region_parts:
            return original, PartitionReport(len(original), len(original), (), 'partition count budget exceeded')
        for index, part in enumerate(sorted(parts, key=lambda x: int(x[0])), 1):
            candidate = copy(region)
            candidate.region_id = f'{region.region_id}__part{index:02d}'
            candidate.face_indices = part
            candidate.confidence_reasons = list(region.confidence_reasons) + [
                f'Preview.6A: disconnected component {index}/{len(parts)}; original region {region.region_id}']
            output.append(candidate)
        split_names.append(str(region.region_id))
    # Assert exact preservation independently of graph labels and scheduling.
    before = np.sort(np.concatenate(masks))
    after = np.sort(np.concatenate([np.asarray(r.face_indices, dtype=np.intp) for r in output]))
    if not np.array_equal(before, after):
        raise AssertionError('Preview.6A region partition changed selected source faces')
    return output, PartitionReport(len(original), len(output), tuple(split_names),
        'source faces preserved; candidate still requires global safety/coverage gates')
