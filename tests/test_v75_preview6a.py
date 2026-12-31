"""Preview.6A: source-face ownership, partition and fallback tests."""
from types import SimpleNamespace

import numpy as np

from app.path.region_partition import split_disconnected_regions


def mesh(n, edges):
    return SimpleNamespace(faces=np.zeros((n, 3), dtype=np.intp),
                           face_adjacency=np.asarray(edges, dtype=np.intp).reshape(-1, 2))


def region(label, faces):
    return SimpleNamespace(region_id=label, face_indices=np.asarray(faces, dtype=np.intp),
                           confidence_reasons=['original side'], _meshflow_named_region=True)


def test_split_two_disconnected_eligible_islands():
    src = region('FRONT', range(8))
    surface = mesh(8, [(0, 1), (1, 2), (2, 3), (4, 5), (5, 6), (6, 7)])
    out, report = split_disconnected_regions(surface, [src], min_component_faces=3)
    assert [r.region_id for r in out] == ['FRONT__part01', 'FRONT__part02']
    assert [r.face_indices.tolist() for r in out] == [[0, 1, 2, 3], [4, 5, 6, 7]]
    assert report.split_regions == ('FRONT',)
    assert src.region_id == 'FRONT'
    assert src.face_indices.tolist() == list(range(8))
    assert out[0].confidence_reasons != src.confidence_reasons


def test_fully_connected_region_preserved():
    surface = mesh(5, [(0, 1), (1, 2), (2, 3), (3, 4)])
    src = region('FRONT', range(5))
    out, report = split_disconnected_regions(surface, [src], min_component_faces=2)
    assert out[0] is src and not report.split_regions


def test_tiny_detached_fragment_preserves_original():
    surface = mesh(6, [(0, 1), (1, 2), (2, 3), (3, 4)])
    src = region('FRONT', range(6))
    out, report = split_disconnected_regions(surface, [src], min_component_faces=2)
    assert out == [src] and not report.split_regions


def test_two_named_regions_do_not_merge_or_lose_faces():
    surface = mesh(8, [(0, 1), (1, 2), (2, 3), (3, 4), (4, 5), (5, 6), (6, 7)])
    a, b = region('FRONT', range(4)), region('LEFT', range(4, 8))
    out, report = split_disconnected_regions(surface, [a, b], min_component_faces=2)
    assert out == [a, b] and report.proposed_regions == 2


def test_reject_overlaps_without_modifications():
    surface = mesh(6, [(i, i + 1) for i in range(5)])
    a, b = region('FRONT', [0, 1, 2]), region('LEFT', [2, 3, 4])
    out, report = split_disconnected_regions(surface, [a, b], min_component_faces=2)
    assert out == [a, b] and 'overlap' in report.reason


def test_budget_guard_is_all_or_nothing():
    surface = mesh(8, [(0, 1), (2, 3), (4, 5), (6, 7)])
    src = region('FRONT', range(8))
    out, report = split_disconnected_regions(surface, [src], min_component_faces=2, max_region_parts=3)
    assert out == [src] and 'budget' in report.reason


def test_invalid_mask_fails_closed():
    surface = mesh(3, [(0, 1), (1, 2)])
    src = region('FRONT', [0, 1, 9])
    out, report = split_disconnected_regions(surface, [src], min_component_faces=1)
    assert out == [src] and 'invalid' in report.reason


def test_no_adjacency_fallback():
    surface = mesh(4, [])
    src = region('FRONT', range(4))
    out, report = split_disconnected_regions(surface, [src], min_component_faces=1)
    assert out == [src] and 'adjacency' in report.reason


def test_complexity_guard_fallback():
    surface = mesh(5, [(0, 1)])
    src = region('FRONT', range(5))
    out, report = split_disconnected_regions(surface, [src], max_mesh_faces=4)
    assert out == [src] and 'bounded' in report.reason
