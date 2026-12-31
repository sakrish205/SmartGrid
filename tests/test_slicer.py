"""Tests for trimesh plane intersection + region filtering."""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from app.mesh.preprocessor import preprocess
from app.mesh.regions import classify_regions
from app.path.slicer import compute_slice_config, slice_region


def test_slice_returns_none_when_plane_misses(unit_box_mesh):
    data = preprocess(unit_box_mesh, "test")
    regions = classify_regions(data)
    top_faces = regions.get('TOP', np.array([]))
    # Plane far above the box — should miss entirely
    result = slice_region(
        unit_box_mesh, top_faces,
        plane_normal=np.array([0, 0, 1.0]),
        plane_origin=np.array([0, 0, 100.0]),
    )
    assert result is None or len(result) == 0


def test_slice_config_top_region(unit_box_mesh):
    data = preprocess(unit_box_mesh, "test", up_axis=2)
    cfg = compute_slice_config('TOP', up_axis=2)
    # fwd_axis = (up_axis + 1) % 3 = (2+1)%3 = 0 — TOP slices along fwd axis
    assert cfg['slice_axis'] == 0
    assert cfg['plane_normal'][0] == 1.0
