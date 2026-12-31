"""Unit tests for the Export Mesh mode (app/export/mesh_export.py)."""
from __future__ import annotations

import numpy as np
import pytest
import trimesh

from app.export.mesh_export import export_route_mesh
from app.path.path_model import Connection, PaintPass, PaintRoute


@pytest.fixture
def sample_route() -> list[PaintRoute]:
    """Synthetic route with 2 passes and 1 connection."""
    p1_pts = np.array([
        [100.0, 200.0, 300.0],
        [150.0, 200.0, 300.0],
        [200.0, 200.0, 300.0],
    ])
    p2_pts = np.array([
        [200.0, 250.0, 300.0],
        [150.0, 250.0, 300.0],
        [100.0, 250.0, 300.0],
    ])
    conn_pts = np.array([
        [200.0, 200.0, 350.0],
        [200.0, 250.0, 350.0],
    ])

    route = PaintRoute(
        region_id='FRONT',
        passes=[
            PaintPass(id=0, region_id='FRONT', direction='horizontal', points=p1_pts,
                      is_forward=True, sub_index=0, slice_position=100.0),
            PaintPass(id=1, region_id='FRONT', direction='horizontal', points=p2_pts,
                      is_forward=False, sub_index=0, slice_position=150.0),
        ],
        connections=[
            Connection(id=0, from_pass_id=0, to_pass_id=1, points=conn_pts, is_air_move=True),
        ],
        unit='mm',
        spacing_mm=50.0,
        total_passes=2,
        total_length_mm=200.0,
        spray_normal=np.array([0.0, 0.0, 1.0]),
    )
    return [route]


def test_export_route_mesh_writes_stl(tmp_path, sample_route):
    out = tmp_path / "toolpath.stl"
    export_route_mesh(sample_route, str(out))

    assert out.exists()
    mesh = trimesh.load(str(out))
    assert len(mesh.faces) > 0
    assert mesh.is_watertight


def test_export_route_mesh_raises_on_empty_routes():
    with pytest.raises(ValueError):
        export_route_mesh([], "unused.stl")


def test_stl_has_thin_paths_and_original_waypoint_markers(tmp_path, sample_route):
    out = tmp_path / 'spray.stl'
    export_route_mesh(sample_route, str(out))
    mesh = trimesh.load(str(out))
    parts = mesh.split(only_watertight=False)
    # Six markers and four independent cylinder segments, no connectors.
    assert len(parts) == 10
    markers = [part for part in parts if np.allclose(part.extents, 6.0, atol=1e-4)]
    tubes = [part for part in parts if part not in markers]
    assert len(markers) == 6 and len(tubes) == 4
    expected = sorted(tuple(p) for route in sample_route for lane in route.passes for p in lane.points)
    actual = sorted(tuple(np.round(part.bounds.mean(axis=0), 4)) for part in markers)
    assert actual == expected
    for tube in tubes:
        assert np.allclose(sorted(tube.extents)[:2], [3.0, 3.0], atol=1e-4)
    assert mesh.bounds[1, 2] == pytest.approx(303.0)


def test_stl_skips_explicit_non_spray_pass_and_preserves_single_point(tmp_path, sample_route):
    from app.path.path_model import ProcessState
    route = sample_route[0]
    route.passes[0].points = np.array([[10., 20., 30.]])
    route.passes[1].process_state = ProcessState(gun_on=False)
    out = tmp_path / 'single.stl'
    export_route_mesh(sample_route, str(out))
    mesh = trimesh.load(str(out))
    assert np.allclose(mesh.bounds.mean(axis=0), [10., 20., 30.])
    assert np.allclose(mesh.extents, 6.)


def test_stl_coincident_waypoints_do_not_create_duplicate_geometry(tmp_path, sample_route):
    route = sample_route[0]
    route.passes = route.passes[:1]
    route.passes[0].points = np.array([[0., 0., 0.], [0., 0., 0.], [10., 0., 0.]])
    out = tmp_path / 'duplicate.stl'
    export_route_mesh(sample_route, str(out))
    parts = trimesh.load(str(out)).split(only_watertight=False)
    assert len(parts) == 3


def test_stl_rejects_invalid_waypoints(tmp_path, sample_route):
    sample_route[0].passes[0].points[0, 0] = np.nan
    out = tmp_path / 'invalid.stl'
    with pytest.raises(ValueError, match='finite XYZ'):
        export_route_mesh(sample_route, str(out))
    assert not out.exists()


def test_stl_custom_diameters(tmp_path, sample_route):
    out = tmp_path / 'custom.stl'
    export_route_mesh(sample_route, str(out), tube_radius_mm=0.4, waypoint_radius_mm=2.0)
    parts = trimesh.load(str(out)).split(only_watertight=False)
    assert len(parts) == 10
    markers = [p for p in parts if np.allclose(p.extents, 4.0, atol=1e-4)]
    assert len(markers) == 6
    for p in parts:
        if p not in markers:
            assert np.allclose(sorted(p.extents)[:2], [0.8, 0.8], atol=1e-4)


@pytest.mark.parametrize('representation', ['path', 'waypoints'])
def test_stl_representation(tmp_path, sample_route, representation):
    out = tmp_path / 'representation.stl'
    export_route_mesh(sample_route, str(out), representation=representation)
    mesh = trimesh.load(str(out))
    assert mesh.bounds[1, 2] < 310  # excludes connector-only points at z=350
    if representation == 'waypoints':
        assert len(mesh.split(only_watertight=False)) == 6
    else:
        assert np.isclose(mesh.extents[2], 3.0)


@pytest.mark.parametrize('kwargs', [dict(tube_radius_mm=0), dict(waypoint_radius_mm=-1),
                                     dict(waypoint_radius_mm=float('nan')), dict(representation='invalid')])
def test_stl_invalid_settings(tmp_path, sample_route, kwargs):
    out = tmp_path / 'invalid_settings.stl'
    with pytest.raises(ValueError):
        export_route_mesh(sample_route, str(out), **kwargs)
    assert not out.exists()
