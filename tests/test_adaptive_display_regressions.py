"""Headless checks for Adaptive markers and VTK mesh representations."""
import numpy as np
import pytest
from vtkmodules.vtkRenderingCore import vtkActor

from app.ui.mesh_display_helpers import (
    adaptive_marker_points,
    apply_mesh_style,
    grid_sample_counts,
)


@pytest.mark.parametrize('direction', ['horizontal', 'vertical'])
def test_isolated_sample_is_not_a_route_marker(direction):
    grid = np.array([[[0,0,0], [1,0,0], [2,0,0]],
                     [[0,1,0], [np.nan]*3, [np.nan]*3]])
    accepted = grid[0].copy()
    if direction == 'vertical':
        grid = grid.transpose(1,0,2)
    assert grid_sample_counts(grid, direction) == dict(valid=4, invalid=2, isolated=1)
    assert len(adaptive_marker_points(grid)) == 4  # Original preview unchanged
    np.testing.assert_array_equal(adaptive_marker_points(grid, accepted), accepted)
    assert adaptive_marker_points(grid, np.empty((0,3))).shape == (0,3)


@pytest.mark.parametrize('pitch', [50,100,150,200])
@pytest.mark.parametrize('direction', ['horizontal','vertical'])
def test_real_generator_markers_match_accepted_passes(pitch,direction):
    import trimesh

    from app.path.adaptive_refinement import generate_improved_adaptive_route
    mesh = trimesh.creation.box(extents=[400,400,400])
    ids = np.flatnonzero(mesh.face_normals[:,0] > .9)
    route, grid = generate_improved_adaptive_route('FRONT',ids,mesh,2,pitch,
                      standoff_mm=20,waypoint_spacing_mm=30,direction=direction)
    accepted = np.vstack([p.points for p in route.passes])
    np.testing.assert_array_equal(adaptive_marker_points(grid,accepted),accepted)
    assert grid_sample_counts(grid,direction)['isolated'] == 0
    assert all(len(p.points)>=2 for p in route.passes)


def test_style_changes_preserve_actor_color_opacity_and_picking():
    actor = vtkActor()
    prop = actor.GetProperty()
    prop.SetColor(.1,.2,.3); prop.SetOpacity(.35); actor.SetPickable(False)
    for mode, representation, edges in [('wireframe',1,False),('edges',2,True),
                                          ('solid',2,False),('wireframe',1,False)]:
        apply_mesh_style(actor,mode)
        assert prop.GetRepresentation() == representation
        assert bool(prop.GetEdgeVisibility()) == edges
        assert prop.GetColor() == pytest.approx((.1,.2,.3))
        assert prop.GetOpacity() == pytest.approx(.35)
        assert not actor.GetPickable()


def test_pitch_dependent_singleton_on_visible_disconnected_surface():
    """Reproduce the display symptom without assuming the user's mesh is thin."""
    import trimesh

    from app.path.adaptive_refinement import generate_improved_adaptive_route
    def plate(y0,y1,z0,z1):
        return trimesh.Trimesh(vertices=[[0,y0,z0],[0,y1,z0],[0,y1,z1],[0,y0,z1]],
                               faces=[[0,1,2],[0,2,3]],process=False)
    mesh=trimesh.util.concatenate([plate(0,400,0,200),plate(90,110,210,300)])
    ids=np.arange(len(mesh.faces))
    for pitch,expected in [(100,1),(200,0)]:
        route,grid=generate_improved_adaptive_route('FRONT',ids,mesh,2,pitch,standoff_mm=20)
        counts=grid_sample_counts(grid,'horizontal')
        assert counts['isolated']==expected
        assert sum(route._adaptive_sample_rejections.values())==counts['invalid']
        assert route._adaptive_sample_rejections['no_hit']==counts['invalid']
        accepted=np.vstack([p.points for p in route.passes])
        assert route._adaptive_recovery['isolated'] == expected
        assert route._adaptive_recovery['recovered'] == expected
        assert route._adaptive_recovery['unresolved'] == 0
        if expected:
            singleton = grid[np.isfinite(grid).all(axis=2) & (grid[:,:,2]>200)][0]
            assert np.isfinite(singleton).all()
            # A recovered sample must be on the spray trajectory, not necessarily
            # a programmed waypoint after geometry-based simplification.
            def contains_sample(p):
                a,b=p.points[:-1],p.points[1:]
                v=b-a
                t=np.clip(np.sum((singleton-a)*v,axis=1)/np.sum(v*v,axis=1),0,1)
                return np.any(np.linalg.norm(a+t[:,None]*v-singleton,axis=1)<1e-7)
            assert any(contains_sample(p) for p in route.passes)
            recovered = [p for p in route.passes if np.all(p.points[:,2]>200)]
            assert recovered and all(len(p.points)>=2 for p in recovered)
            assert all(np.all((p.points[:,1]>=90-1e-7)&(p.points[:,1]<=110+1e-7)) for p in recovered)
