import itertools

import numpy as np

from app.ui.view_cube_geometry import camera_basis, orientation, tiles


def test_all_26_targets_and_orthogonal_view_up():
    expected = set(itertools.product((-1,0,1), repeat=3)) - {(0,0,0)}
    actual = set()
    for target in expected:
        d, up = orientation(target)
        assert np.isclose(np.linalg.norm(d), 1)
        assert np.isclose(np.linalg.norm(up), 1)
        assert abs(d @ up) < 1e-12
        actual.update(t[0] for t in tiles(d,up))
    assert actual == expected


def test_face_labels_match_workpiece_convention():
    from app.ui.view_cube_geometry import region_target
    for up_axis in range(3):
        for name, axis, sign in [('TOP',up_axis,1),('BOTTOM',up_axis,-1),
            ('FRONT',(up_axis+1)%3,1),('REAR',(up_axis+1)%3,-1),
            ('RIGHT',(up_axis+2)%3,1),('LEFT',(up_axis+2)%3,-1)]:
            target = tuple(sign if i == axis else 0 for i in range(3))
            assert region_target(name,up_axis) == target
            d, up = orientation(target,up_axis)
            visible = tiles(d,up,up_axis,True)
            assert len(visible) == 9
            assert all(t[4] == name for t in visible)
            assert [(t[0],t[2]) for t in visible if t[2]] == [(target,name)]


def test_camera_basis_does_not_mutate_input():
    d = np.array([2.,3.,4.]); old = d.copy()
    right, up, direction = camera_basis(d, (0,0,1))
    assert np.array_equal(d,old)
    basis = np.array([right,up,direction])
    assert np.allclose(basis @ basis.T,np.eye(3))


def test_home_shows_top_left_front_for_all_up_axes():
    from app.ui.view_cube_geometry import home_target
    for axis in range(3):
        d, up = orientation(home_target(axis), axis)
        faces = {label: np.mean(points, axis=0) for _, points, label, _ in tiles(d, up, axis) if label}
        assert set(faces) == {"TOP", "LEFT", "FRONT"}
        assert faces["LEFT"][0] < faces["FRONT"][0]
        assert faces["TOP"][1] > max(faces["LEFT"][1], faces["FRONT"][1])
