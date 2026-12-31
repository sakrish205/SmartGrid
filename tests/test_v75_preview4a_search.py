"""Preview.4A mount-search memoization must not change geometry decisions."""
import numpy as np
import pytest
import trimesh

from app.factory import mounting


def _meshes():
    cube = trimesh.creation.box(extents=[900., 350., 260.])
    cube.apply_translation([25., -30., 10.])
    grid_x, grid_y = np.meshgrid(np.linspace(-500, 500, 13), np.linspace(-180, 180, 9))
    z = 15. + 0.00005 * grid_x ** 2 + 0.0001 * grid_y ** 2
    vertices = np.column_stack((grid_x.ravel(), grid_y.ravel(), z.ravel()))
    nx = grid_x.shape[1]
    faces = []
    for i in range(grid_x.shape[0]-1):
        for j in range(nx-1):
            a=i*nx+j; b=a+1; c=a+nx; d=c+1
            faces.extend(((a, b, c), (b, d, c)))
    shell=trimesh.Trimesh(vertices=vertices,faces=faces,process=False)
    return cube, shell


def test_prepared_candidate_seeds_equal_standalone():
    for mesh in _meshes():
        prepared = mounting._MountSearchGeometry(mesh)
        for direction in (np.array([1.,0.,0.]),np.array([-1.,0.,0.]),np.array([0.,1.,0.]),np.array([0.,0.,-1.])):
            for central_only in (True, False):
                assert list(mounting._candidate_seeds(mesh,direction,central_only)) == list(
                    mounting._candidate_seeds(mesh,direction,central_only,_data=prepared))


def test_prepared_patch_equal_standalone():
    for mesh in _meshes():
        prepared=mounting._MountSearchGeometry(mesh)
        for direction in (np.array([1.,0.,0.]),np.array([0.,0.,-1.])):
            for seed in list(mounting._candidate_seeds(mesh,direction))[:5]:
                a=mounting.select_patch(mesh,direction,seed)
                b=mounting.select_patch(mesh,direction,seed,_data=prepared)
                assert a[2]==b[2]
                np.testing.assert_array_equal(a[0],b[0])
                np.testing.assert_array_equal(a[1],b[1])


def test_prepared_cache_belongs_to_one_mesh():
    cube,shell=_meshes()
    prepared=mounting._MountSearchGeometry(cube)
    with pytest.raises(ValueError,match='another source mesh'):
        list(mounting._candidate_seeds(shell,[1.,0.,0.],_data=prepared))
    with pytest.raises(ValueError,match='another source mesh'):
        mounting.select_patch(shell,[1.,0.,0.],0,_data=prepared)


def test_lazily_prepared_source_adjacency():
    cube,_=_meshes()
    prepared=mounting._MountSearchGeometry(cube)
    assert prepared._triangles is None and prepared._adjacency is None
    list(mounting._candidate_seeds(cube,[1.,0.,0.],_data=prepared))
    assert prepared._triangles is None and prepared._adjacency is None
    seed=next(mounting._candidate_seeds(cube,[1.,0.,0.],_data=prepared))
    mounting.select_patch(cube,[1.,0.,0.],seed,_data=prepared)
    assert prepared._triangles is not None and prepared._adjacency is not None
