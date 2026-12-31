"""VTK conversions must work without shape-assignment deprecation."""
import warnings

import numpy as np
from vtkmodules.util.numpy_support import numpy_to_vtk, vtk_to_numpy


def test_vtk_numpy_round_trip_without_deprecation():
    with warnings.catch_warnings():
        warnings.simplefilter("error", DeprecationWarning)
        for array in (np.arange(5, dtype=np.float64),
                      np.arange(12, dtype=np.float64).reshape(4, 3),
                      np.empty((0, 3), dtype=np.float64)):
            vtk_array = numpy_to_vtk(array, deep=True)
            np.testing.assert_array_equal(vtk_to_numpy(vtk_array), array)
