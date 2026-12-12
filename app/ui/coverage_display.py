"""Shared coverage palette and source-face rendering geometry."""
import numpy as np


def coverage_surface(mesh, states):
    import pyvista as pv
    states = np.asarray(states, dtype=int)
    if states.shape != (len(mesh.faces),) or np.any((states < 0) | (states > 3)):
        raise ValueError('Invalid source-face coverage states')
    faces = np.column_stack((np.full(len(mesh.faces), 3), mesh.faces)).ravel()
    surface = pv.PolyData(np.asarray(mesh.vertices), faces)
    palette = np.array([[160,160,160],[220,55,55],[235,174,45],[45,168,82]], dtype=np.uint8)
    surface.cell_data['coverage_rgb'] = palette[states]
    return surface
