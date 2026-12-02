"""Small rendering helpers; no route generation or geometry modification."""
import numpy as np


def apply_mesh_style(actor, mode):
    """Set representation without altering colour/scalars, opacity or picking."""
    prop = actor.GetProperty()
    if mode == 'wireframe':
        prop.SetRepresentationToWireframe()
        prop.EdgeVisibilityOff()
    else:
        prop.SetRepresentationToSurface()
        if mode == 'edges':
            prop.EdgeVisibilityOn()
            prop.SetEdgeColor(0x45/255, 0x5a/255, 0x64/255)
        else:
            prop.EdgeVisibilityOff()


def adaptive_marker_points(grid, route_points=None):
    """Original uses grid samples; Improved uses actual accepted spray waypoints."""
    points = grid if route_points is None else route_points
    if points is None:
        return np.empty((0, 3), dtype=float)
    flat = np.asarray(points, dtype=float).reshape(-1, 3)
    return flat[np.isfinite(flat).all(axis=1)]


def grid_sample_counts(grid, direction):
    """Count isolated first-hit samples separately from invalid and usable samples.

    A singleton is not a spray pass; it is a coverage diagnostic, not proof of
    missed paint. No interpolation or changes to the generator are performed.
    """
    valid = np.isfinite(grid).all(axis=2)
    lanes = valid if direction == 'horizontal' else valid.T
    left = np.zeros_like(lanes)
    right = np.zeros_like(lanes)
    left[:, 1:] = lanes[:, :-1]
    right[:, :-1] = lanes[:, 1:]
    isolated = lanes & ~left & ~right
    return dict(valid=int(valid.sum()), invalid=int(valid.size-valid.sum()),
                isolated=int(isolated.sum()))
