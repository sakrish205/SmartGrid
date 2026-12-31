"""Pure geometry for the camera-only orientation cube."""
import numpy as np


def region_labels(up_axis=2):
    fwd, right = (up_axis+1)%3, (up_axis+2)%3
    return {(up_axis,1): 'TOP', (up_axis,-1): 'BOTTOM',
            (fwd,1): 'FRONT', (fwd,-1): 'REAR',
            (right,1): 'RIGHT', (right,-1): 'LEFT'}


def region_target(region, up_axis=2):
    axis, sign = next(k for k,v in region_labels(up_axis).items() if v == region)
    return tuple(sign if i == axis else 0 for i in range(3))


def orientation(direction, up_axis=2):
    d = np.array(direction, dtype=float, copy=True)
    d = d / np.linalg.norm(d)
    up = np.zeros(3)
    up[(up_axis+2)%3 if abs(d[up_axis]) > .999 else up_axis] = 1.
    up -= d * np.dot(up, d)
    return d, up / np.linalg.norm(up)


def camera_basis(direction, view_up):
    d = np.array(direction, dtype=float, copy=True)
    d /= np.linalg.norm(d)
    right = np.cross(view_up, d)
    right /= np.linalg.norm(right)
    return right, np.cross(d, right), d


def tiles(direction, view_up, up_axis=2, include_region=False):
    """Visible face tiles, each with a face/edge/corner target direction."""
    right, up, d = camera_basis(direction, view_up)
    breaks = (-1., -.65, .65, 1.)
    result = []
    for axis in range(3):
        sign = 1 if d[axis] > 0 else -1
        if abs(d[axis]) < 1e-8:
            continue
        u, v = [i for i in range(3) if i != axis]
        for i in range(3):
            for j in range(3):
                target = [0, 0, 0]
                target[axis], target[u], target[v] = sign, i-1, j-1
                pts = []
                for a,b in ((breaks[i],breaks[j]),(breaks[i+1],breaks[j]),
                            (breaks[i+1],breaks[j+1]),(breaks[i],breaks[j+1])):
                    p = np.zeros(3); p[axis] = sign; p[u] = a; p[v] = b
                    pts.append((float(p @ right), float(p @ up)))
                region = region_labels(up_axis)[axis, sign]
                label = region if i == j == 1 else ''
                tile = (tuple(target), pts, label, abs(float(d[axis])))
                result.append(tile + (region,) if include_region else tile)
    return result


def home_target(up_axis=2):
    """Isometric TOP / LEFT / FRONT view for the active workpiece up axis."""
    return tuple(sum(region_target(name, up_axis)[i] for name in ("TOP", "LEFT", "FRONT"))
                 for i in range(3))
