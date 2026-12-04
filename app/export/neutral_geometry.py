"""Shared orientation fallback for neutral trajectory exports."""
from __future__ import annotations

import numpy as np


def pass_normal(p, route, params, index):
    """Preserve explicit normals; recover planar region normals for Boundary Box.

    A merged route's spray_normal is representative only. The generation up-axis
    is necessary to recover the named face normal without guessing geometry.
    """
    if p.normals is not None and index < len(p.normals):
        return p.normals[index]
    if params is not None and params.path_mode == 'Boundary Box':
        up = {'X': 0, 'Y': 1, 'Z': 2}.get(params.up_axis)
        if up is not None:
            faces = {
                'TOP': (up, 1), 'BOTTOM': (up, -1),
                'FRONT': ((up + 1) % 3, 1), 'REAR': ((up + 1) % 3, -1),
                'RIGHT': ((up + 2) % 3, 1), 'LEFT': ((up + 2) % 3, -1),
            }
            if p.region_id in faces:
                axis, sign = faces[p.region_id]
                normal = np.zeros(3)
                normal[axis] = sign
                return normal
    return route.spray_normal
