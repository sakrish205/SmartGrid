"""Pure screen-space helpers for the compact ViewCube overlay."""
from __future__ import annotations

import math


def overlay_origin(x, y, width, height, cube_width, cube_height, margin=8):
    """Top-right of the renderer, without taking any space from its layout."""
    return (int(x + max(0, width - cube_width - margin)),
            int(y + min(margin, max(0, height - cube_height))))


def label_fits(points, width, height, margin=1.0):
    """A centered axis-aligned label must be entirely inside its convex tile.

    Use edge half-planes instead of the projected tile's bounding box. At
    grazing angles a face may be too narrow for any readable label.
    """
    pts = tuple((float(x), float(y)) for x, y in points)
    if len(pts) < 3 or not all(math.isfinite(v) for xy in pts for v in xy):
        return False
    if not (math.isfinite(width) and math.isfinite(height) and width > 0 and height > 0):
        return False
    cx = sum(p[0] for p in pts) / len(pts)
    cy = sum(p[1] for p in pts) / len(pts)
    rx, ry = width / 2 + margin, height / 2 + margin
    area = sum(a[0]*b[1]-a[1]*b[0] for a,b in zip(pts,pts[1:]+pts[:1]))
    if abs(area) < 1e-8:
        return False
    sign = 1.0 if area > 0 else -1.0
    for a,b in zip(pts, pts[1:]+pts[:1]):
        dx,dy = b[0]-a[0],b[1]-a[1]
        if sign*(dx*(cy-a[1])-dy*(cx-a[0])) < abs(dx)*ry + abs(dy)*rx - 1e-8:
            return False
    return True
