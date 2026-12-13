"""Single-surface RGB preview and reversible per-face event buffer."""
import numpy as np

GREEN = np.array([34, 197, 94], dtype=np.uint8)


class FaceColours:
    def __init__(self, count, base, ids, hits):
        ids = np.asarray(ids, dtype=np.int64)
        hits = np.asarray(hits, dtype=float)
        if hits.shape != (len(ids), 7) or np.any(ids < 0) or np.any(ids >= count) or len(np.unique(ids)) != len(ids):
            raise ValueError('Invalid paint face mapping')
        if np.isnan(hits).any() or np.any(hits < 0):
            raise ValueError('Invalid paint event time')
        times = hits.min(axis=1)
        valid = np.isfinite(times)
        order = np.argsort(times[valid], kind='stable')
        self.times = times[valid][order]
        self.faces = ids[valid][order]
        self.base = np.asarray(base, dtype=np.uint8).copy()
        self.rgb = np.tile(self.base, (count, 1))
        self.index = 0
        self.paint = GREEN.copy()

    def seek(self, time, enabled=True):
        new = int(np.searchsorted(self.times, time, side='right')) if enabled else 0
        old = self.index
        if new == old:
            return False
        self.rgb[self.faces[min(old,new):max(old,new)]] = self.paint if new > old else self.base
        self.index = new
        return True

    def set_colour(self, colour):
        self.paint=np.asarray(colour,dtype=np.uint8).copy()
        self.rgb[self.faces[:self.index]]=self.paint


def source_surface(mesh):
    import pyvista as pv
    faces = np.asarray(mesh.faces, dtype=np.int64)
    if faces.ndim != 2 or faces.shape[1] != 3:
        raise ValueError('Expected source triangles')
    cells = np.column_stack((np.full(len(faces), 3), faces)).ravel()
    poly = pv.PolyData(np.asarray(mesh.vertices).copy(), faces=cells)
    if poly.n_cells != len(faces) or poly.n_verts or not np.array_equal(poly.faces.reshape(-1,4)[:,1:], faces):
        raise ValueError('Source triangle mapping mismatch')
    return poly
