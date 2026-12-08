"""GUI-independent instance state and deterministic preview positioning."""
from dataclasses import dataclass, field, replace
from uuid import uuid4
from pathlib import Path
import numpy as np

@dataclass
class PaintSettings:
    mode: str = 'Mesh Flow'
    pitch_mm: float = 100.0
    standoff_mm: float = 150.0
    direction: str = 'horizontal'
    sweep: str = 'CW'
    paint_mounting_face: bool = False

@dataclass(eq=False)
class Workpiece:
    source: str
    name: str
    geometry: object
    model_id: str = field(default_factory=lambda: uuid4().hex)
    transform: np.ndarray = field(default_factory=lambda: np.eye(4))
    settings: PaintSettings = field(default_factory=PaintSettings)
    regions: set = field(default_factory=set)
    visible: bool = True
    revision: int = 0


def rigid_matrix(value):
    a = np.array(value, dtype=float, copy=True)
    if (a.shape != (4, 4) or not np.isfinite(a).all() or
        not np.allclose(a[3], [0,0,0,1], atol=1e-9, rtol=0) or
        not np.allclose(a[:3,:3].T @ a[:3,:3], np.eye(3), atol=1e-8, rtol=0) or
        not np.isclose(np.linalg.det(a[:3,:3]), 1, atol=1e-8, rtol=0)):
        raise ValueError('Expected a finite proper rigid transform')
    return a


def world_bounds(model):
    lo, hi = np.asarray(model.geometry.bbox_min), np.asarray(model.geometry.bbox_max)
    corners = np.array([[x,y,z] for x in (lo[0],hi[0]) for y in (lo[1],hi[1]) for z in (lo[2],hi[2])])
    p = corners @ model.transform[:3,:3].T + model.transform[:3,3]
    return p.min(axis=0), p.max(axis=0)

class Workspace:
    def __init__(self):
        self._models = {}
        self.active_id = None
        self.selected_ids = set()
        self.revision = 0
        self._isolation = None

    def ordered_models(self):
        return tuple(self._models.values())

    def get(self, model_id):
        return self._models[model_id]

    @property
    def active(self):
        return self._models.get(self.active_id)

    def activate(self, model_id):
        self.get(model_id)
        self.active_id = model_id
        self.selected_ids = {model_id}

    def select(self, ids, active=None):
        ids = set(ids)
        if not ids.issubset(self._models):
            raise KeyError('Unknown selection')
        self.selected_ids = ids
        self.active_id = active if active in ids else next((m for m in self._models if m in ids), None)

    def add(self, model):
        if model.model_id in self._models:
            raise ValueError('Duplicate model ID')
        if any(m.name.casefold() == model.name.casefold() for m in self._models.values()):
            raise ValueError('Duplicate workpiece name')
        model.transform = rigid_matrix(model.transform)
        if self._isolation is not None:
            self.restore_visibility()
        self._models[model.model_id] = model
        if self.active_id is None:
            self.activate(model.model_id)
        self.revision += 1

    def remove(self, model_id):
        if self._isolation is not None:
            self.restore_visibility()
        model = self._models.pop(model_id)
        self.selected_ids.discard(model_id)
        if self.active_id == model_id:
            self.select(self.selected_ids or set(list(self._models)[:1]))
        self.revision += 1
        return model

    def clear(self):
        self._isolation = None
        self._models.clear()
        self.selected_ids.clear()
        self.active_id = None
        self.revision += 1

    def set_transform(self, model_id, value):
        model = self.get(model_id)
        model.transform = rigid_matrix(value)
        model.revision += 1
        self.revision += 1

    def rename(self, model_id, name):
        name = name.strip()
        if not name:
            raise ValueError('Name cannot be empty')
        if any(m.model_id != model_id and m.name.casefold() == name.casefold() for m in self._models.values()):
            raise ValueError('Duplicate workpiece name')
        self.get(model_id).name = name

    def set_visible(self, model_id, visible):
        self.get(model_id).visible = bool(visible)
        if self._isolation is not None:
            self._isolation[model_id] = bool(visible)

    def toggle_visibility(self, ids):
        items = [self.get(mid) for mid in ids]
        show = not all(m.visible for m in items)
        for m in items: self.set_visible(m.model_id, show)

    @property
    def isolated(self):
        return self._isolation is not None

    def isolate(self, model_id):
        self.isolate_many([model_id])

    def isolate_many(self, ids):
        ids = set(ids)
        if not ids or not ids.issubset(self._models): raise ValueError("Invalid isolation selection")
        if self._isolation is None:
            self._isolation = {m.model_id: m.visible for m in self.ordered_models()}
        for m in self.ordered_models():
            m.visible = m.model_id in ids

    def restore_visibility(self):
        if self._isolation is not None:
            for m in self.ordered_models():
                m.visible = self._isolation.get(m.model_id, True)
            self._isolation = None

    def show_all(self):
        self._isolation = None
        for m in self.ordered_models():
            m.visible = True

    def compact_preview(self):
        """Close removed slots, preserving rotations and Y/Z translation."""
        cursor = 0.0
        for model in self.ordered_models():
            if not model.visible: continue
            low, high = world_bounds(model)
            gap = max(float(np.max(high-low))*0.15, 1e-6)
            matrix = model.transform.copy()
            matrix[0,3] += cursor + gap - low[0]
            if not np.array_equal(matrix, model.transform):
                self.set_transform(model.model_id, matrix)
            cursor = world_bounds(model)[1][0]

    def make_instances(self, source, geometry, count, settings):
        if type(count) is not int or not 1 <= count <= 99:
            raise ValueError('Quantity must be 1–99')
        lo, hi = np.asarray(geometry.bbox_min, float), np.asarray(geometry.bbox_max, float)
        if lo.shape != (3,) or hi.shape != (3,) or not np.isfinite([lo,hi]).all() or np.any(hi < lo):
            raise ValueError('Invalid source bounds')
        # Preview only: no physical unit inference or final fixture placement.
        # Rotate source up-axis to Z with a proper cyclic permutation.
        up = int(geometry.up_axis)
        if up not in (0,1,2):
            raise ValueError('Invalid source up-axis')
        rotation = np.eye(3)[[(up+1)%3,(up+2)%3,up]]
        stem = Path(source).stem
        if stem.lower().endswith(('.stp', '.step')):
            stem = Path(stem).stem
        names = {m.name.casefold() for m in self.ordered_models()}
        cursor = max((world_bounds(m)[1][0] for m in self.ordered_models()), default=0.0)
        result = []
        for _ in range(count):
            index = 1
            while f'{index:02d} — {stem}'.casefold() in names:
                index += 1
            name = f'{index:02d} — {stem}'
            names.add(name.casefold())
            model = Workpiece(source, name, geometry, settings=replace(settings))
            model.transform[:3,:3] = rotation
            low, high = world_bounds(model)
            gap = max(float(np.max(high-low))*0.15, 1e-6)
            model.transform[:3,3] = [cursor+gap-low[0], -(low[1]+high[1])/2, -low[2]]
            cursor = world_bounds(model)[1][0]
            result.append(model)
        return result


def parallel_fit(bounds, direction, up, aspect, margin=1.12):
    """Return camera focal point and parallel half-height for world AABB."""
    b = np.asarray(bounds, float).reshape(3, 2)
    d = np.asarray(direction, float); u = np.asarray(up, float)
    if not np.isfinite(b).all() or np.any(b[:,1] < b[:,0]) or not np.isfinite(aspect) or aspect <= 0:
        raise ValueError('Invalid camera bounds or aspect')
    d = d / np.linalg.norm(d)
    right = np.cross(d, u); right = right / np.linalg.norm(right)
    u = np.cross(right, d)
    if not np.isfinite([d, right, u]).all():
        raise ValueError('Invalid camera orientation')
    half = (b[:,1] - b[:,0]) / 2
    scale = max(np.abs(u) @ half, (np.abs(right) @ half) / aspect, 1e-6) * margin
    return b.mean(axis=1), float(scale)
