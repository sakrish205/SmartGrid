"""GUI-independent instance state and deterministic preview positioning."""
from dataclasses import dataclass, field, replace
from uuid import uuid4
from pathlib import Path
import numpy as np
from .layout import LayoutConfig, propose_transforms
from .validation import Report, Status
from .c1_state import StateManager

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
    fixture: object = None
    fixture_visible: bool = True
    source_unit: str | None = None  # None = legacy/unconfirmed; otherwise geometry already in mm
    individual_path: bool = False
    surface_intent: str = "AUTO"  # metadata only; never waives containment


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
        self.layout_config = LayoutConfig()
        self.global_settings = PaintSettings()
        self.layout_locked = False
        self.layout_plan = None
        self._layout_report = Report(Status.NOT_CHECKED)
        self.c1 = StateManager(self)
        self.c1.sync()

    @property
    def layout_report(self):
        return self._layout_report

    @layout_report.setter
    def layout_report(self, report):
        self._layout_report = report
        self.c1.bind_review(report)

    def generation_eligibility(self):
        allowed, reason = self.preview_eligibility()
        if not allowed: return allowed, reason
        if not self.c1.review_current(self.layout_report):
            return False, 'Physical review evidence is missing or stale.'
        return True, reason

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
        if self.layout_locked:
            raise ValueError("Unlock the layout before importing")
        if model.model_id in self._models:
            raise ValueError('Duplicate model ID')
        if any(m.name.casefold() == model.name.casefold() for m in self._models.values()):
            raise ValueError('Duplicate workpiece name')
        model.transform = rigid_matrix(model.transform)
        if self._isolation is not None:
            self.restore_visibility()
        if model.source_unit is not None:
            from .units import source_unit_for
            source_unit_for(model.source,model.source_unit)
            if not model.individual_path: self._set_path(model,self._path_values(self.global_settings))
        self._models[model.model_id] = model
        # UI imports are normalized before preprocessing. Legacy/programmatic
        # callers can still create unconfirmed geometry, but cannot lock it.
        confirmed=all(m.source_unit is not None for m in self.ordered_models())
        cfg=self.layout_config
        self.layout_config = replace(cfg, confirmed_mm=confirmed,
                                     gap_x=(300. if cfg.gap_x is None else cfg.gap_x) if confirmed else cfg.gap_x,
                                     gap_y=(300. if cfg.gap_y is None else cfg.gap_y) if confirmed else cfg.gap_y)
        self.invalidate_layout()
        if self.active_id is None:
            self.activate(model.model_id)
        self.revision += 1

    def remove(self, model_id):
        if self._isolation is not None:
            self.restore_visibility()
        model = self._models.pop(model_id)
        self.invalidate_layout()
        self.selected_ids.discard(model_id)
        if self.active_id == model_id:
            self.select(self.selected_ids or set(list(self._models)[:1]))
        self.revision += 1
        return model

    def clear(self):
        self._isolation = None
        self._models.clear()
        self.layout_locked = False
        self.layout_config = LayoutConfig()
        self.layout_plan = None
        self.invalidate_layout()
        self.selected_ids.clear()
        self.active_id = None
        self.revision += 1

    def set_transform(self, model_id, value):
        if self.layout_locked: raise ValueError('Unlock positions before transforming workpieces')
        model=self.get(model_id); T=rigid_matrix(value)
        if model.fixture is not None and (not np.array_equal(T[:3,:3],model.transform[:3,:3]) or T[2,3]!=model.transform[2,3]):
            raise ValueError('Use Mount to change a mounted rotation or elevation')
        self._commit_transform(model_id,T)

    def _commit_transform(self, model_id, value):
        model = self.get(model_id)
        model.transform = rigid_matrix(value)
        self.invalidate_layout()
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
        if not self.layout_locked: self.invalidate_layout()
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
        if not self.layout_locked: self.invalidate_layout()
        ids = set(ids)
        if not ids or not ids.issubset(self._models): raise ValueError("Invalid isolation selection")
        if self._isolation is None:
            self._isolation = {m.model_id: m.visible for m in self.ordered_models()}
        for m in self.ordered_models():
            m.visible = m.model_id in ids

    def restore_visibility(self):
        if not self.layout_locked: self.invalidate_layout()
        if self._isolation is not None:
            for m in self.ordered_models():
                m.visible = self._isolation.get(m.model_id, True)
            self._isolation = None

    def show_all(self):
        if not self.layout_locked: self.invalidate_layout()
        self._isolation = None
        for m in self.ordered_models():
            m.visible = True

    def set_surface_intent(self,ids,intent):
        if self.layout_locked: raise ValueError('Unlock before changing representation intent')
        if intent not in ('AUTO','OPEN_SURFACE','SOLID'): raise ValueError('Unknown representation intent')
        ids=set(ids)
        if not ids or not ids.issubset(self._models): raise ValueError('Select valid workpieces')
        changed=False
        for mid in ids:
            model=self.get(mid)
            if model.surface_intent!=intent:
                model.surface_intent=intent; model.revision+=1; changed=True
        if changed: self.invalidate_layout(); self.revision+=1

    def preview_eligibility(self):
        from .validation import preview_eligibility
        if not self._models or not self.layout_config.confirmed_mm or any(m.fixture is None for m in self.ordered_models()):
            return False, 'All workpieces must have confirmed units and fixtures.'
        return preview_eligibility(self.layout_report, self.layout_locked, self.revision, tuple(self._models))

    def invalidate_layout(self):
        self.layout_report = Report(Status.NOT_CHECKED)

    def _apply_layout(self, transforms, plan):
        # Validate every proposed matrix before changing the first workpiece.
        checked = {mid: rigid_matrix(t) for mid,t in transforms.items()}
        for mid,t in checked.items():
            if not np.array_equal(t,self.get(mid).transform):
                self._commit_transform(mid,t)
        self.layout_plan = plan

    def arrange_preview(self):
        if self.layout_locked:
            return self.layout_plan
        visible = tuple(m for m in self.ordered_models() if m.visible)
        config=self.layout_config if self.layout_config.confirmed_mm else replace(self.layout_config,gap_x=None,gap_y=None)
        transforms,plan = propose_transforms(visible,config)
        self._apply_layout(transforms,plan)
        return plan

    def configure_layout(self, config, locked=False):
        if not config.confirmed_mm and (config.gap_x is not None or config.gap_y is not None):
            raise ValueError('Confirm source coordinates before using physical clearance')
        if locked and not config.confirmed_mm:
            raise ValueError('Confirm millimetre source coordinates before locking positions')
        if self.layout_locked and locked:
            if config != self.layout_config:
                raise ValueError('Unlock positions before changing layout settings')
            return self.layout_plan
        models = self.ordered_models() if locked else tuple(m for m in self.ordered_models() if m.visible)
        if locked and not models:
            raise ValueError('Cannot lock an empty workspace')
        transforms,plan = propose_transforms(models,config)
        self._apply_layout(transforms,plan)
        self.layout_config = config
        self.layout_locked = bool(locked)
        self.invalidate_layout()
        self.revision += 1
        return plan

    def mount_models(self, ids, spec):
        """Synchronous B4 preview API for non-GUI callers; GUI uses a worker."""
        from .mounting import propose_mount
        if self.layout_locked:
            raise ValueError('Unlock positions before mounting')
        if not self.layout_config.confirmed_mm:
            raise ValueError('Import workpieces with confirmed source units before mounting')
        ids = set(ids)
        if not ids or not ids.issubset(self._models):
            raise ValueError('Select valid workpieces')
        if spec.seed is not None and len(ids)!=1:
            raise ValueError('A manual triangle applies to one workpiece only')
        proposed = []
        for m in self.ordered_models():
            if m.model_id in ids:
                T,fixture = propose_mount(m,spec)
                candidate = replace(m,transform=rigid_matrix(T),fixture=fixture)
                proposed.append(candidate)
            else:
                proposed.append(m)
        transforms,plan=propose_transforms((m for m in proposed if m.visible),self.layout_config)
        checked={mid:rigid_matrix(t) for mid,t in transforms.items()}
        for candidate in proposed:
            mid=candidate.model_id
            if mid in ids:
                m=self.get(mid)
                m.fixture=candidate.fixture
                m.settings.paint_mounting_face=spec.include_face
                self._commit_transform(mid,checked.get(mid,candidate.transform))
            elif mid in checked and not np.array_equal(checked[mid],candidate.transform):
                self._commit_transform(mid,checked[mid])
        self.layout_plan=plan
        self.invalidate_layout()
        self.revision+=1

    def commit_preview_mounts(self, result, ids, revision):
        """Commit a provisional worker result only if its immutable batch is still current."""
        if self.layout_locked or revision!=self.revision:
            raise ValueError('Workspace changed; mounting result discarded')
        proposed,transforms,plan=result; ids=set(ids)
        if tuple(m.model_id for m in proposed)!=tuple(self._models) or ids!=self.selected_ids:
            raise ValueError('Workpiece selection changed; mounting result discarded')
        # Validate all matrices and expected geometry before the first write.
        checked={mid:rigid_matrix(T) for mid,T in transforms.items()}
        for candidate in proposed:
            live=self.get(candidate.model_id)
            if live.geometry is not candidate.geometry or live.visible!=candidate.visible or live.revision!=candidate.revision:
                raise ValueError('Workpiece changed; mounting result discarded')
            if candidate.model_id in ids:
                if candidate.fixture is None: raise ValueError('Missing preview fixture')
                checked.setdefault(candidate.model_id,rigid_matrix(candidate.transform))
        for candidate in proposed:
            mid=candidate.model_id; m=self.get(mid)
            if mid in ids:
                m.fixture=candidate.fixture
                m.settings.paint_mounting_face=candidate.fixture.spec.include_face
                self._commit_transform(mid,checked[mid])
            elif mid in checked and not np.array_equal(checked[mid],m.transform):
                self._commit_transform(mid,checked[mid])
        self.layout_plan=plan; self.invalidate_layout(); self.revision+=1

    def unmount_models(self, ids):
        if self.layout_locked:
            raise ValueError('Unlock positions before removing stands')
        ids=set(ids)
        if not ids or not ids.issubset(self._models):
            raise ValueError('Select valid workpieces')
        proposed=[]
        for m in self.ordered_models():
            if m.model_id in ids:
                up=int(m.geometry.up_axis)
                T=np.eye(4); T[:3,:3]=np.eye(3)[[(up+1)%3,(up+2)%3,up]]
                T[:2,3]=m.transform[:2,3]
                candidate=replace(m,transform=T,fixture=None)
                lo,_=world_bounds(candidate); T[2,3]-=lo[2]
                proposed.append(candidate)
            else: proposed.append(m)
        transforms,plan=propose_transforms((m for m in proposed if m.visible),self.layout_config)
        checked={mid:rigid_matrix(t) for mid,t in transforms.items()}
        for candidate in proposed:
            mid=candidate.model_id
            if mid in ids:
                m=self.get(mid); m.fixture=None; m.settings.paint_mounting_face=False
                self._commit_transform(mid,checked.get(mid,candidate.transform))
            elif mid in checked and not np.array_equal(checked[mid],candidate.transform):
                self._commit_transform(mid,checked[mid])
        self.layout_plan=plan
        self.invalidate_layout()
        self.revision+=1

    def compact_preview(self):
        """Legacy Phase A helper, retained for existing callers/tests."""
        if self.layout_locked: return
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

    def set_global_path(self, **values):
        """Update inheriting workpieces, never their mounting eligibility."""
        self._check_path_values(values)
        for key,value in values.items(): setattr(self.global_settings,key,value)
        for m in self.ordered_models():
            if not m.individual_path: self._set_path(m,values)

    @staticmethod
    def _check_path_values(values):
        for key,value in values.items():
            if key=='mode':
                if value not in ('Adaptive','Conform','Mesh Flow'): raise ValueError('Unknown Factory path mode')
            elif key in ('pitch_mm','standoff_mm'):
                if not np.isfinite(value) or (value<=0 if key=='pitch_mm' else value<0):
                    raise ValueError('Invalid path distance')
            elif key=='direction':
                if value not in ('horizontal','vertical'): raise ValueError('Unknown path direction')
            elif key=='sweep':
                if value not in ('CW','CCW'): raise ValueError('Unknown sweep')
            else: raise ValueError('Not a global path parameter')

    @staticmethod
    def _path_values(settings):
        return {k:getattr(settings,k) for k in ('mode','pitch_mm','standoff_mm','direction','sweep')}

    @staticmethod
    def _set_path(model, values):
        if any(getattr(model.settings,k)!=v for k,v in values.items()):
            for k,v in values.items(): setattr(model.settings,k,v)
            model.revision+=1

    def set_individual_path(self, ids, use_individual, values=None):
        ids=set(ids)
        if not ids or not ids.issubset(self._models): raise ValueError('Select valid workpieces')
        if values is not None: self._check_path_values(values)
        for m in self.ordered_models():
            if m.model_id not in ids: continue
            changed=m.individual_path!=bool(use_individual)
            if use_individual:
                if values is not None: self._set_path(m,values)
                # Otherwise preserve the workpiece's current effective values.
            else: self._set_path(m,self._path_values(self.global_settings))
            m.individual_path=bool(use_individual)
            if changed: m.revision+=1

    def make_instances(self, source, geometry, count, settings=None, source_unit=None):
        if settings is None: settings=self.global_settings
        if source_unit is not None:
            from .units import source_unit_for
            source_unit_for(source,source_unit)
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
            model = Workpiece(source, name, geometry, settings=replace(settings),source_unit=source_unit)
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


# C1: preserve legacy revision semantics and observe completed mutations.
from functools import wraps as _c1_wraps

def _c1_mutation(fn):
    @_c1_wraps(fn)
    def wrapped(self, *args, **kwargs):
        depth = getattr(self, '_c1_depth', 0)
        self._c1_depth = depth + 1
        try:
            return fn(self, *args, **kwargs)
        finally:
            self._c1_depth = depth
            if depth == 0: self.c1.sync()
    return wrapped

for _name in ('add','remove','clear','set_transform','_commit_transform',
              'set_visible','toggle_visibility','isolate_many','restore_visibility',
              'show_all','set_surface_intent','arrange_preview','configure_layout',
              'mount_models','commit_preview_mounts','unmount_models','compact_preview',
              'set_global_path','set_individual_path'):
    setattr(Workspace, _name, _c1_mutation(getattr(Workspace, _name)))
