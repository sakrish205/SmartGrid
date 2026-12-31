"""GUI-independent instance state and deterministic preview positioning."""
from dataclasses import dataclass, field, replace
from pathlib import Path
from uuid import uuid4

import numpy as np

from .c1_state import StateManager
from .layout import LayoutConfig, propose_transforms
from .validation import Report, Status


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
    unit_resolution: object = None  # detection evidence; None preserves legacy explicit-unit semantics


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
        if not self._models:
            self.layout_locked=False; self.layout_config=LayoutConfig(floor_x=self.layout_config.floor_x,floor_y=self.layout_config.floor_y,edge=self.layout_config.edge); self.layout_plan=None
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
        self.layout_config = LayoutConfig(floor_x=self.layout_config.floor_x,floor_y=self.layout_config.floor_y,edge=self.layout_config.edge)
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

    def units_verified(self):
        return all(m.unit_resolution is None or m.unit_resolution.verified for m in self.ordered_models())

    def preview_eligibility(self):
        from .validation import preview_eligibility
        if not self._models or not self.layout_config.confirmed_mm or any(m.fixture is None for m in self.ordered_models()):
            return False, 'All workpieces must have normalized geometry and fixtures.'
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

    def _manual_grid_after(self,models,transforms,config=None):
        from .manual_layout import expanded_grid
        cfg=self.layout_config if config is None else config
        if not cfg.manual:return cfg
        proposed=[]
        for m in models:
            T=transforms.get(m.model_id,m.transform)
            if np.array_equal(T,m.transform):proposed.append(m);continue
            candidate=replace(m,transform=T)
            if np.array_equal(T[:3,:3],m.transform[:3,:3]) and hasattr(m,'_layout_bounds_cache'):
                candidate._layout_bounds_cache=m._layout_bounds_cache
            proposed.append(candidate)
        return replace(cfg,manual_grid=expanded_grid(proposed,cfg))

    def arrange_preview(self):
        if not self._models:
            self.layout_plan=None; return None
        if self.layout_locked:
            return self.layout_plan
        visible = tuple(m for m in self.ordered_models() if m.visible or self.layout_config.floor_x is not None)
        config=self.layout_config if self.layout_config.confirmed_mm else replace(self.layout_config,gap_x=None,gap_y=None)
        if config.manual:
            from .manual_layout import resolve_local_layout
            transforms,plan=resolve_local_layout(self.ordered_models(),config)
        else:
            transforms,plan = propose_transforms(visible,config)
        cfg=self._manual_grid_after(self.ordered_models(),transforms)
        self._apply_layout(transforms,plan)
        self.layout_config=cfg
        return plan

    def lock_readiness(self):
        """Report model eligibility without changing the workspace.

        A missing fixture is not a geometric safety approval. All loaded
        models, including hidden instances, are included in the decision.
        """
        models=self.ordered_models()
        problems=[]
        if not models: problems.append('No workpieces loaded')
        if not self.layout_config.confirmed_mm: problems.append('Source units not confirmed as millimetres')
        for m in models:
            if m.fixture is None:
                problems.append(f'{m.name}: mounting fixture not assigned')
            if m.source_unit is None:
                problems.append(f'{m.name}: source units unconfirmed')
        return len(problems)==0,tuple(problems)

    def configure_layout(self, config, locked=False, *, force_positions=False):
        if force_positions:
            if not locked:
                raise ValueError('Force Lock only supports locking positions')
            if self.layout_locked:
                if config!=self.layout_config:
                    raise ValueError('Unlock positions before changing layout settings')
                return self.layout_plan
            if config!=self.layout_config:
                raise ValueError('Force Lock cannot change layout settings')
            if not config.confirmed_mm:
                raise ValueError('Confirm millimetre source coordinates before locking positions')
            models=self.ordered_models()
            if not models:
                raise ValueError('Cannot lock an empty workspace')
            # Preflight every loaded transform; no layout or mounting changes.
            # This is not a validation override or export authorization.
            for model in models:
                rigid_matrix(model.transform)
            self.layout_locked=True
            self.invalidate_layout()
            self.revision+=1
            return self.layout_plan
        if not config.confirmed_mm and (config.gap_x is not None or config.gap_y is not None):
            raise ValueError('Confirm source coordinates before using physical clearance')
        if locked and not config.confirmed_mm:
            raise ValueError('Confirm millimetre source coordinates before locking positions')
        if self.layout_locked and locked:
            if config != self.layout_config:
                raise ValueError('Unlock positions before changing layout settings')
            return self.layout_plan
        models = self.ordered_models() if locked or config.floor_x is not None else tuple(m for m in self.ordered_models() if m.visible)
        if locked and not models:
            raise ValueError('Cannot lock an empty workspace')
        if config.manual:
            from .manual_layout import grid_reference, resolve_local_layout
            previous=self.layout_config
            if type(config.columns) is not int or config.columns<0:
                raise ValueError('Invalid column count')
            # Custom combines an explicit initial grid with the existing manual
            # assembly interaction. Only a changed packing choice repacks.
            repack=(config.columns>0 and (not previous.manual or
                    (config.columns,config.gap_x,config.gap_y)!=(previous.columns,previous.gap_x,previous.gap_y)))
            if repack:
                transforms,plan=propose_transforms(self.ordered_models(),config)
                config=replace(config,manual_grid=None)
            else:
                if (config.floor_x,config.floor_y)!=(previous.floor_x,previous.floor_y):
                    config=replace(config,manual_grid=None)
                config=replace(config,manual_grid=grid_reference(self.ordered_models(),config))
                transforms,plan=resolve_local_layout(self.ordered_models(),config,allow_adjust=False)
        else:
            config=replace(config,manual_grid=None)
            transforms,plan = propose_transforms(models,config)
        config=self._manual_grid_after(self.ordered_models(),transforms,config)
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
            raise ValueError('Normalized millimetre geometry is required before mounting')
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
                if self.layout_config.manual and m.fixture is not None and getattr(m.fixture,'yaw_steps',0):
                    from .manual_layout import rotated
                    candidate=rotated(candidate,m.fixture.yaw_steps)
                proposed.append(candidate)
            else:
                proposed.append(m)
        if self.layout_config.manual:
            from .manual_layout import resolve_local_layout
            transforms,plan=resolve_local_layout(proposed,self.layout_config)
        else:
            transforms,plan=propose_transforms((m for m in proposed if m.visible or self.layout_config.floor_x is not None),self.layout_config)
        cfg=self._manual_grid_after(proposed,transforms)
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
        self.layout_config=cfg
        self.invalidate_layout()
        self.revision+=1

    def commit_preview_mounts(self, result, ids, revision, *, expected_selection=None):
        """Commit a provisional worker result only if its immutable batch is still current."""
        if self.layout_locked or revision!=self.revision:
            raise ValueError('Workspace changed; mounting result discarded')
        if not self.layout_config.confirmed_mm:
            raise ValueError('Normalized millimetre geometry is required before mounting')
        proposed,transforms,plan=result; ids=set(ids)
        if (tuple(m.model_id for m in proposed)!=tuple(self._models) or not ids or not ids.issubset(self._models)
                or (ids if expected_selection is None else set(expected_selection))!=self.selected_ids):
            raise ValueError('Workpiece selection changed; mounting result discarded')
        # Validate all matrices and expected geometry before the first write.
        cfg=self._manual_grid_after(proposed,transforms)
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
        self.layout_plan=plan; self.layout_config=cfg; self.invalidate_layout(); self.revision+=1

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
        if self.layout_config.manual:
            from .manual_layout import resolve_local_layout
            transforms,plan=resolve_local_layout(proposed,self.layout_config)
        else:
            transforms,plan=propose_transforms((m for m in proposed if m.visible),self.layout_config)
        cfg=self._manual_grid_after(proposed,transforms)
        checked={mid:rigid_matrix(t) for mid,t in transforms.items()}
        for candidate in proposed:
            mid=candidate.model_id
            if mid in ids:
                m=self.get(mid); m.fixture=None; m.settings.paint_mounting_face=False
                self._commit_transform(mid,checked.get(mid,candidate.transform))
            elif mid in checked and not np.array_equal(checked[mid],candidate.transform):
                self._commit_transform(mid,checked[mid])
        self.layout_plan=plan
        self.layout_config=cfg
        self.invalidate_layout()
        self.revision+=1

    def propose_manual(self, model_id, *, xy=None, steps=0):
        if self.layout_locked or not self.layout_config.manual or not self.layout_config.confirmed_mm:
            raise ValueError('Unlock positions and enable Custom arrangement')
        from .manual_layout import (
            grid_reference,
            resolve_local_layout,
            rotated,
            snap_centre,
            translated,
        )
        model=self.get(model_id)
        if not model.visible: raise ValueError('Select a visible workpiece')
        candidate=rotated(model,steps)
        if xy is not None:
            candidate=translated(candidate,snap_centre(xy,grid_reference(self.ordered_models(),self.layout_config),clamp=False))
        proposed=[candidate if m.model_id==model_id else m for m in self.ordered_models()]
        transforms,_=resolve_local_layout(proposed,self.layout_config,allow_adjust=bool(steps))
        return candidate,transforms

    def commit_manual(self, model_id, *, xy=None, steps=0, revision=None):
        if revision is not None and revision!=self.revision: raise ValueError('Workspace changed during mouse manipulation')
        candidate,transforms=self.propose_manual(model_id,xy=xy,steps=steps)
        checked={mid:rigid_matrix(t) for mid,t in transforms.items()}
        cfg=self._manual_grid_after(tuple(candidate if m.model_id==model_id else m for m in self.ordered_models()),transforms)
        model=self.get(model_id)
        if candidate.fixture is model.fixture and all(np.array_equal(t,self.get(mid).transform) for mid,t in checked.items()):return
        model.fixture=candidate.fixture
        self._apply_layout(checked,None)
        self.layout_config=cfg
        self.invalidate_layout(); self.revision+=1

    def propose_unit_changes(self, replacements, *, revision=None, allow_layout_conflict=False):
        """Prepare all selected replacements against one workspace revision."""
        from .layout import group_bounds, validate_floor
        from .manual_layout import expanded_grid, layout_problems, resolve_local_layout
        from .units import source_unit_for
        if revision is not None and revision != self.revision:
            raise ValueError('Workspace changed during source-unit processing')
        if not replacements or not set(replacements).issubset(self._models):
            raise ValueError('Select valid workpieces')
        candidates = {}; physical = False
        for mid, (geometry, resolution) in replacements.items():
            live = self.get(mid); unit = source_unit_for(live.source, resolution.unit)
            changed = geometry is not live.geometry or unit != live.source_unit
            if changed and self.layout_locked:
                raise ValueError('Unlock positions before changing physical source scale')
            if changed and live.fixture is not None:
                raise ValueError('Remove the stand before changing its physical scale')
            candidate = replace(live, geometry=geometry, source_unit=unit,
                                unit_resolution=resolution, transform=live.transform.copy())
            if changed:
                lo, hi = group_bounds(live); new_lo, new_hi = group_bounds(candidate)
                candidate.transform[:2,3] += (lo[:2]+hi[:2]-new_lo[:2]-new_hi[:2])/2
                candidate.transform[2,3] += lo[2]-new_lo[2]
                physical = True
            candidates[mid] = candidate
        config = self.layout_config; plan = self.layout_plan
        if not physical:
            return candidates, {}, config, plan
        proposed = [candidates.get(m.model_id, m) for m in self.ordered_models()]
        validate_floor(config)
        # Reject corrupt geometry/configuration, not a valid interpretation of
        # source coordinates merely because it cannot fit the current floor.
        for model in proposed:
            lo, hi = group_bounds(model)
            if not np.isfinite([lo,hi]).all() or np.any(hi<lo):
                raise ValueError('Invalid source geometry bounds')
        try:
            if config.floor_x is not None:
                usable = np.array([config.floor_x,config.floor_y])-2*config.edge
                for model in proposed:
                    lo,hi=group_bounds(model)
                    if np.any((hi-lo)[:2]>usable+1e-7):
                        raise ValueError('Source scale exceeds the fixed floor dimensions')
            if config.manual:
                if config.floor_x is None:
                    # Do not search a fine old lattice for scaled bodies larger
                    # than its entire former visible extent.
                    grid=config.manual_grid
                    if grid is not None and layout_problems(proposed,config):
                        span=np.array([grid[1]-grid[0],grid[3]-grid[2]])
                        if any(np.any((group_bounds(m)[1]-group_bounds(m)[0])[:2]>span) for m in candidates.values()):
                            config=replace(config,manual_grid=None)
                    try: expanded_grid(proposed, config)
                    except ValueError as exc:
                        if 'grid capacity' not in str(exc): raise
                        config = replace(config, manual_grid=None)
                try:
                    transforms, plan = resolve_local_layout(proposed, config)
                except ValueError:
                    # A large source-scale change can make the former lattice too
                    # fine for the bounded local search. Retry with a grid derived
                    # from the new physical envelopes, without repacking the cell.
                    if config.floor_x is not None or config.manual_grid is None: raise
                    config = replace(config, manual_grid=None)
                    transforms, plan = resolve_local_layout(proposed, config)
            elif layout_problems(proposed, config):
                transforms, plan = propose_transforms(proposed, config)
            else:
                transforms = {m.model_id:m.transform for m in proposed}
                plan = None
            transforms = {key:rigid_matrix(T) for key,T in transforms.items()}
            cfg = self._manual_grid_after(proposed, transforms, config)
        except ValueError:
            if not allow_layout_conflict:
                raise
            if config.floor_x is not None:
                if not layout_problems(proposed,config):
                    raise
                # Fixed floor stays fixed. Keep the corrected bodies in an
                # editable, unreviewed preview; existing lock/review checks
                # still reject an infeasible layout.
                transforms={m.model_id:rigid_matrix(m.transform) for m in proposed}
                cfg=config; plan=None
            else:
                # A bounded Custom search can exhaust for a large rescale.
                # Repack once with a fresh automatic floor, retaining Custom
                # mode and its requested column count when valid.
                pack=replace(config,manual_grid=None,columns=min(config.columns,len(proposed)))
                transforms,plan=propose_transforms(proposed,pack)
                transforms={mid:rigid_matrix(T) for mid,T in transforms.items()}
                cfg=self._manual_grid_after(proposed,transforms,pack)
        for mid,candidate in candidates.items():
            candidate.transform=transforms[mid]
        return candidates, transforms, cfg, plan

    def commit_unit_changes(self, proposal, *, revision):
        if revision != self.revision:
            raise ValueError('Workspace changed during source-unit processing')
        candidates, transforms, cfg, plan = proposal
        changed = []
        for mid, candidate in candidates.items():
            live = self.get(mid)
            physical = candidate.geometry is not live.geometry or candidate.source_unit != live.source_unit
            if physical and self.layout_locked:
                raise ValueError('Unlock positions before changing physical source scale')
            if physical and live.fixture is not None:
                raise ValueError('Remove the stand before changing its physical scale')
            if physical: changed.append(mid)
        if self.layout_locked and (transforms or cfg != self.layout_config):
            raise ValueError('Unlock positions before changing physical source scale')
        checked = {key:rigid_matrix(T) for key,T in transforms.items()}
        if not set(checked).issubset(self._models): raise ValueError('Unknown transform target')
        # Snapshot only mutable bookkeeping, not heavy mesh arrays. Publish
        # all geometry and transforms before invalidating the review once.
        touched=set(candidates)|set(checked)
        before={mid:dict(self.get(mid).__dict__) for mid in touched}
        state=(self.revision,self.layout_config,self.layout_plan,self._layout_report)
        c1_before={key:(dict(value) if isinstance(value,dict) else value)
                   for key,value in self.c1.__dict__.items()}
        try:
            for mid,candidate in candidates.items():
                live=self.get(mid)
                live.unit_resolution=candidate.unit_resolution
                if mid in changed:
                    live.geometry=candidate.geometry; live.source_unit=candidate.source_unit
                    for attr in ('_layout_bounds_cache','_manual_rotation_bounds'):
                        live.__dict__.pop(attr,None)
                    live.revision+=1
            if changed:
                for mid,T in checked.items():
                    live=self.get(mid)
                    if not np.array_equal(T,live.transform):
                        live.transform=T;live.revision+=1;self.revision+=1
                self.layout_plan=plan;self.layout_config=cfg;self.revision+=1
                self.invalidate_layout()
        except Exception:
            for mid,values in before.items():
                self.get(mid).__dict__.clear();self.get(mid).__dict__.update(values)
            self.revision,self.layout_config,self.layout_plan,self._layout_report=state
            self.c1.__dict__.clear();self.c1.__dict__.update(c1_before)
            raise
        return {mid:self.get(mid) for mid in candidates}

    def propose_unit_change(self, mid, geometry, resolution, *, revision=None):
        candidates, transforms, cfg, plan = self.propose_unit_changes(
            {mid:(geometry, resolution)}, revision=revision)
        return candidates[mid], transforms, cfg, plan

    def commit_unit_change(self, mid, proposal, *, revision):
        candidate, transforms, cfg, plan = proposal
        return self.commit_unit_changes(({mid:candidate}, transforms, cfg, plan), revision=revision)[mid]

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
              'mount_models','commit_preview_mounts','unmount_models','commit_manual','commit_unit_change','compact_preview',
              'set_global_path','set_individual_path'):
    setattr(Workspace, _name, _c1_mutation(getattr(Workspace, _name)))
