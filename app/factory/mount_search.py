"""Fast B4 preview preparation; no comprehensive validation in Apply.

All inputs are immutable worker snapshots. One proposal per shared source
geometry and requested MountSpec per operation. The live workspace is updated
only by a revision-checked UI-thread commit. Review remains authoritative.
"""
from dataclasses import replace

import numpy as np

from .layout import propose_transforms
from .mounting import propose_mount
from .workspace import rigid_matrix


def support_centre_offset(mesh,transform,fixture):
    """Dimensionless horizontal geometric-centre offset, not mass balance."""
    R=np.asarray(transform)[:3,:3]
    posts=[p for p in fixture.parts if p.name=='post']
    if not posts: return float('inf')
    vertices=(np.asarray(mesh.vertices)-fixture.contact)@R.T
    centre=(np.average(np.asarray(mesh.triangles_center),axis=0,weights=np.asarray(mesh.area_faces))-fixture.contact)@R.T
    xy=np.array([p.centre[:2] for p in posts]); spans=np.maximum(np.ptp(vertices[:,:2],axis=0),1e-6)
    return float(np.linalg.norm((xy.mean(axis=0)-centre[:2])/spans))


def prepare_preview_mounts(models, ids, spec, config, cancelled=lambda:False):
    models=tuple(models); ids=set(ids)
    if not config.confirmed_mm: raise ValueError('Normalized millimetre geometry is required before mounting')
    if not ids or not ids.issubset({m.model_id for m in models}):
        raise ValueError('Select valid workpieces')
    from .mounting import MountSpec
    if isinstance(spec,dict):
        if set(spec)!=ids or any(not isinstance(v,MountSpec) for v in spec.values()):
            raise ValueError('Expected one valid mounting specification per selected workpiece')
        specs=spec
    else:
        if not isinstance(spec,MountSpec): raise ValueError('Invalid mounting specification')
        if spec.seed is not None and len(ids)!=1:
            raise ValueError('A manual triangle applies to one workpiece only')
        specs={mid:spec for mid in ids}
    proposals=[]; cache={}
    def check():
        if cancelled(): raise InterruptedError('Mounting cancelled')
    for model in models:
        check()
        if model.model_id not in ids:
            proposals.append(model); continue
        current_spec=specs[model.model_id]
        # Geometry identity alone is insufficient for mixed mounting settings.
        key=(id(model.geometry),current_spec)
        if key not in cache:
            T,fixture=propose_mount(model,current_spec,cancelled=cancelled,allow_adaptive_preview=True)
            from .contact_geometry import (
                ContactAnalysis,
                adaptive_fixture,
                planar_fixture_clear,
            )
            from .mounting import alternative_mounts
            mesh=model.geometry.trimesh_mesh
            def fit(T,fixture, mesh=mesh, current_spec=current_spec, model=model):
                check()
                analysis=ContactAnalysis(mesh,T[:3,:3],fixture.contact,current_spec.height)
                if planar_fixture_clear(model,T,fixture,cancelled,analysis): return fixture
                fitted=adaptive_fixture(model,T,fixture,cancelled,analysis)
                return fitted if fitted is not fixture else None
            fitted=fit(T,fixture)
            automatic_dimensions=current_spec.seed is None and not current_spec.pad_width and not current_spec.post_width
            best=support_centre_offset(mesh,T,fitted) if fitted is not None and automatic_dimensions else float('inf')
            # If the first feasible support set is markedly one-sided, compare
            # a bounded set of alternate source anchors. Named sides remain
            # fixed; Automatic may examine other eligible sides. Never trade a
            # proven support for an unproved or less central alternative.
            if automatic_dimensions and (fitted is None or best>.20):
                for altT,alt in alternative_mounts(model,current_spec,fixture,cancelled,diverse=fitted is not None):
                    candidate=fit(altT,alt)
                    if candidate is None: continue
                    score=support_centre_offset(mesh,altT,candidate)
                    if fitted is None or score<best:
                        fitted,T,best=candidate,altT,score
                    if best<=.12: break
            if fitted is None:
                raise ValueError(f'[MNT-003] {model.name}: no clear support configuration for {current_spec.side} / {current_spec.stand}, '
                                 f'angles {current_spec.angles}, height {current_spec.height:g} mm. '
                                 'The bounded search did not establish a complete contact footprint and clear support volume. '
                                 'Previous mounting retained; try another side, angle, height or manual contact.')
            fixture=fitted
            cache[key]=(rigid_matrix(T),fixture)
        T,fixture=cache[key]
        # B4's anchor is the source contact transformed by the instance's old
        # pose, with its Z replaced by the requested height. Reproduce it for
        # each duplicate (including hidden workpieces) before arranging.
        T=T.copy()
        anchor=model.transform[:3,:3]@fixture.contact+model.transform[:3,3]
        anchor[2]=current_spec.height
        T[:3,3]=anchor-T[:3,:3]@fixture.contact
        candidate=replace(model,transform=rigid_matrix(T),fixture=fixture)
        if config.manual and model.fixture is not None and getattr(model.fixture,'yaw_steps',0):
            from .manual_layout import rotated
            candidate=rotated(candidate,model.fixture.yaw_steps)
        proposals.append(candidate)
    check()
    if config.manual:
        from .manual_layout import resolve_local_layout
        transforms,plan=resolve_local_layout(proposals,config,cancelled=cancelled)
    else:
        transforms,plan=propose_transforms((m for m in proposals if m.visible or config.floor_x is not None),config)
    check()
    return tuple(proposals),transforms,plan
