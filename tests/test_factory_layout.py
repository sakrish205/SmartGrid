"""Phase B numeric, state and geometry regression tests (no GUI dependency)."""
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest
import trimesh

from app.factory.layout import (
    LayoutConfig,
    clearance_violations,
    grid_plan,
    group_bounds,
)
from app.factory.mounting import (
    MountSpec,
    alignment,
    box_part,
    propose_mount,
    select_patch,
    side_vector,
)
from app.factory.validation import Status, validate_layout, validate_model
from app.factory.workspace import PaintSettings, Workspace, rigid_matrix


def geometry(mesh=None,up=2):
    mesh=trimesh.creation.box(extents=[1800.,500.,600.]) if mesh is None else mesh
    return SimpleNamespace(trimesh_mesh=mesh,bbox_min=mesh.bounds[0],bbox_max=mesh.bounds[1],up_axis=up)


def workspace(n=3,mesh=None,up=2):
    w=Workspace(); g=geometry(mesh,up)
    for m in w.make_instances('part.stl',g,n,PaintSettings()): w.add(m)
    return w


def configure(w,locked=False):
    return w.configure_layout(LayoutConfig(gap_x=200.,gap_y=300.,confirmed_mm=True),locked)


@pytest.mark.parametrize('n',[1,2,3,4,6,9,17,100,257])
def test_auto_grid_mixed(n):
    rng=np.random.default_rng(42+n); sizes=rng.uniform(10.,2200.,(n,2))
    cfg=LayoutConfig(gap_x=200.,gap_y=300.)
    p=grid_plan(sizes,cfg); again=grid_plan(sizes,cfg)
    assert p.rows*p.columns>=n and (n<3 or min(p.rows,p.columns)>=2)
    assert sorted(p.order)==list(range(n))
    np.testing.assert_array_equal(p.centres,again.centres)
    assert p.score==again.score and np.isfinite(p.score)
    lo=p.centres-sizes/2; hi=p.centres+sizes/2
    assert not clearance_violations([(str(i),lo[i],hi[i]) for i in range(n)],p.gaps)


@pytest.mark.parametrize('cols',[1,2,3,6])
def test_manual_grid_order(cols):
    p=grid_plan([[1.,2.],[5.,3.],[2.,4.],[3.,2.],[1.,4.],[2.,5.]],LayoutConfig(columns=cols,gap_x=2.,gap_y=3.))
    assert p.columns==cols and p.order==tuple(range(6))
    assert p.rows==(6+cols-1)//cols


@pytest.mark.parametrize('sizes,config',[
    ([],LayoutConfig()),([[1,2,3]],LayoutConfig()),([[-1,2]],LayoutConfig()),
    ([[1,float('nan')]],LayoutConfig()),([[1,2]],LayoutConfig(columns=2)),
    ([[1,2]],LayoutConfig(gap_x=-1)),([[1,2]],LayoutConfig(aspect=0)),
    ([[1,2]],LayoutConfig(gap_y=float('inf')))])
def test_invalid_grid(sizes,config):
    with pytest.raises(ValueError): grid_plan(sizes,config)


def test_flat_footprint_grid():
    p=grid_plan([[0.,100.],[0.,100.]],LayoutConfig(gap_x=0,gap_y=0))
    assert np.isfinite(p.centres).all() and np.isfinite(p.score)


def test_actual_bounds_and_geometry_identity():
    w=workspace(); m=w.active; src=m.geometry.trimesh_mesh
    original=src.vertices.copy(); faces=src.faces.copy()
    from scipy.spatial.transform import Rotation
    T=m.transform.copy(); T[:3,:3]=Rotation.from_euler('xyz',[20,30,40],degrees=True).as_matrix()
    w.set_transform(m.model_id,T)
    lo,hi=group_bounds(m); actual=original@T[:3,:3].T+T[:3,3]
    np.testing.assert_allclose(lo,actual.min(axis=0)); np.testing.assert_allclose(hi,actual.max(axis=0))
    w.arrange_preview()
    assert m.geometry.trimesh_mesh is src
    np.testing.assert_array_equal(src.vertices,original); np.testing.assert_array_equal(src.faces,faces)


def test_visibility_preview_and_lock():
    w=workspace(6); configure(w)
    items=w.ordered_models(); hidden=items[1]; previous=hidden.transform.copy()
    w.set_visible(hidden.model_id,False); w.arrange_preview()
    np.testing.assert_array_equal(hidden.transform,previous)
    assert w.layout_plan.centres.shape==(5,2)
    w.configure_layout(w.layout_config,True)
    assert w.layout_plan.centres.shape==(6,2)
    snapshots={m.model_id:m.transform.copy() for m in items}
    w.isolate(items[2].model_id); w.arrange_preview(); w.restore_visibility(); w.show_all(); w.arrange_preview()
    for m in items: np.testing.assert_array_equal(m.transform,snapshots[m.model_id])
    w.remove(hidden.model_id); w.arrange_preview()
    for m in w.ordered_models(): np.testing.assert_array_equal(m.transform,snapshots[m.model_id])
    with pytest.raises(ValueError): w.add(w.make_instances('new.stl',items[0].geometry,1,PaintSettings())[0])


def test_units_and_failed_configuration_transaction():
    w=workspace(); before=[m.transform.copy() for m in w.ordered_models()]
    with pytest.raises(ValueError): w.configure_layout(LayoutConfig(),True)
    with pytest.raises(ValueError): w.configure_layout(LayoutConfig(gap_x=-1,confirmed_mm=True))
    with pytest.raises(ValueError): w.mount_models(w.selected_ids,MountSpec())
    for m,t in zip(w.ordered_models(),before): np.testing.assert_array_equal(m.transform,t)
    assert not w.layout_locked and w.active.fixture is None


def test_import_invalidates_mm_confirmation():
    w=workspace(); configure(w); assert w.layout_config.confirmed_mm
    w.add(w.make_instances('new.stl',w.active.geometry,1,PaintSettings())[0]); w.arrange_preview()
    assert not w.layout_config.confirmed_mm and w.layout_report.status==Status.NOT_CHECKED
    assert w.layout_plan.gaps==(270.,270.)


@pytest.mark.parametrize('up',[0,1,2])
@pytest.mark.parametrize('side',['BOTTOM','TOP','FRONT','REAR','LEFT','RIGHT'])
def test_mount_named_face_alignment(up,side):
    w=workspace(1,up=up); m=w.active; mesh=m.geometry.trimesh_mesh
    T,fixture=propose_mount(m,MountSpec(side=side,height=1200.))
    rigid_matrix(T)
    np.testing.assert_allclose(T[:3,:3]@fixture.normal,[0,0,-1],atol=1e-10)
    assert np.dot(fixture.normal,side_vector(side,up))>.99
    assert (T[:3,:3]@fixture.contact+T[:3,3])[2]==pytest.approx(1200.)
    assert len(fixture.face_ids)==2
    assert all(p.vertices[:,2].min()>=-1e-10 for p in fixture.parts)
    assert np.allclose(np.asarray(mesh.vertices),trimesh.creation.box(extents=[1800.,500.,600.]).vertices)


@pytest.mark.parametrize('kind,count',[('Pedestal',4),('Dual post',6),('Frame',10)])
def test_fixture_geometry(kind,count):
    w=workspace(1); configure(w)
    w.mount_models(w.selected_ids,MountSpec(stand=kind))
    m=w.active; assert len(m.fixture.parts)==count
    assert sum(p.name=='pad' for p in m.fixture.parts)=={'Pedestal':1,'Dual post':2,'Frame':4}[kind]
    assert all(not p.vertices.flags.writeable for p in m.fixture.parts)
    assert len(m.fixture.face_ids)==2 and not m.settings.paint_mounting_face
    assert group_bounds(m)[0][2]==pytest.approx(0.)
    w.unmount_models(w.selected_ids); assert m.fixture is None and group_bounds(m)[0][2]==pytest.approx(0.)


def test_manual_contact_and_angle():
    w=workspace(1); m=w.active; mesh=m.geometry.trimesh_mesh
    seed=int(np.argmax(mesh.face_normals[:,2])); T,f=propose_mount(m,MountSpec(side='Manual',seed=seed,height=1500.,angles=(20.,15.,35.),include_face=True))
    assert seed in f.face_ids and np.isclose((T[:3,:3]@f.contact+T[:3,3])[2],1500.)
    # Verify local-to-world rigid transform, independent of original mesh origin.
    rigid_matrix(T); np.testing.assert_allclose(T[:3,:3]@f.normal, __import__('scipy').spatial.transform.Rotation.from_euler('xyz',[20,15,35],degrees=True).apply([0,0,-1]),atol=1e-10)


@pytest.mark.parametrize('spec',[MountSpec(height=0),MountSpec(height=10),MountSpec(angles=(90,0,0)),MountSpec(seed=-1),MountSpec(base_width=10,post_width=30),MountSpec(height=float('nan'))])
def test_mount_transaction_failure(spec):
    w=workspace(2); configure(w); snapshots=[m.transform.copy() for m in w.ordered_models()]
    with pytest.raises(ValueError): w.mount_models({m.model_id for m in w.ordered_models()},spec)
    for m,t in zip(w.ordered_models(),snapshots):
        assert m.fixture is None; np.testing.assert_array_equal(m.transform,t)


def test_locked_mount_rejected_and_visibility_keeps_report():
    w=workspace(1); configure(w); w.mount_models(w.selected_ids,MountSpec()); w.configure_layout(w.layout_config,True)
    report=validate_layout(w.ordered_models(),w.layout_config,True,w.revision); assert report.status==Status.VALID
    w.layout_report=report; w.set_visible(w.active_id,False); w.arrange_preview(); assert w.layout_report is report
    with pytest.raises(ValueError): w.unmount_models(w.selected_ids)
    with pytest.raises(ValueError): w.mount_models(w.selected_ids,MountSpec(height=900))
    w.configure_layout(w.layout_config,False); assert w.layout_report.status==Status.NOT_CHECKED


def test_closed_geometry_validation():
    w=workspace(6); configure(w); w.mount_models({m.model_id for m in w.ordered_models()},MountSpec()); w.configure_layout(w.layout_config,True)
    r=validate_layout(w.ordered_models(),w.layout_config,True,w.revision)
    assert r.status==Status.VALID and r.revision==w.revision


def test_open_shell_uncertain():
    mesh=trimesh.creation.box(extents=[800.,500.,300.]); mesh.update_faces(mesh.face_normals[:,2]<.99); mesh.remove_unreferenced_vertices()
    w=workspace(1,mesh); configure(w); w.mount_models(w.selected_ids,MountSpec()); w.configure_layout(w.layout_config,True)
    r=validate_layout(w.ordered_models(),w.layout_config,True,w.revision)
    assert r.status==Status.UNCERTAIN and any('containment' in f.message for f in r.findings)


def test_unintended_solid_interference_detected():
    w=workspace(1); configure(w); w.mount_models(w.selected_ids,MountSpec()); m=w.active
    # Entire small fixture box enclosed in watertight body, no surface crossings.
    f=m.fixture; body_center=(m.transform[:3,:3]@m.geometry.trimesh_mesh.centroid+m.transform[:3,3])-f.translation(m.transform)
    bad=box_part('unexpected',body_center,[10.,10.,10.]); m.fixture=replace(f,parts=f.parts+(bad,))
    findings=validate_model(m)
    assert any(x.status==Status.INVALID and 'inside workpiece' in x.message for x in findings)


def test_overlap_hidden_locked_detected():
    w=workspace(2); configure(w,True); a,b=w.ordered_models(); b.visible=False
    b.transform=a.transform.copy() # deliberately corrupt externally supplied layout
    r=validate_layout(w.ordered_models(),w.layout_config,True,w.revision)
    assert r.status==Status.INVALID and any('clearance violation' in f.message for f in r.findings)


def test_validation_cancellation():
    w=workspace(1); configure(w)
    with pytest.raises(InterruptedError): validate_layout(w.ordered_models(),w.layout_config,False,cancelled=lambda:True)


def test_mount_patch_eligibility_independent():
    w=workspace(2); configure(w); a,b=w.ordered_models()
    w.mount_models({a.model_id},MountSpec(include_face=True))
    assert a.fixture is not None and a.settings.paint_mounting_face and b.fixture is None and not b.settings.paint_mounting_face


def test_ui_source_contract():
    import ast
    from pathlib import Path
    root=Path(__file__).resolve().parents[1]/'app/factory'
    for file in ('layout_ui.py','controller.py','scene.py'): ast.parse((root/file).read_text(encoding='utf-8'))
    source=(root/'controller.py').read_text(encoding='utf-8')
    assert 'self.workspace.arrange_preview()' in source and 'self.workspace.compact_preview()' not in source
    assert 'self.workspace.commit_preview_mounts' in source and 'self.workspace.layout_locked' in source


def test_manual_picker_source_cell_mapping():
    from app.factory.mounting import nearest_source_triangle, source_locator
    mesh=trimesh.creation.box([100.,200.,300.]); locator=source_locator(mesh)
    for i,point in enumerate(mesh.triangles_center):
        assert nearest_source_triangle(locator,point)==i


def test_all_hidden_preview_no_movement():
    w=workspace(6); w.arrange_preview(); snapshot=[m.transform.copy() for m in w.ordered_models()]
    for m in w.ordered_models(): w.set_visible(m.model_id,False)
    assert w.arrange_preview() is None
    for m,t in zip(w.ordered_models(),snapshot): np.testing.assert_array_equal(m.transform,t)


def test_mixed_sizes_and_mounting_envelopes():
    w=workspace(3); g=geometry(trimesh.creation.box([500.,1500.,300.]))
    for m in w.make_instances('other.stl',g,3,PaintSettings()): w.add(m)
    configure(w); ids={m.model_id for m in w.ordered_models()}
    w.mount_models(ids,MountSpec(base_width=2000.,base_depth=1800.,stand='Frame'))
    w.configure_layout(w.layout_config,True)
    assert not clearance_violations([(m.model_id,*group_bounds(m)) for m in w.ordered_models()],w.layout_plan.gaps)


def test_unintended_surface_intersection():
    w=workspace(1); configure(w); w.mount_models(w.selected_ids,MountSpec()); m=w.active
    f=m.fixture
    # Cross the bottom surface, away from the designated pad.
    v=f.translation(m.transform); contact=m.transform[:3,:3]@f.contact+m.transform[:3,3]-v
    bad=box_part('foreign support',contact+[100.,0.,0.],[20.,20.,20.]); m.fixture=replace(f,parts=f.parts+(bad,))
    assert any(x.status==Status.INVALID and 'foreign support' in x.message for x in validate_model(m))


def test_manual_bad_contact_degenerate():
    mesh=trimesh.Trimesh(vertices=[[0,0,0],[1,0,0],[2,0,0]],faces=[[0,1,2]],process=False)
    with pytest.raises(ValueError): select_patch(mesh,[0,0,1],0)


def test_locked_public_transform_guard():
    w=workspace(2); configure(w,True); T=w.active.transform.copy(); T[0,3]+=10
    with pytest.raises(ValueError): w.set_transform(w.active_id,T)
    w.configure_layout(w.layout_config,False); w.set_transform(w.active_id,T)


def test_mounted_elevation_requires_mount_command():
    w=workspace(1); configure(w); w.mount_models(w.selected_ids,MountSpec())
    T=w.active.transform.copy(); T[2,3]+=20
    with pytest.raises(ValueError): w.set_transform(w.active_id,T)
    w.mount_models(w.selected_ids,MountSpec(height=820.)); assert w.active.fixture.spec.height==820.
