"""B-50 through B-60: exact repair, support assemblies, review and Phase C contract."""
import hashlib
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
import pytest
import trimesh

from app.factory.boundary_repair import diagnose_near_seams
from app.factory.contact_geometry import adaptive_assembly_issues, adaptive_fixture
from app.factory.layout import LayoutConfig
from app.factory.mount_search import prepare_preview_mounts, support_centre_offset
from app.factory.mounting import MountSpec, box_part, propose_mount, tapered_adapter
from app.factory.topology import analyze_mesh
from app.factory.topology_report import review_groups
from app.factory.validation import (
    Finding,
    Report,
    Status,
    preview_eligibility,
    validate_layout,
    validate_model,
)
from app.factory.workspace import Workspace
from tests.test_factory_b3_shutdown import method
from tests.test_factory_b52 import panel
from tests.test_factory_layout import configure, geometry, workspace


def t_junction(offset=0.):
    m=trimesh.creation.box(extents=[100.]*3); a,b,c=m.faces[0]
    midpoint=(m.vertices[a]+m.vertices[b])/2; midpoint[2]+=offset
    v=np.vstack((m.vertices,midpoint)); f=np.vstack((m.faces[1:],[[a,len(v)-1,c],[len(v)-1,b,c]]))
    return trimesh.Trimesh(vertices=v,faces=f,process=False)


def assert_source_surface_preserved(source,report):
    working,ids=report.working_mesh(include_inferred=False)
    assert len(ids)==len(working.faces) and np.all(ids>=0) and np.all(ids<len(source.faces))
    assert set(map(tuple,working.vertices)).issubset(set(map(tuple,source.vertices)))
    # Every retained source face is partitioned into its original plane/area.
    for i in np.unique(ids):
        got=working.triangles[ids==i]; tri=source.triangles[i]
        normal=source.face_normals[i]
        np.testing.assert_allclose((got-tri[0])@normal,0.,atol=1e-8,rtol=0.)
        np.testing.assert_allclose(working.area_faces[ids==i].sum(),source.area_faces[i],rtol=1e-9,atol=1e-8)
    return working,ids


def test_exact_t_junction_becomes_closed_without_moving_vertices():
    m=t_junction(); v=m.vertices.copy(); f=m.faces.copy(); assert not m.is_watertight
    r=analyze_mesh(m); assert r.seam_splits==1 and r.status=='REPAIRED'
    w,ids=assert_source_surface_preserved(m,r)
    assert w.is_watertight and w.is_winding_consistent and w.volume==pytest.approx(100.**3)
    assert len(set(ids))==len(m.faces)
    np.testing.assert_array_equal(v,m.vertices); np.testing.assert_array_equal(f,m.faces)


def test_exact_reconstruction_disabled_with_repair_off():
    r=analyze_mesh(t_junction(),repair=False)
    assert not r.solid_components and r.seam_splits==0


def test_near_seam_is_diagnostic_not_automatic_weld():
    v=np.array([[0.,0.,0.],[10.,0.,0.],[0.,5.,0.],[10.,-.0005,0.],[0.,-.0005,0.],[10.,-5.,0.]])
    m=trimesh.Trimesh(vertices=v,faces=[[0,1,2],[3,4,5]],process=False)
    n,gap=diagnose_near_seams(m.vertices,m.faces,.05)
    assert n==1 and gap==pytest.approx(.0005)
    r=analyze_mesh(m); assert r.near_seam_pairs==1 and not r.seam_splits and not r.solid_components
    assert_source_surface_preserved(m,r)


def test_ambiguous_near_seams_are_not_paired():
    v=np.array([[0.,0.,0.],[10.,0.,0.],[0.,5.,0.],[10.,-.001,0.],[0.,-.001,0.],[10.,-5.,0.],[10.,-.002,0.],[0.,-.002,0.],[10.,-6.,0.]])
    m=trimesh.Trimesh(vertices=v,faces=[[0,1,2],[3,4,5],[6,7,8]],process=False)
    assert diagnose_near_seams(m.vertices,m.faces,.05)==(0,0.)


def test_uniquely_assigned_shared_edge_sheets_separate_but_touching_remains_uncertain():
    a=trimesh.creation.box(); b=a.copy(); b.apply_translation([1.,1.,0.]); m=trimesh.util.concatenate((a,b))
    r=analyze_mesh(m); assert r.sheet_edges_separated==1 and len(r.components)==2
    assert all(c.nonmanifold_edges==0 and c.nonmanifold_vertices>0 for c in r.components)
    assert not r.solid_components
    assert_source_surface_preserved(m,r)


def test_pinched_open_component_vertex_fans_split_without_certifying_touch():
    v=np.array([[0.,0.,0.],[1.,0.,0.],[1.,1.,0.],[2.,1.,0.],[2.,2.,0.]])
    m=trimesh.Trimesh(vertices=v,faces=[[0,1,2],[2,1,3],[2,3,4],[4,3,0]],process=False)
    r=analyze_mesh(m); assert r.vertex_fans_split>=1 and not r.solid_components
    assert_source_surface_preserved(m,r)


@pytest.mark.parametrize('factory',[lambda:trimesh.creation.icosphere(subdivisions=1,radius=20),panel,lambda:trimesh.creation.annulus(r_min=20.,r_max=40.,height=15.),lambda:trimesh.creation.box(extents=[30,50,70])])
def test_original_curvature_holes_and_surface_area_preserved(factory):
    m=factory(); r=analyze_mesh(m); w,ids=assert_source_surface_preserved(m,r)
    assert len(set(ids))==len(m.faces) and not any(c.caps for c in r.components)
    assert w.area==pytest.approx(m.area)
    if m.is_watertight: assert w.is_watertight


def test_inferred_closure_provenance_and_visual_only_exclusion():
    big=trimesh.creation.box(extents=[1000.]*3)
    small=trimesh.Trimesh(vertices=[[0,0,0],[.25,0,0],[0,.25,0],[0,0,.25]],faces=[[0,2,1],[0,1,3],[0,3,2]],process=False)
    small.apply_translation([900.,0.,0.]); m=trimesh.util.concatenate((big,small))
    r=analyze_mesh(m); w,ids=r.working_mesh(); original,paint_ids=r.working_mesh(False)
    assert len(r.solid_components)==1 and len(r.unresolved_components)==1
    assert (ids<0).sum()==1 and w.is_watertight and not original.is_watertight
    assert np.all(paint_ids>=0) and len(paint_ids)==len(m.faces)
    assert not r.unresolved_components[0].verified_solid


def test_import_worker_keeps_source_and_separate_working_surface(tmp_path):
    from app.factory.units import normalize_mesh_mm, source_unit_for
    p=tmp_path/'t.stl'; p.write_bytes(b'immutable input'); sha=hashlib.sha256(p.read_bytes()).hexdigest(); m=t_junction()
    pre=lambda mesh,*a,**k:NS(trimesh_mesh=mesh)
    run=method('app/factory/importer.py','ImportWorker','run',Path=Path,source_unit_for=source_unit_for,normalize_mesh_mm=normalize_mesh_mm,analyze_mesh=analyze_mesh)
    worker=NS(requests=(NS(path=str(p),source_unit='mm',quantity=1,up_axis=2),),dependencies=lambda:(None,lambda path:m,pre,None),repair=True,cache={},isInterruptionRequested=lambda:False,loaded=NS(emit=Mock()),failed=NS(emit=Mock()),progress=NS(emit=Mock()))
    run(worker); worker.failed.emit.assert_not_called(); g=worker.loaded.emit.call_args.args[1]
    assert g.factory_working_mesh.is_watertight and not g.trimesh_mesh.is_watertight
    assert not g.factory_working_source_ids.flags.writeable
    assert hashlib.sha256(p.read_bytes()).hexdigest()==sha


def test_scene_reconstructed_surface_and_inferred_caps_are_separate():
    display=object(); source=object(); caps=object(); a=Mock(); c=Mock()
    plotter=NS(add_mesh=Mock(side_effect=[a,c]),remove_actor=Mock())
    scene=NS(_factory_actors={},_factory_models={},_repair_actors={},_colors={'mesh':'#000000'},plotter=plotter)
    m=NS(model_id='a',geometry=NS(pyvista_mesh=source,factory_display_mesh=display,factory_inferred_mesh=caps),transform=np.eye(4),visible=True)
    method('app/factory/scene.py','FactoryScene','add_workpiece',apply_mesh_style=Mock())(scene,m)
    assert plotter.add_mesh.call_args_list[0].args[0] is display
    assert plotter.add_mesh.call_args_list[1].args[0] is caps
    assert plotter.add_mesh.call_args_list[1].kwargs['pickable'] is False
    c.SetPickable.assert_called_once_with(False)


def adapter_model():
    w=workspace(1,panel());configure(w);m=w.active
    T,f=propose_mount(m,MountSpec(side='BOTTOM',base_width=400.,base_depth=400.));m.transform=T;m.fixture=adaptive_fixture(m,T,f)
    return m


def test_independent_post_width_and_taper_proof():
    m=adapter_model(); f=m.fixture
    post=next(p for p in f.parts if p.name=='post'); pad=next(p for p in f.parts if p.name=='pad'); adapter=next(p for p in f.parts if p.name=='adapter')
    assert post.half[0]*2==pytest.approx(48.) and pad.contact_footprint.width<48.
    assert post.vertices[:,2].max()==pytest.approx(adapter.vertices[:,2].min())
    assert adapter.vertices[:,2].max()==pytest.approx(pad.contact_footprint.bottom)
    assert not adaptive_assembly_issues(f)
    assert [x.code for x in validate_model(m)]==['TOP-001']


@pytest.mark.parametrize('defect',['missing_adapter','narrow_post','gap','overlap'])
def test_tampered_adaptive_assembly_rejected(defect):
    m=adapter_model(); f=m.fixture; p=next(p for p in f.parts if p.name=='post'); a=next(p for p in f.parts if p.name=='adapter')
    if defect=='missing_adapter': parts=tuple(q for q in f.parts if q is not a)
    elif defect=='narrow_post': parts=tuple(box_part('post',p.centre,[8.,8.,p.half[2]*2]) if q is p else q for q in f.parts)
    elif defect=='gap': parts=tuple(box_part('post',p.centre-[0.,0.,5.],p.half*2) if q is p else q for q in f.parts)
    else: parts=f.parts+(p,)
    m.fixture=replace(f,parts=parts)
    assert any(x.status==Status.INVALID and x.code=='MNT-003' for x in validate_model(m))


def test_taper_is_closed_convex_and_volume_matches_frustum():
    part=tapered_adapter((4.,7.),10.,30.,40.,10.)
    mesh=trimesh.Trimesh(vertices=part.vertices,faces=part.faces,process=False)
    assert mesh.is_watertight and mesh.is_winding_consistent and mesh.is_convex
    assert mesh.volume==pytest.approx(20*(40**2+40*10+10**2)/3)


@pytest.mark.parametrize('stand',['Pedestal','Dual post','Frame'])
@pytest.mark.parametrize('angles',[(30.,30.,30.),(30.,45.,25.)])
def test_mixed_sizes_combined_rotation_and_locked_review(stand,angles):
    w=Workspace()
    for i,m in enumerate([trimesh.creation.box(extents=[600.,280.,140.]),trimesh.creation.box(extents=[160.,120.,80.]),trimesh.creation.box(extents=[900.,380.,200.])]):
        g=geometry(m); g.topology_report=analyze_mesh(m); w.add(w.make_instances(f'part{i}.stl',g,1,source_unit='mm')[0])
    configure(w); ids=tuple(m.model_id for m in w.ordered_models());w.select(ids)
    originals=[m.geometry.trimesh_mesh.vertices.copy() for m in w.ordered_models()]
    spec=MountSpec(side='BOTTOM',stand=stand,angles=angles)
    initial=[support_centre_offset(m.geometry.trimesh_mesh,*propose_mount(m,spec)) for m in w.ordered_models()]
    p=prepare_preview_mounts(w.ordered_models(),ids,spec,w.layout_config)
    w.commit_preview_mounts(p,ids,w.revision); configure(w,True)
    w.layout_report=validate_layout(w.ordered_models(),w.layout_config,True,w.revision)
    assert w.layout_report.status==Status.VALID and w.preview_eligibility()[0]
    for m,v,baseline in zip(w.ordered_models(),originals,initial):
        np.testing.assert_array_equal(m.geometry.trimesh_mesh.vertices,v)
        np.testing.assert_allclose(m.transform[:3,:3].T@m.transform[:3,:3],np.eye(3),atol=1e-8)
        assert support_centre_offset(m.geometry.trimesh_mesh,m.transform,m.fixture)<=baseline+1e-8


def test_classification_and_explicit_intent_do_not_waive_review():
    w=workspace(1,panel());configure(w);m=w.active; m.geometry.topology_report=analyze_mesh(m.geometry.trimesh_mesh)
    assert m.geometry.topology_report.representation=='OPEN_SURFACE_CANDIDATE'
    r=w.revision; w.set_surface_intent([m.model_id],'OPEN_SURFACE');assert w.revision==r+1 and m.surface_intent=='OPEN_SURFACE'
    assert w.layout_report.status==Status.NOT_CHECKED and not w.preview_eligibility()[0]
    configure(w,True)
    with pytest.raises(ValueError): w.set_surface_intent([m.model_id],'SOLID')
    assert not w.preview_eligibility()[0]


@pytest.mark.parametrize('status,codes,allowed',[
    (Status.VALID,(),True),(Status.UNCERTAIN,('TOP-001',),True),(Status.UNCERTAIN,('TOP-001','TOP-001'),True),
    (Status.UNCERTAIN,('TOP-001','MNT-001'),False),(Status.UNCERTAIN,('TOP-001','GEO-002'),False),
    (Status.UNCERTAIN,('CLR-002',),False),(Status.UNCERTAIN,(None,),False),(Status.UNCERTAIN,(),False),
    (Status.INVALID,('TOP-001',),False),(Status.NOT_CHECKED,(),False)])
def test_structured_preview_gate(status,codes,allowed):
    fs=tuple(Finding(status,'a','containment cannot be certified',code) for code in codes)
    r=Report(status,fs,7,('a','b'))
    assert preview_eligibility(r,True,7,('a','b'))[0] is allowed
    assert not preview_eligibility(r,False,7,('a','b'))[0]
    assert not preview_eligibility(r,True,8,('a','b'))[0]
    assert not preview_eligibility(r,True,7,('a','b','c'))[0]


def test_grouped_report_includes_all_models_and_structured_findings():
    w=workspace(2,panel()); a,b=w.ordered_models(); a.geometry.topology_report=analyze_mesh(a.geometry.trimesh_mesh);b.visible=False
    report=Report(Status.UNCERTAIN,(Finding(Status.UNCERTAIN,a.model_id,'topology','TOP-001'),Finding(Status.UNCERTAIN,'','clearance','CLR-002')),4)
    groups=review_groups(w.ordered_models(),report)
    assert [g.name for g in groups]==['Layout / general',a.name,b.name]
    assert groups[1].result=='UNCERTAIN' and groups[2].result=='No local findings'
    assert groups[1].findings[0].code=='TOP-001' and groups[2].topology is a.geometry.topology_report


def test_review_ui_source_is_grouped_and_caps_are_never_pickable():
    root=Path(__file__).resolve().parents[1]
    controller=(root/'app/factory/controller.py').read_text(encoding='utf-8')
    assert 'QTreeWidgetItem' in controller and 'Copy Report' in controller and 'topology.details()' in controller
    assert 'Geometry Type' in controller and 'Phase C preview' in controller


def test_declared_surface_actual_review_remains_restricted():
    w=workspace(1,panel()); configure(w);m=w.active; m.geometry.topology_report=analyze_mesh(m.geometry.trimesh_mesh)
    w.set_surface_intent([m.model_id],'OPEN_SURFACE'); ids=(m.model_id,);w.select(ids)
    p=prepare_preview_mounts(w.ordered_models(),ids,MountSpec(side='BOTTOM'),w.layout_config)
    w.commit_preview_mounts(p,ids,w.revision);configure(w,True)
    w.layout_report=validate_layout(w.ordered_models(),w.layout_config,True,w.revision)
    allowed,reason=w.preview_eligibility()
    assert allowed and 'Restricted' in reason and 'export blocked' in reason
    assert w.layout_report.status==Status.UNCERTAIN and {x.code for x in w.layout_report.findings}=={'TOP-001'}
    w.configure_layout(w.layout_config,False); assert not w.preview_eligibility()[0]


def test_incomplete_review_cannot_authorize_preview():
    assert not preview_eligibility(Report(Status.VALID,(),7),True,7)[0]
    assert not preview_eligibility(Report(Status.UNCERTAIN,(Finding(Status.UNCERTAIN,'a','topology','TOP-001'),),7),True,7)[0]
