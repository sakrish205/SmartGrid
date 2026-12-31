"""Auxiliary topology, local review scope and directional compatibility regression."""
import hashlib
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
import pytest
import trimesh

from app.factory.contact_geometry import ContactAnalysis
from app.factory.mount_search import prepare_preview_mounts
from app.factory.mounting import (
    MountSpec,
    _candidate_seeds,
    box_part,
    propose_mount,
    side_vector,
)
from app.factory.topology import analyze_mesh
from app.factory.topology_report import finding_details
from app.factory.validation import (
    Finding,
    Status,
    topology_fixture_scope,
    validate_model,
)
from tests.test_factory_b3_shutdown import method
from tests.test_factory_layout import configure, workspace


def mount(mesh, side='BOTTOM', stand='Pedestal', angles=(0.,0.,0.)):
    w=workspace(1,mesh); configure(w); m=w.active
    m.geometry.topology_report=analyze_mesh(mesh)
    ids=(m.model_id,); w.select(ids)
    p=prepare_preview_mounts(w.ordered_models(),ids,MountSpec(side=side,stand=stand,angles=angles),w.layout_config)
    w.commit_preview_mounts(p,ids,w.revision)
    return w.active


def test_clean_box_topology_and_signed_volume():
    mesh=trimesh.creation.box(extents=[20.,30.,40.]); mesh.apply_translation([1e6,-2e6,3e6])
    v,f=mesh.vertices.copy(),mesh.faces.copy(); r=analyze_mesh(mesh)
    assert r.status=='CLOSED' and len(r.solid_components)==1
    assert r.solid_components[0].signed_volume_mm3==pytest.approx(24000.,rel=1e-12)
    assert not r.solid_components[0].vertices.flags.writeable
    assert not r.solid_components[0].faces.flags.writeable
    np.testing.assert_array_equal(v,mesh.vertices); np.testing.assert_array_equal(f,mesh.faces)


def test_exact_welding_duplicate_and_degenerate_cleanup_preserve_source():
    box=trimesh.creation.box(extents=[20.,30.,40.]); v=np.asarray(box.vertices); f=np.asarray(box.faces)
    new_v=np.vstack((v,v[f[0,0]])); new_f=f.copy(); new_f[0,0]=len(v)
    new_f=np.vstack((new_f,new_f[1],(0,0,1)))
    m=trimesh.Trimesh(vertices=new_v,faces=new_f,process=False)
    report=analyze_mesh(m)
    assert report.status=='REPAIRED' and len(report.solid_components)==1
    assert (report.merged_vertices,report.duplicate_faces,report.degenerate_faces)==(1,1,1)
    assert report.solid_components[0].signed_volume_mm3==pytest.approx(24000.)
    np.testing.assert_array_equal(m.vertices,new_v); np.testing.assert_array_equal(m.faces,new_f)
    disabled=analyze_mesh(m,repair=False)
    assert not disabled.solid_components and disabled.merged_vertices==disabled.duplicate_faces==disabled.degenerate_faces==0


def test_winding_repair_only_in_auxiliary_copy():
    m=trimesh.creation.box(); f=m.faces.copy(); f[0]=f[0,::-1]; m.faces=f.copy()
    assert not m.is_winding_consistent
    assert not analyze_mesh(m,False).solid_components
    r=analyze_mesh(m,True)
    assert r.status=='REPAIRED' and r.winding_repairs>=1 and r.solid_components[0].signed_volume_mm3==pytest.approx(1.)
    np.testing.assert_array_equal(m.faces,f)


def test_negative_volume_orientation_repaired():
    m=trimesh.creation.box(); m.invert(); before=m.faces.copy()
    assert not analyze_mesh(m,False).solid_components
    r=analyze_mesh(m); assert r.status=='REPAIRED' and r.solid_components[0].signed_volume_mm3==pytest.approx(1.)
    np.testing.assert_array_equal(before,m.faces)


def test_nonmanifold_edge_not_split_away_or_certified():
    m=trimesh.creation.box(); f=m.faces.copy(); edge=f[0,:2]; v=np.vstack((m.vertices,[3.,3.,3.]))
    m=trimesh.Trimesh(vertices=v,faces=np.vstack((f,(*edge,len(v)-1))),process=False)
    r=analyze_mesh(m)
    assert len(r.components)==1 and r.components[0].nonmanifold_edges>=1 and not r.solid_components


def test_vertex_touching_shells_remain_ambiguous():
    a=trimesh.creation.box(); b=a.copy(); b.apply_translation([1.,1.,1.])
    r=analyze_mesh(trimesh.util.concatenate((a,b)))
    assert len(r.components)==2 and all(c.nonmanifold_vertices>=1 for c in r.components)
    assert not r.solid_components


def test_inferred_tiny_cap_never_certifies_source():
    big=trimesh.creation.box(extents=[1000.,1000.,1000.])
    small=trimesh.Trimesh(vertices=[[0,0,0],[.25,0,0],[0,.25,0],[0,0,.25]],
                         faces=[[0,2,1],[0,1,3],[0,3,2],[1,2,3]],process=False)
    small.update_faces([True,True,True,False]); small.apply_translation([900,0,0])
    source=trimesh.util.concatenate((big,small)); f=source.faces.copy(); v=source.vertices.copy()
    r=analyze_mesh(source)
    assert len(r.solid_components)==1 and len(r.unresolved_components)==1
    c=r.unresolved_components[0]
    assert c.caps==1 and c.capped_loops==1 and c.boundary_edges==0 and c.closed and not c.verified_solid
    np.testing.assert_array_equal(f,source.faces); np.testing.assert_array_equal(v,source.vertices)


def test_large_open_boundary_preserved():
    m=trimesh.creation.box(extents=[1800.,500.,600.]); m.update_faces(m.face_normals[:,2]<.99)
    r=analyze_mesh(m)
    assert r.status=='OPEN/AMBIGUOUS' and r.components[0].boundary_edges==4
    assert r.components[0].caps==0 and r.components[0].boundary_diameter_mm>100.


def test_small_fragment_outside_fixture_does_not_disable_closed_body_review():
    box=trimesh.creation.box(extents=[1800.,500.,600.])
    fragment=trimesh.Trimesh(vertices=[[700,100,-301],[700.2,100,-301],[700,100.2,-301]],faces=[[0,2,1]],process=False)
    m=mount(trimesh.util.concatenate((box,fragment)))
    r=m.geometry.topology_report
    assert r.status=='PARTIAL' and not r.source_watertight
    unresolved,scoped=topology_fixture_scope(m,r)
    assert not unresolved and len(scoped)==1 and scoped[0].isolated_fragment
    assert not validate_model(m)
    # Put a fixture volume directly on the original fragment. The fragment
    # becomes relevant and all original triangles still participate in checks.
    f=m.fixture; xy=(fragment.vertices.mean(axis=0)-f.contact)@m.transform[:3,:3].T+[0.,0.,f.spec.height]
    bad=box_part('unexpected',xy,[2.,2.,2.]); m.fixture=replace(f,parts=f.parts+(bad,))
    assert len(topology_fixture_scope(m,r)[0])==1
    findings=validate_model(m)
    assert any(x.status==Status.INVALID and 'unexpected' in x.message for x in findings)
    assert any(x.status==Status.UNCERTAIN and 'containment cannot be certified' in x.message for x in findings)


def test_closed_component_containment_detected_even_with_open_component():
    box=trimesh.creation.box(extents=[1800.,500.,600.])
    shell=trimesh.Trimesh(vertices=[[1500.,0,0],[1700.,0,0],[1500.,200,0]],faces=[[0,1,2]],process=False)
    m=mount(trimesh.util.concatenate((box,shell))); f=m.fixture
    assert len(m.geometry.topology_report.solid_components)==1 and len(m.geometry.topology_report.unresolved_components)==1
    center=(box.centroid-f.contact)@m.transform[:3,:3].T+[0.,0.,f.spec.height]
    m.fixture=replace(f,parts=f.parts+(box_part('enclosed part',center,[10.,10.,10.]),))
    findings=validate_model(m)
    assert any(x.status==Status.INVALID and 'inside workpiece volume' in x.message for x in findings)
    assert any(x.status==Status.UNCERTAIN and 'component' in x.message for x in findings)


def test_cancelled_topology_does_not_return_partial_success():
    with pytest.raises(InterruptedError): analyze_mesh(trimesh.creation.box(),cancelled=lambda:True)


@pytest.mark.parametrize('curvature',[(.001,.002),(-.001,-.002),(.001,-.002)])
def test_concave_convex_and_mixed_contact_geometry(curvature):
    # Downward-facing triangulated surface: bowl, dome, and saddle. Contact
    # geometry follows the source triangles; topology never fills the sheet.
    n=17; x=np.linspace(-80.,80.,n); a,b=curvature
    v=np.array([(p,q,a*p*p+b*q*q) for q in x for p in x]); f=[]
    for j in range(n-1):
        for i in range(n-1):
            k=j*n+i; f.extend(((k,k+n,k+1),(k+1,k+n,k+n+1)))
    mesh=trimesh.Trimesh(vertices=v,faces=f,process=False); report=analyze_mesh(mesh)
    assert not report.solid_components and not any(c.caps for c in report.components)
    cap_v,cap_f,proof=ContactAnalysis(mesh,np.eye(3),np.zeros(3),800.).cap((1.,2.),24.)
    cap=trimesh.Trimesh(vertices=cap_v,faces=cap_f,process=False)
    assert cap.is_watertight and cap.is_winding_consistent and cap.volume>0 and len(proof.face_ids)>2
    np.testing.assert_array_equal(mesh.vertices,v); np.testing.assert_array_equal(mesh.faces,f)


@pytest.mark.parametrize('side',['LEFT','RIGHT','TOP','BOTTOM','FRONT','REAR'])
@pytest.mark.parametrize('stand',['Pedestal','Dual post','Frame'])
def test_all_named_directions_and_stands(side,stand):
    m=mount(trimesh.creation.box(extents=[400.,300.,500.]),side,stand,(20.,-10.,15.))
    assert m.fixture.spec.side==side and m.fixture.spec.stand==stand
    assert m.fixture.normal@side_vector(side,2)>.99
    assert not validate_model(m)


def test_fallback_seed_ranking_prefers_aligned_exterior_without_dropping_direction():
    # Central and broader search remain direction-facing and bounded. The
    # fallback cannot consider the opposite-facing normal or extreme tips.
    m=trimesh.creation.box(extents=[1800.,500.,600.]); direction=np.array([0.,-1.,0.])
    for central_only in (True,False):
        ids=list(_candidate_seeds(m,direction,central_only))
        assert ids and len(ids)<=24
        assert np.all(m.face_normals[ids]@direction>=np.cos(np.deg2rad(55)))


def test_floor_rejection_explains_requested_height():
    w=workspace(1,trimesh.creation.box(extents=[1800.,500.,600.]))
    with pytest.raises(ValueError,match='contact height at least'):
        propose_mount(w.active,MountSpec(side='BOTTOM',height=1.,angles=(0.,60.,0.)))


def test_structured_diagnostics_include_code_impact_and_action():
    text=finding_details(Finding(Status.UNCERTAIN,'a','part: containment cannot be certified; 17 boundary edges'))
    assert 'TOP-001' in text and '17 boundary edges' in text and 'Impact:' in text and 'Action:' in text
    assert 'MNT-002' in finding_details(Finding(Status.INVALID,'a','part: Unintended workpiece contact with post'))


def test_import_worker_reuses_topology_and_respects_repair_setting(tmp_path):
    # Execute the actual worker body without importing Qt in headless tests.
    from app.factory.units import normalize_mesh_mm, source_unit_for
    path=tmp_path/'part.stl'; path.write_bytes(b'unchanged source'); original=hashlib.sha256(path.read_bytes()).hexdigest()
    mesh=trimesh.creation.box(); loader=Mock(return_value=mesh)
    pre=Mock(side_effect=lambda mesh,*a,**k:NS(trimesh_mesh=mesh))
    analyzer=Mock(wraps=analyze_mesh); cache={}
    request=NS(path=str(path),source_unit='mm',quantity=2,up_axis=2)
    run=method('app/factory/importer.py','ImportWorker','run',Path=Path,source_unit_for=source_unit_for,
               normalize_mesh_mm=normalize_mesh_mm,analyze_mesh=analyzer)
    def worker(repair):
        w=NS(requests=(request,request),dependencies=lambda:(None,loader,pre,None),repair=repair,cache=cache,
             isInterruptionRequested=lambda:False,loaded=NS(emit=Mock()),failed=NS(emit=Mock()),progress=NS(emit=Mock()))
        run(w); w.failed.emit.assert_not_called(); assert w.loaded.emit.call_count==2
        a,b=[x.args[1] for x in w.loaded.emit.call_args_list]; assert a is b
        assert a.topology_report.repair_enabled is repair
        return a
    a=worker(True); b=worker(True); c=worker(False)
    assert a is b and c is not a and loader.call_count==pre.call_count==analyzer.call_count==2
    assert hashlib.sha256(path.read_bytes()).hexdigest()==original


def test_factory_setting_is_not_an_import_dialog_option():
    root=Path(__file__).resolve().parents[1]
    controller=(root/'app/factory/controller.py').read_text(encoding='utf-8')
    main=(root/'app/main_window.py').read_text(encoding='utf-8')
    assert "QSettings('SmartGrid', 'FactoryMode')" in controller
    assert "value('automatic_mesh_repair', True, type=bool)" in controller
    assert 'def configure_factory_settings' in controller and 'Factory Mode Settings...' in main
    import_ui=controller[controller.index('    def request_files('):controller.index('    def start_import(')]
    assert 'Automatic Mesh Repair' not in import_ui
    assert 'Copy Report' in controller and 'topology.details()' in controller
