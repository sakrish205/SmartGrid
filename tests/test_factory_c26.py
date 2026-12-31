"""C2.6 numeric and import contracts; native subprocess exercises actual Qt UI."""
import os
import struct
import subprocess
import sys
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
import pytest
import trimesh

from app.factory.layout import LayoutConfig, group_bounds
from app.factory.manual_layout import (
    expanded_grid,
    grid_centres,
    grid_reference,
    grid_shape,
    layout_problems,
    pivot_for,
    resolve_local_layout,
    rotated,
    rotation_z,
    snap_centre,
)
from app.factory.mounting import Fixture, MountSpec, box_part
from app.factory.unit_detector import (
    UnitDetection,
    detect_unit,
    import_evidence,
    physical_dimensions_mm,
    resolve_import_unit,
)
from app.factory.units import SOURCE_UNITS, normalize_mesh_mm
from app.factory.workspace import Workpiece, Workspace
from tests.test_factory_layout import geometry

ROOT=Path(__file__).resolve().parents[1]


def cell(positions=((0.,0.),(500.,0.),(0.,500.)),extents=(160.,80.,60.),fixed=True):
    w=Workspace();g=geometry(trimesh.creation.box(extents=extents))
    for i,xy in enumerate(positions):
        m=Workpiece('part.stl',f'part-{i}',g,source_unit='mm')
        m.transform[:3,3]=[*xy,extents[2]/2];w.add(m)
    w.configure_layout(LayoutConfig(confirmed_mm=True,gap_x=20.,gap_y=20.,manual=True,
                                   floor_x=2400. if fixed else None,floor_y=2400. if fixed else None))
    return w


def fixture_for(m,wide=240.,adaptive=False):
    contact=np.array([0.,0.,-30.]);normal=np.array([0.,0.,-1.])
    part=box_part('base',[0.,0.,10.],[wide,100.,20.])
    if adaptive:
        from app.factory.contact_geometry import ContactFootprint
        part=replace(part,contact_footprint=ContactFootprint((1.,2.),20.,(0,),10.))
    return Fixture(MountSpec(height=100.),contact,(0,), (part,),normal)


@pytest.mark.parametrize('steps',range(8))
def test_rotation_proper_and_contact_invariant(steps):
    w=cell(positions=((0.,0.),));m=w.active;m.fixture=fixture_for(m,adaptive=True);m.transform[2,3]=130.
    original=m.transform.copy();before=m.fixture;anchor=pivot_for(m);v=m.geometry.trimesh_mesh.vertices.copy()
    result=rotated(m,steps);R=rotation_z(steps)
    np.testing.assert_allclose(result.transform[:3,:3].T@result.transform[:3,:3],np.eye(3),atol=1e-12)
    np.testing.assert_allclose(pivot_for(result),anchor,atol=1e-12)
    np.testing.assert_allclose(result.fixture.parts[0].vertices,before.parts[0].vertices@R.T,atol=1e-12)
    np.testing.assert_allclose(result.fixture.parts[0].centre,R@before.parts[0].centre,atol=1e-12)
    np.testing.assert_allclose(result.fixture.parts[0].rotation,R@before.parts[0].rotation,atol=1e-12)
    assert result.fixture.parts[0].contact_footprint==before.parts[0].contact_footprint
    np.testing.assert_array_equal(m.transform,original);np.testing.assert_array_equal(m.geometry.trimesh_mesh.vertices,v)
    assert result.transform[2,3]==m.transform[2,3]


def test_eight_steps_return_to_canonical_fixture():
    w=cell(positions=((0.,0.),));m=w.active;m.fixture=fixture_for(m);m.transform[2,3]=130.;start=m.transform.copy();parts=m.fixture.parts
    for _ in range(8):m=rotated(m,1)
    np.testing.assert_allclose(m.transform,start,atol=1e-12)
    assert m.fixture.yaw_steps==0 and m.fixture.canonical_parts is None
    assert m.fixture.parts is parts


def test_snap_and_lock_preserve_unaffected_positions():
    w=cell();models=w.ordered_models();before=[m.transform.copy() for m in models];grid=w.layout_config.manual_grid
    m=models[0];revision=w.revision;w.commit_manual(m.model_id,xy=(-570.,-610.),revision=revision)
    lo,hi=group_bounds(m);np.testing.assert_allclose((lo[:2]+hi[:2])/2,snap_centre((-570.,-610.),grid))
    for live,old in zip(models[1:],before[1:]):np.testing.assert_array_equal(live.transform,old)
    assert m.transform[2,3]==before[0][2,3] and w.layout_config.manual_grid==grid
    now=[m.transform.copy() for m in models];w.configure_layout(w.layout_config,True)
    with pytest.raises(ValueError,match='Unlock'):w.commit_manual(m.model_id,steps=1)
    w.configure_layout(w.layout_config,False)
    for live,old in zip(models,now):np.testing.assert_array_equal(live.transform,old)
    with pytest.raises(ValueError,match='changed'):w.commit_manual(m.model_id,steps=1,revision=revision)


def test_hidden_model_blocks_drag_and_preserves_revision():
    w=cell(positions=((0.,0.),(500.,100.),(0.,500.)));a,b,c=w.ordered_models();w.set_visible(b.model_id,False);old=a.transform.copy();revision=w.revision
    with pytest.raises(ValueError,match='conflicts'):w.commit_manual(a.model_id,xy=(500.,100.))
    np.testing.assert_array_equal(a.transform,old);assert w.revision==revision


def test_fixed_floor_rejects_oversized_rotation():
    w=cell(positions=((0.,0.),),extents=(700.,100.,60.));m=w.active
    w.configure_layout(replace(w.layout_config,floor_x=1000.,floor_y=200.,edge=10.))
    old=m.transform.copy();cfg=w.layout_config;rev=w.revision
    with pytest.raises(ValueError,match='No valid local'):w.commit_manual(m.model_id,steps=2)
    np.testing.assert_array_equal(m.transform,old);assert w.layout_config==cfg and w.revision==rev


def test_local_adjustment_preserves_no_conflict_and_unrelated_model():
    w=cell(positions=((0.,0.),(210.,0.),(-700.,-700.)));a,b,c=w.ordered_models();cfg=w.layout_config
    transforms,_=resolve_local_layout(w.ordered_models(),cfg)
    for m in w.ordered_models():np.testing.assert_array_equal(transforms[m.model_id],m.transform)
    a.fixture=fixture_for(a,wide=350.);a.transform[2,3]=130.
    assert layout_problems(w.ordered_models(),cfg)
    transforms,_=resolve_local_layout(w.ordered_models(),cfg)
    proposed=[replace(m,transform=transforms[m.model_id]) for m in w.ordered_models()]
    assert not layout_problems(proposed,cfg)
    assert sum(not np.array_equal(m.transform,transforms[m.model_id]) for m in w.ordered_models())==1
    np.testing.assert_array_equal(transforms[c.model_id],c.transform)


def test_auto_grid_expands_only_whole_cells_without_rescaling():
    w=cell(positions=((0.,0.),),fixed=False);m=w.active;old=w.layout_config.manual_grid
    candidate=replace(m,transform=m.transform.copy());candidate.transform[0,3]+=old[4]*2
    new=expanded_grid([candidate],w.layout_config)
    assert new[4:]==old[4:] and new[0]<=old[0] and new[1]>old[1]
    assert np.isclose((new[1]-old[1])/old[4],round((new[1]-old[1])/old[4]))
    for point in grid_centres(old):np.testing.assert_allclose(snap_centre(point,new),point,atol=1e-10)


def test_rotated_fixture_snapshot_and_tamper_detection():
    w=cell(positions=((0.,0.),));m=w.active;m.fixture=fixture_for(m);m.transform[2,3]=130.
    from app.factory.c2_snapshots import copy_models
    from app.factory.validation import Status, validate_model
    result=rotated(m,1);snapshot=copy_models([result])[0]
    assert snapshot.fixture.yaw_steps==1
    p=snapshot.fixture.parts[0];v=p.vertices.copy();v[0,0]+=.01
    corrupted=replace(snapshot,fixture=replace(snapshot.fixture,parts=(replace(p,vertices=v),)))
    findings=validate_model(corrupted)
    assert findings and findings[0].status==Status.INVALID and 'rotated fixture evidence mismatch' in findings[0].message


@pytest.mark.parametrize('unit,factor',SOURCE_UNITS.items())
def test_explicit_obj_metadata_and_scaling(tmp_path,unit,factor):
    path=tmp_path/'mesh.obj';path.write_text(f'# source units: {unit}\nv 0 0 0\nv 1 2 3\n')
    d=detect_unit(path);assert d.source_unit==unit and d.status=='DETECTED' and d.scale_to_mm==factor
    mesh=trimesh.creation.box(extents=[1.,2.,3.]);old=mesh.vertices.copy()
    np.testing.assert_allclose(physical_dimensions_mm(mesh.vertices,unit),np.array([1.,2.,3.])*factor)
    out=normalize_mesh_mm(mesh,unit);np.testing.assert_allclose(out.extents,[factor,2*factor,3*factor]);np.testing.assert_array_equal(mesh.vertices,old)


def test_unknown_conflicting_and_size_only_evidence(tmp_path):
    p=tmp_path/'part.obj';p.write_text('# made in mm factory\nv 4.5 1.8 1.5\n')
    d=detect_unit(p);assert d.status=='UNKNOWN' and d.source_unit is None
    guess=import_evidence(d,[4.5,1.8,1.5]);assert guess.status=='ESTIMATED'
    p.write_text('# units: mm\nv 4.5 1.8 1.5\n# units: inches\n')
    assert detect_unit(p).status=='AMBIGUOUS'
    assert import_evidence(detect_unit(p),[4.5,1.8,1.5]).source_unit is None


@pytest.mark.parametrize('format',['ascii','binary'])
def test_stl_unit_metadata(tmp_path,format):
    p=tmp_path/'part.stl'
    if format=='binary':p.write_bytes(b'part units: cm'.ljust(80,b' ')+struct.pack('<I',1)+bytes(50))
    else:p.write_text('solid part units: cm\nfacet normal 0 0 1\nendsolid part\n')
    assert detect_unit(p).source_unit=='cm'


def step_fixture(unit,second=None):
    base=b"#1=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));\n#2=(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.));\n"
    if unit in ('in','ft'):
        name=b'INCH' if unit=='in' else b'FOOT';factor=b'25.4' if unit=='in' else b'304.8'
        base+=b"#3=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE("+factor+b"),#1);\n#4=(CONVERSION_BASED_UNIT('"+name+b"',#3) LENGTH_UNIT() NAMED_UNIT(#9));\n"
    else:
        prefix={'um':b'.MICRO.','mm':b'.MILLI.','cm':b'.CENTI.','m':b'$'}[unit]
        base+=b'#4=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT('+prefix+b',.METRE.));\n'
    base+=b"#5=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#4,#2)) REPRESENTATION_CONTEXT('',''));\n"
    if second:base+=b"#6=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('',''));\n"
    return b'ISO-10303-21;DATA;'+base+b'ENDSEC;END-ISO-10303-21;'


@pytest.mark.parametrize('unit',SOURCE_UNITS)
def test_step_context_length_units_and_no_second_scaling(tmp_path,unit):
    path=tmp_path/'body.step';path.write_bytes(step_fixture(unit));d=detect_unit(path)
    assert d.source_unit==unit and d.status=='DETECTED' and d.already_normalized
    mesh=trimesh.creation.box(extents=[100.,200.,300.]);np.testing.assert_allclose(normalize_mesh_mm(mesh,'STEP').extents,mesh.extents)


def test_step_ambiguous_unused_units_and_quoted_decoy(tmp_path):
    p=tmp_path/'body.stp';p.write_bytes(step_fixture('in',second=True));assert detect_unit(p).status=='AMBIGUOUS'
    p.write_bytes(step_fixture('cm').replace(b'ENDSEC;',b"#91=PRODUCT('GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2))','decoy; name','',());ENDSEC;"))
    assert detect_unit(p).source_unit=='cm'
    p.write_bytes(step_fixture('in').replace(b'25.4',b'42.0'));assert detect_unit(p).status=='UNKNOWN'


def test_large_binary_metadata_scan_and_cancel(tmp_path):
    # Sparse 500 MB file tests metadata I/O only, not CAD tessellation throughput.
    p=tmp_path/'large.stl';n=10_000_000
    with p.open('wb') as f:f.write(b'units: mm'.ljust(80,b' ')+struct.pack('<I',n));f.truncate(84+50*n)
    assert detect_unit(p).source_unit=='mm'
    q=tmp_path/'large.obj';q.write_text('# units: mm\n')
    with pytest.raises(InterruptedError):detect_unit(q,lambda:True)


def test_nonmodal_resolution_retains_estimation_evidence():
    evidence=import_evidence(UnitDetection(None,'UNKNOWN','Missing',None),[4.5,1.8,1.5])
    auto=resolve_import_unit(evidence)
    assert auto.unit=='cm' and not auto.verified and auto.requested=='AUTO'
    manual=resolve_import_unit(evidence,'m')
    assert manual.unit=='m' and manual.verified and manual.detection is evidence


def test_factory_auto_reuses_geometry_cache_and_manual_override(tmp_path):
    from dataclasses import dataclass

    from tests.test_factory_b3_shutdown import method
    @dataclass(frozen=True)
    class Request:
        source_unit:str='AUTO';up_axis:int=2;unit_resolution:object=None
    p=tmp_path/'x.obj';p.write_text('# units: cm\n')
    loader=Mock(side_effect=lambda *a,**k:trimesh.creation.box(extents=[1.,2.,3.]))
    run=method('app/factory/importer.py','ImportWorker','_auto_request',__name__='app.factory.importer',__package__='app.factory')
    w=NS(repair=True,cache={},isInterruptionRequested=lambda:False)
    req,unit,key,raw=run(w,p,Request(),loader,p.stat(),{});assert unit=='cm' and req.unit_resolution.verified and raw is not None
    w.cache[key]=NS(trimesh_mesh=normalize_mesh_mm(raw,unit));req,unit,k,raw=run(w,p,Request(),loader,p.stat(),{})
    assert k==key and raw is None;loader.assert_called_once()
    req,unit,k,raw=run(w,p,Request(source_unit='in'),loader,p.stat(),{})
    assert unit=='in' and k!=key and raw is not None and req.unit_resolution.verified
    np.testing.assert_allclose(normalize_mesh_mm(raw,unit).extents,[25.4,50.8,76.2]);loader.assert_called_once()


def test_obj_fallback_single_load(tmp_path,monkeypatch):
    from app.mesh.loader import load_mesh
    m=trimesh.creation.box();m.update_faces(np.arange(1,len(m.faces)));p=tmp_path/'open.obj';m.export(p)
    original=trimesh.load;spy=Mock(wraps=original);monkeypatch.setattr(trimesh,'load',spy)
    out=load_mesh(str(p),preserve_indexed_obj=True);assert len(out.faces)==len(m.faces);spy.assert_called_once()


def _native_source_unit_child():
    import gc

    from PySide6.QtCore import QCoreApplication, QEvent
    from PySide6.QtWidgets import QApplication, QVBoxLayout, QWidget
    from shiboken6 import delete, isValid

    from app.factory.unit_controls import SourceUnitControl
    app=QApplication([]);app.setQuitOnLastWindowClosed(False);parent=QWidget();layout=QVBoxLayout(parent)
    control=SourceUnitControl(parent);layout.addWidget(control);parent.show();app.processEvents()
    events=[];control.requested.connect(events.append)
    try:
        evidence=UnitDetection(None,'UNKNOWN','Missing',None)
        auto=resolve_import_unit(evidence)
        control.present(auto,NS(bbox_extents=np.array([1.,2.,3.])))
        assert app.activeModalWidget() is None and control.combo.currentData()=='AUTO'
        assert 'Estimated' in control.status.text() and '1 × 2 × 3' in control.toolTip()
        control.combo.activated.emit(control.combo.findData('in'));assert events==['in']
        control.present(resolve_import_unit(evidence,'in'),NS(bbox_extents=np.array([25.4,50.8,76.2])))
        assert control.combo.currentData()=='in' and '25.4×' in control.toolTip()
        assert '25.4 × 50.8 × 76.2' in control.toolTip() and app.activeModalWidget() is None
        step=resolve_import_unit(UnitDetection('in','DETECTED','CAD',25.4,True))
        control.present(step,NS(bbox_extents=np.array([25.4,50.8,76.2])))
        assert not control.combo.isEnabled() and control.status.text()=='CAD → mm'
    finally:
        control.requested.disconnect()
        parent.close()
        if isValid(parent):delete(parent)
        gc.collect();QCoreApplication.sendPostedEvents(None,QEvent.Type.DeferredDelete);app.processEvents();QCoreApplication.sendPostedEvents(None,QEvent.Type.DeferredDelete)
        if isValid(app):delete(app)
        gc.collect()


def test_native_source_unit_ribbon_clean_shutdown():
    env=os.environ.copy();env['QT_QPA_PLATFORM']='offscreen'
    result=subprocess.run([sys.executable,'-X','faulthandler','-u','-c','from tests.test_factory_c26 import _native_source_unit_child; _native_source_unit_child()'],cwd=ROOT,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,errors='replace',timeout=30)
    assert result.returncode==0,result.stdout


@pytest.mark.parametrize('stand',['Pedestal','Dual post','Frame'])
def test_native_rotated_fixture_preserves_independent_review(stand):
    from app.factory.validation import validate_model
    from tests.test_factory_layout import configure, workspace
    w=workspace(1);configure(w);w.mount_models(w.selected_ids,MountSpec(stand=stand));m=w.active
    assert not validate_model(m)
    for angle in (1,2,3,4,5,6,7):assert not validate_model(rotated(m,angle))


def test_rotated_adaptive_fixture_preserves_exact_source_proof():
    from app.factory.validation import Status, validate_model
    from tests.test_factory_b55_final import adapter_model
    m=adapter_model();assert any(p.contact_footprint is not None for p in m.fixture.parts)
    before=validate_model(m)
    assert not any(x.status==Status.INVALID for x in before),before
    for step in (1,3,5,7):
        actual=validate_model(rotated(m,step));assert actual==before,(step,actual,before)


def test_manual_mount_worker_keeps_existing_floor_yaw_and_unaffected_model():
    from app.factory.mount_search import prepare_preview_mounts
    from tests.test_factory_layout import configure, workspace
    w=workspace(2);configure(w);w.configure_layout(replace(w.layout_config,manual=True))
    a,b=w.ordered_models();w.select([a.model_id]);w.mount_models([a.model_id],MountSpec())
    w.commit_manual(a.model_id,steps=1);old_yaw=a.fixture.yaw_steps
    T=b.transform.copy();proposal=prepare_preview_mounts(w.ordered_models(),[a.model_id],replace(a.fixture.spec,height=a.fixture.spec.height+10.),w.layout_config)
    proposed,transforms,_=proposal
    assert proposed[0].fixture.yaw_steps==old_yaw==1
    w.commit_preview_mounts(proposal,[a.model_id],w.revision)
    assert a.fixture.yaw_steps==1 and not layout_problems(w.ordered_models(),w.layout_config)
    np.testing.assert_array_equal(b.transform,T)
