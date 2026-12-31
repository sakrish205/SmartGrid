"""Regression tests for Phase B2. Numeric/VTK and source contracts, no Qt required."""
import ast
import sys
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import trimesh

from app.factory.layout import LayoutConfig, clearance_violations, group_bounds
from app.factory.mounting import MountSpec, box_part
from app.factory.units import SOURCE_UNITS, normalize_mesh_mm, source_unit_for
from app.factory.validation import Status, _pad_covered, validate_layout, validate_model
from app.factory.workspace import Workspace
from tests.test_factory_layout import configure, geometry, workspace


@pytest.mark.parametrize('stand',['Pedestal','Dual post','Frame'])
@pytest.mark.parametrize('angles',[(0.,0.,0.),(15.,0.,0.),(0.,30.,0.),(30.,30.,45.),
                                  (0.,45.,0.),(45.,0.,0.),(60.,0.,0.),(0.,60.,0.)])
def test_six_cuboids_rotated_supports(stand,angles):
    w=workspace(6); configure(w)
    w.mount_models([m.model_id for m in w.ordered_models()],MountSpec(angles=angles,stand=stand))
    w.configure_layout(w.layout_config,True)
    report=validate_layout(w.ordered_models(),w.layout_config,True,w.revision)
    assert report.status==Status.VALID, report.findings
    for m in w.ordered_models():
        f=m.fixture; n=m.transform[:3,:3]@f.normal
        pad=next(p for p in f.parts if p.name=='pad')
        np.testing.assert_allclose(pad.rotation[:,2],n,atol=1e-10)
        for part in f.parts:
            if part.name in ('head','post'):
                assert np.min((part.vertices-[0.,0.,f.spec.height])@n)>=2*pad.half[2]-1e-7
            solid=trimesh.Trimesh(vertices=part.vertices,faces=part.faces,process=False)
            assert solid.is_watertight and solid.is_winding_consistent and solid.volume>0


@pytest.mark.parametrize('shift',[(0.,0.),(1e6,-1e6),(-1e8,1e8),(1234.56789,-9876.54321)])
def test_contact_translation_invariance(shift):
    w=workspace(1); configure(w); w.mount_models(w.selected_ids,MountSpec(angles=(25.,15.,30.)))
    m=w.active; T=m.transform.copy(); T[:2,3]+=shift; w.set_transform(m.model_id,T)
    assert not validate_model(m)


def test_separated_pad_not_certified():
    w=workspace(1); configure(w); w.mount_models(w.selected_ids,MountSpec())
    m=w.active; f=m.fixture
    pad=next(p for p in f.parts if p.name=='pad')
    moved=box_part('pad',pad.centre+[0.,0.,-.1],2*pad.half,pad.rotation)
    m.fixture=replace(f,parts=tuple(moved if p.name=='pad' else p for p in f.parts))
    assert any(x.status==Status.UNCERTAIN and 'footprint' in x.message for x in validate_model(m))


def test_oversize_pad_not_certified():
    w=workspace(1,trimesh.creation.box(extents=[100.,100.,100.])); configure(w)
    w.mount_models(w.selected_ids,MountSpec(base_width=200.,base_depth=200.,pad_width=150.))
    w.configure_layout(w.layout_config,True)
    assert validate_layout(w.ordered_models(),w.layout_config,True).status!=Status.VALID


def test_planar_patch_hole_not_covered_even_when_corners_and_centre_touch():
    coords=[-10.,0.,2.,10.]; vertices=np.array([[x,y,0.] for y in coords for x in coords]); faces=[]
    for y in range(3):
        for x in range(3):
            if (x,y)==(1,1): continue
            i=y*4+x; faces.extend([[i,i+1,i+5],[i,i+5,i+4]])
    mesh=trimesh.Trimesh(vertices=vertices,faces=faces,process=False)
    pad=box_part('pad',[0.,0.,.5],[10.,10.,1.])
    assert not _pad_covered(mesh,tuple(range(len(faces))),np.eye(3),np.zeros(3),pad,np.zeros(3),1e-6)


def test_tilted_head_keeps_foreign_body_contact_invalid():
    w=workspace(1); configure(w); w.mount_models(w.selected_ids,MountSpec(angles=(20.,30.,0.)))
    m=w.active; f=m.fixture; contact=m.transform[:3,:3]@f.contact+m.transform[:3,3]
    centre=np.asarray(m.geometry.trimesh_mesh.centroid)@m.transform[:3,:3].T+m.transform[:3,3]-f.translation(m.transform)
    foreign=box_part('foreign support',centre,[5.,5.,5.])
    m.fixture=replace(f,parts=f.parts+(foreign,))
    assert any(x.status==Status.INVALID and 'foreign support' in x.message for x in validate_model(m))


@pytest.mark.parametrize('unit,factor',list(SOURCE_UNITS.items())+[('STEP',1.)])
def test_normalize_source_mesh(unit,factor):
    source=trimesh.creation.box(extents=[1800./factor,500./factor,600./factor]); before=source.vertices.copy()
    normalized=normalize_mesh_mm(source,unit)
    np.testing.assert_allclose(normalized.extents,[1800.,500.,600.],rtol=1e-12)
    np.testing.assert_array_equal(source.vertices,before)
    assert normalized is not source


@pytest.mark.parametrize('file,unit',[('x.step','mm'),('x.stp','in'),('x.obj','STEP'),('x.stl','bad')])
def test_source_unit_type_mismatch(file,unit):
    with pytest.raises(ValueError): source_unit_for(file,unit)


def test_normalized_mixed_unit_import_unlocks_mount_and_uses_physical_gaps():
    w=Workspace()
    for i,(unit,factor) in enumerate([('mm',1.),('m',1000.),('in',25.4),('STEP',1.)]):
        mesh=normalize_mesh_mm(trimesh.creation.box(extents=np.array([1800.,500.,600.])/factor),unit)
        file=f'{i}.step' if unit=='STEP' else f'{i}.stl'
        for m in w.make_instances(file,geometry(mesh),2,source_unit=unit): w.add(m)
    assert w.layout_config.confirmed_mm and w.layout_config.aspect==1.
    assert w.layout_config.gap_x==w.layout_config.gap_y==300.
    w.arrange_preview(); w.mount_models([m.model_id for m in w.ordered_models()],MountSpec(angles=(20.,15.,0.)))
    w.configure_layout(w.layout_config,True)
    assert validate_layout(w.ordered_models(),w.layout_config,True).status==Status.VALID


def test_global_path_inheritance_and_individual_group_override():
    w=Workspace(); w.set_global_path(mode='Conform',pitch_mm=120.,standoff_mm=180.)
    a,b,c=w.make_instances('panel.stl',geometry(),3,source_unit='mm')
    for m in (a,b,c): w.add(m)
    assert all(m.settings.mode=='Conform' and m.settings.pitch_mm==120. and not m.individual_path for m in (a,b,c))
    assert len({id(m.settings) for m in (a,b,c)})==3
    a.settings.paint_mounting_face=True
    w.set_individual_path([a.model_id,b.model_id],True,dict(mode='Adaptive',pitch_mm=80.))
    w.set_global_path(mode='Mesh Flow',pitch_mm=200.,standoff_mm=250.)
    assert a.individual_path and b.individual_path and not c.individual_path
    assert (a.settings.mode,a.settings.pitch_mm,a.settings.standoff_mm)==('Adaptive',80.,180.)
    assert (c.settings.mode,c.settings.pitch_mm,c.settings.standoff_mm)==('Mesh Flow',200.,250.)
    d=w.make_instances('new.stl',geometry(),1,source_unit='mm')[0]; w.add(d)
    assert not d.individual_path and d.settings.mode=='Mesh Flow' and d.settings.pitch_mm==200.
    w.set_individual_path([a.model_id],False)
    assert not a.individual_path and a.settings.standoff_mm==250. and a.settings.paint_mounting_face
    assert b.individual_path and b.settings.pitch_mm==80.


def test_global_settings_validation_is_atomic():
    w=workspace(1); before=w.global_settings.mode
    with pytest.raises(ValueError): w.set_global_path(mode='Conform',pitch_mm=-1.)
    assert w.global_settings.mode==before
    with pytest.raises(ValueError): w.set_individual_path(w.selected_ids,True,dict(mode='bad'))
    assert not w.active.individual_path


def test_mount_replans_combined_footprints_and_preserves_individual_path_settings():
    w=workspace(6); configure(w); ids=[m.model_id for m in w.ordered_models()]
    w.set_individual_path(ids[:2],True,dict(mode='Adaptive',pitch_mm=75.))
    w.mount_models(ids,MountSpec(angles=(45.,0.,0.),base_width=1200.,base_depth=900.))
    assert not clearance_violations([(m.model_id,*group_bounds(m)) for m in w.ordered_models()],w.layout_plan.gaps)
    assert all(w.get(i).settings.mode=='Adaptive' for i in ids[:2])
    assert w.layout_report.status==Status.NOT_CHECKED


def _gmsh_stub(calls,fail=False):
    from types import SimpleNamespace as NS
    def imported(path):
        calls.append(('import',path))
        if fail: raise RuntimeError('mock STEP import failed')
    mesh=trimesh.creation.box(extents=[1800.,500.,600.])
    mesher=NS(generate=lambda x:calls.append(('generate',x)),getNodes=lambda:(np.arange(len(mesh.vertices))+1,mesh.vertices.ravel(),[]),getElements=lambda x:([2],[],[mesh.faces.ravel()+1]))
    return NS(initialize=lambda **kw:calls.append(('init',kw)),finalize=lambda:calls.append(('finalize',)),
        option=NS(setNumber=lambda k,v:calls.append(('number',k,v)),setString=lambda k,v:calls.append(('string',k,v))),
        model=NS(occ=NS(importShapes=imported,synchronize=lambda:None),getBoundingBox=lambda x,y:(-900.,-250.,-300.,900.,250.,300.),mesh=mesher))


@pytest.mark.parametrize('target',[None,'MM'])
def test_step_loader_target_unit_contract(monkeypatch,target):
    from app.mesh.loader import load_mesh
    calls=[]; monkeypatch.setitem(sys.modules,'gmsh',_gmsh_stub(calls))
    mesh=load_mesh('mock.step',step_target_unit=target)
    np.testing.assert_allclose(mesh.extents,[1800.,500.,600.])
    assert (('string','Geometry.OCCTargetUnit','MM') in calls)==(target=='MM')
    assert calls[-1]==('finalize',)


def test_step_finalize_on_import_failure(monkeypatch):
    from app.mesh.loader import load_mesh
    calls=[]; monkeypatch.setitem(sys.modules,'gmsh',_gmsh_stub(calls,fail=True))
    with pytest.raises(RuntimeError): load_mesh('mock.step',step_target_unit='MM')
    assert calls[-1]==('finalize',)


def test_b2_ui_source_contracts():
    root=Path(__file__).resolve().parents[1]/'app/factory'
    source={p.stem:p.read_text(encoding='utf-8') for p in root.glob('*.py')}
    for code in source.values(): ast.parse(code)
    ui=source['layout_ui']; controller=source['controller']; importer=source['importer']
    assert 'class FactorySetupPanel(QWidget)' in ui and "self._page('Arrange')" in ui and "self._page('Mount')" in ui and "self._page('Review')" in ui
    assert 'Preferred proportions' not in ui and 'Automatic relative preview spacing' not in ui and 'All loaded source coordinates' not in ui
    assert "QCheckBox('Show Stands')" in controller and "QCheckBox('Show Floor')" in controller
    assert "group('Path Settings')" in controller and 'configure_individual_path' in controller
    assert 'Lock & Validate' in ui and 'Apply or Reset the pending edits' not in ui
    assert 'normalize_mesh_mm(mesh,unit)' in importer and 'step_target_unit=\'MM\'' in importer


def test_p11_partial_selected_edit_and_reset():
    w=workspace(3); a,b,c=w.ordered_models()
    w.set_individual_path([a.model_id],True,dict(mode='Adaptive',pitch_mm=80.,standoff_mm=90.))
    w.set_individual_path([b.model_id],True,dict(mode='Conform',pitch_mm=120.,standoff_mm=180.))
    original=w._path_values(c.settings)
    w.set_individual_path([a.model_id,b.model_id],True,dict(pitch_mm=200.))
    assert (a.settings.mode,a.settings.pitch_mm,a.settings.standoff_mm)==('Adaptive',200.,90.)
    assert (b.settings.mode,b.settings.pitch_mm,b.settings.standoff_mm)==('Conform',200.,180.)
    assert w._path_values(c.settings)==original
    w.set_global_path(pitch_mm=140.)
    assert (a.settings.pitch_mm,b.settings.pitch_mm,c.settings.pitch_mm)==(200.,200.,140.)
    w.set_individual_path([a.model_id],False)
    assert not a.individual_path and a.settings.pitch_mm==140. and b.individual_path
