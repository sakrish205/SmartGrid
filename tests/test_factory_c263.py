"""Unit resolution without workflow gates; atomic batch scaling and immediate Arrange."""
from dataclasses import dataclass, replace
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
import pytest
import trimesh

from app.factory.manual_layout import layout_problems
from app.factory.topology import analyze_mesh
from app.factory.unit_detector import UnitDetection, resolve_import_unit
from app.factory.units import (
    SOURCE_UNITS,
    normalize_mesh_mm,
    rescale_normalized_mesh,
    source_unit_for,
)
from app.factory.workspace import Workpiece
from tests.test_factory_b3_shutdown import method
from tests.test_factory_c26 import cell, fixture_for
from tests.test_factory_layout import geometry

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('unit', ['cm', 'in', 'm', 'ft', 'um'])
def test_batch_scale_rebases_custom_floor_only_if_required(unit):
    w = cell(positions=((-250.,0.), (250.,0.)), fixed=False)
    a,b = w.ordered_models()
    original = a.geometry
    evidence = UnitDetection('mm','ESTIMATED','Size estimate',1.)
    g = geometry(rescale_normalized_mesh(original.trimesh_mesh,'mm',unit))
    resolution = resolve_import_unit(evidence,unit)
    revision = w.revision
    proposed = w.propose_unit_changes({m.model_id:(g,resolution) for m in (a,b)},revision=revision)
    assert a.geometry is original and b.geometry is original
    w.commit_unit_changes(proposed,revision=revision)
    assert a.geometry is b.geometry is g
    for m in (a,b):
        np.testing.assert_allclose(m.geometry.trimesh_mesh.extents,original.trimesh_mesh.extents*SOURCE_UNITS[unit])
        assert m.source_unit==unit and m.settings.pitch_mm==100.
    assert not layout_problems(w.ordered_models(),w.layout_config)


def test_batch_scale_fixed_floor_rejection_and_mounted_rejection_are_atomic():
    w=cell(positions=((-300.,0.),(300.,0.)))
    models=w.ordered_models(); revision=w.revision; transforms=[m.transform.copy() for m in models]
    original=models[0].geometry
    detection=UnitDetection('mm','ESTIMATED','Size estimate',1.)
    big=geometry(rescale_normalized_mesh(original.trimesh_mesh,'mm','m'))
    changes={m.model_id:(big,resolve_import_unit(detection,'m')) for m in models}
    with pytest.raises(ValueError):w.propose_unit_changes(changes,revision=revision)
    for m,T in zip(models,transforms):
        assert m.geometry is original and m.source_unit=='mm'
        np.testing.assert_array_equal(m.transform,T)
    assert w.revision==revision
    models[1].fixture=fixture_for(models[1])
    with pytest.raises(ValueError,match='Remove the stand'):w.propose_unit_changes(changes,revision=revision)
    assert all(m.geometry is original for m in models)


@dataclass(frozen=True)
class Request:
    path: str
    quantity: int
    up_axis: int
    source_unit: str
    replacement_id: str
    previous_geometry: object
    previous_unit: str
    previous_resolution: object
    replacement_revision: int
    unit_resolution: object = None


def make_controller(w):
    status=Mock()
    return NS(workspace=w,busy=False,window=NS(statusBar=lambda:status),refresh=Mock(),start_import=Mock(),errors=[],closing=False)


def callback(c,unit):
    method('app/factory/controller.py','FactoryController','change_source_unit',
           ImportRequest=Request,__name__='app.factory.controller',__package__='app.factory')(c,unit)


def test_multi_selection_auto_resolves_each_original_scale_and_preserves_cad():
    w=cell(positions=((-300.,0.),(300.,0.)),fixed=False)
    a,b=w.ordered_models()
    a.unit_resolution=resolve_import_unit(UnitDetection('cm','DETECTED','Metadata',10.),'mm')
    b.unit_resolution=resolve_import_unit(UnitDetection('in','DETECTED','Metadata',25.4),'mm')
    cad=Workpiece('part.step','CAD',geometry(trimesh.creation.box(extents=[20.,30.,40.])),source_unit='STEP')
    cad.transform[:3,3]=[0.,800.,20.]
    w.add(cad);w.select([a.model_id,b.model_id,cad.model_id]);c=make_controller(w)
    callback(c,'AUTO')
    reqs=c.start_import.call_args.args[0]
    assert {r.replacement_id for r in reqs}=={a.model_id,b.model_id}
    from app.factory.unit_detector import existing_unit_evidence
    resolved=[resolve_import_unit(existing_unit_evidence(r.previous_resolution,r.previous_unit,r.previous_geometry.trimesh_mesh.vertices),r.source_unit).unit for r in reqs]
    assert resolved==['cm','in']
    assert cad.source_unit=='STEP'


def test_worker_reuses_shared_geometry_and_controller_publishes_complete_batch():
    w=cell(positions=((-250.,0.),(250.,0.)),fixed=False)
    a,b=w.ordered_models();w.select([a.model_id,b.model_id]);old=a.geometry
    c=make_controller(w);callback(c,'cm')
    requests=c.start_import.call_args.args[0]
    c._unit_replacement_results={};c._unit_batch_selection=set(w.selected_ids)
    loader=Mock(side_effect=AssertionError('Unit replacement must not reopen source file'))
    preprocess=Mock(side_effect=lambda mesh,*a,**kw:geometry(mesh,kw['up_axis']))
    worker=NS(requests=requests,repair=False,cache={},isInterruptionRequested=lambda:False,
              dependencies=lambda:(None,loader,preprocess,None),progress=NS(emit=Mock()),failed=NS(emit=Mock()))
    c.worker=worker
    loaded=method('app/factory/controller.py','FactoryController','_loaded')
    worker.loaded=NS(emit=lambda req,geo:loaded(c,req,geo))
    replacement=method('app/factory/importer.py','ImportWorker','_replacement_request',__name__='app.factory.importer',__package__='app.factory')
    worker._replacement_request=lambda req:replacement(worker,req)
    run=method('app/factory/importer.py','ImportWorker','run',Path=Path,source_unit_for=source_unit_for,
               normalize_mesh_mm=normalize_mesh_mm,analyze_mesh=analyze_mesh,__name__='app.factory.importer',__package__='app.factory')
    run(worker)
    worker.failed.emit.assert_not_called();loader.assert_not_called();preprocess.assert_called_once()
    assert a.geometry is b.geometry is old  # results staged, no partial publication
    c.scene=NS(replace_workpiece_geometries=lambda candidates,commit:commit())
    method('app/factory/controller.py','FactoryController','_commit_unit_replacements')(c,worker)
    assert a.geometry is b.geometry and a.geometry is not old
    np.testing.assert_allclose(a.geometry.trimesh_mesh.extents,old.trimesh_mesh.extents*10.)


@pytest.mark.parametrize('state',['cancelled','failed','stale','incomplete','selection'])
def test_incomplete_or_invalid_batch_never_publishes(state):
    w=cell(positions=((-300.,0.),(300.,0.)),fixed=False)
    a,b=w.ordered_models();w.select([a.model_id,b.model_id]);old=a.geometry
    c=make_controller(w);callback(c,'cm');requests=c.start_import.call_args.args[0]
    resolution=resolve_import_unit(UnitDetection('mm','ESTIMATED','Size estimate',1.),'cm')
    g=geometry(rescale_normalized_mesh(old.trimesh_mesh,'mm','cm'))
    c._unit_replacement_results={r.replacement_id:(g,resolution) for r in requests}
    c._unit_batch_selection=set(w.selected_ids);c.scene=NS(replace_workpiece_geometries=Mock())
    worker=NS(requests=requests,isInterruptionRequested=lambda:state=='cancelled')
    if state=='failed':c.errors.append('Worker failed')
    if state=='stale':w.revision+=1
    if state=='incomplete':c._unit_replacement_results.pop(b.model_id)
    if state=='selection':w.activate(a.model_id)
    finish=method('app/factory/controller.py','FactoryController','_commit_unit_replacements')
    if state in ('cancelled','failed'):finish(c,worker)
    else:
        with pytest.raises(ValueError):finish(c,worker)
    c.scene.replace_workpiece_geometries.assert_not_called()
    assert a.geometry is b.geometry is old and a.source_unit==b.source_unit=='mm'


def test_estimated_units_no_ui_gate_and_standard_geometry_logic_retained():
    import ast
    paths=['app/main_window.py','app/factory/controller.py','app/factory/layout_ui.py','app/factory/workspace.py','app/factory/unit_controls.py']
    text='\n'.join((ROOT/path).read_text(encoding='utf-8') for path in paths)
    assert 'Verify assumed source units' not in text and 'Verify the assumed geometry unit' not in text
    assert 'if not self.units_verified()' not in text and 'if not w.units_verified()' not in text
    assert 'self.unit_warning' not in text and 'self.arrange_apply' not in text
    assert 'self._arrange_dirty=True; self._apply_arrange()' in text
    for path in paths:ast.parse((ROOT/path).read_text(encoding='utf-8'))
    main=(ROOT/'app/main_window.py').read_text(encoding='utf-8')
    assert 'rescale_normalized_mesh(previous.trimesh_mesh,previous.source_unit,resolution.unit)' in main
