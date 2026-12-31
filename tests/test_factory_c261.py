"""C2.6.1 corrections: actual transaction, non-modal units and grid regression."""
import os
import subprocess
import sys
from dataclasses import dataclass, replace
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
import pytest
import trimesh

from app.factory.layout import group_bounds
from app.factory.manual_layout import (
    drag_cell,
    grid_reference,
    grid_shape,
    layout_problems,
    snap_centre,
)
from app.factory.mount_search import prepare_preview_mounts
from app.factory.mounting import MountSpec
from app.factory.unit_detector import (
    UnitDetection,
    existing_unit_evidence,
    import_evidence,
    resolve_import_unit,
)
from app.factory.units import SOURCE_UNITS, rescale_normalized_mesh
from app.factory.workspace import Workpiece, Workspace
from tests.test_factory_b3_shutdown import method
from tests.test_factory_c26 import cell, fixture_for
from tests.test_factory_layout import geometry

ROOT=Path(__file__).resolve().parents[1]


def test_drag_offset_and_exact_cell_displacement():
    g=(-600.,600.,-300.,300.,100.,50.)
    p=np.array([50.,25.]);grab=np.array([72.,38.,150.])
    np.testing.assert_allclose(drag_cell(p,grab,grab[:2]+[100.,-50.],g),[150.,-25.])
    np.testing.assert_allclose(drag_cell(p,grab,grab[:2]+[-200.,100.],g),[-150.,125.])


def test_manual_grid_auto_floor_can_move_beyond_current_visible_cells():
    w=cell(positions=((0.,0.),),fixed=False);m=w.active;g=w.layout_config.manual_grid
    target=snap_centre((g[1]+g[4]*3,g[3]+g[5]*3),g,clamp=False)
    w.commit_manual(m.model_id,xy=target)
    lo,hi=group_bounds(m);np.testing.assert_allclose((lo[:2]+hi[:2])/2,target)
    assert w.layout_config.manual_grid[4:]==g[4:]
    assert w.layout_config.manual_grid[1]>=hi[0] and w.layout_config.manual_grid[3]>=hi[1]


def test_manual_fixed_floor_outside_does_not_clamp_and_commit():
    w=cell(positions=((0.,0.),));m=w.active;old=m.transform.copy();rev=w.revision
    with pytest.raises(ValueError,match='conflicts'):w.commit_manual(m.model_id,xy=(1600.,0.))
    np.testing.assert_array_equal(m.transform,old);assert w.revision==rev


def test_hidden_fixture_blocks_manual_move_even_when_body_would_fit():
    w=cell(positions=((0.,0.),(500.,0.),(-700.,-700.)));a,b,c=w.ordered_models()
    b.fixture=fixture_for(b,wide=520.);b.transform[2,3]=130.;b.fixture_visible=False
    w.set_visible(b.model_id,False);rev=w.revision;before=[m.transform.copy() for m in w.ordered_models()]
    # 300 is separated from B's body, but not from its 520 mm stand.
    with pytest.raises(ValueError,match='conflicts'):w.commit_manual(a.model_id,xy=(300.,-100.))
    for m,T in zip(w.ordered_models(),before):np.testing.assert_array_equal(m.transform,T)
    assert w.revision==rev


def test_rotation_local_commit_moves_only_conflict_participants():
    w=cell(positions=((0.,0.),(0.,190.),(-700.,-700.)),extents=(300.,80.,60.));a,b,c=w.ordered_models()
    a.fixture=fixture_for(a,wide=160.);a.transform[2,3]=130.
    before=[m.transform.copy() for m in w.ordered_models()]
    w.commit_manual(a.model_id,steps=2)
    assert not layout_problems(w.ordered_models(),w.layout_config)
    assert a.fixture.yaw_steps==2;np.testing.assert_array_equal(c.transform,before[2])
    assert sum(not np.allclose(m.transform[:2,3],T[:2,3]) for m,T in zip(w.ordered_models(),before))==1


def test_actual_mount_preview_commit_no_conflict_keeps_positions():
    w=cell(positions=((0.,0.),(800.,0.),(-800.,-800.)),extents=(160.,80.,60.));a,b,c=w.ordered_models();w.activate(a.model_id)
    before=[m.transform.copy() for m in w.ordered_models()]
    spec=MountSpec(side='BOTTOM',height=100.)
    proposal=prepare_preview_mounts(w.ordered_models(),[a.model_id],spec,w.layout_config)
    w.commit_preview_mounts(proposal,[a.model_id],w.revision)
    assert a.fixture is not None and not layout_problems(w.ordered_models(),w.layout_config)
    np.testing.assert_allclose(a.transform[:2,3],before[0][:2,3],atol=1e-8)
    for m,T in zip((b,c),before[1:]):np.testing.assert_array_equal(m.transform,T)


def test_actual_mount_preview_commit_local_adjustment():
    w=cell(positions=((0.,0.),(210.,0.),(-700.,-700.)),extents=(160.,80.,60.));a,b,c=w.ordered_models();w.activate(a.model_id)
    before=[m.transform.copy() for m in w.ordered_models()]
    spec=MountSpec(side='BOTTOM',height=100.,base_width=350.,base_depth=100.)
    proposal=prepare_preview_mounts(w.ordered_models(),[a.model_id],spec,w.layout_config)
    w.commit_preview_mounts(proposal,[a.model_id],w.revision)
    assert a.fixture is not None and not layout_problems(w.ordered_models(),w.layout_config)
    np.testing.assert_array_equal(c.transform,before[2]);assert sum(not np.allclose(m.transform[:2,3],T[:2,3]) for m,T in zip(w.ordered_models(),before))==1
    np.testing.assert_allclose(a.transform[:2,3],before[0][:2,3])


@pytest.mark.parametrize('unit',SOURCE_UNITS)
def test_ratio_rescale_roundtrip_without_source_reload(unit):
    old=trimesh.creation.box(extents=[10.,20.,30.]);vertices=old.vertices.copy()
    new=rescale_normalized_mesh(old,'cm',unit)
    np.testing.assert_allclose(new.extents,np.array([10.,20.,30.])*SOURCE_UNITS[unit]/10.)
    np.testing.assert_allclose(rescale_normalized_mesh(new,unit,'cm').vertices,vertices,atol=1e-10)
    np.testing.assert_array_equal(old.vertices,vertices)


def test_step_source_selection_cannot_apply_second_scale():
    d=UnitDetection('in','DETECTED','CAD kernel',25.4,True)
    assert resolve_import_unit(d).unit=='STEP'
    with pytest.raises(ValueError):resolve_import_unit(d,'in')
    with pytest.raises(ValueError):rescale_normalized_mesh(trimesh.creation.box(),'STEP','in')


def test_estimated_units_allow_mount_lock_and_reviewed_preview():
    from app.factory.c1_state import review_key
    from app.factory.validation import Report, Status
    w=cell(positions=((0.,0.),));m=w.active;g=m.geometry
    d=UnitDetection('mm','ESTIMATED','Size only',1.)
    m.unit_resolution=resolve_import_unit(d)
    assert not w.units_verified() and not w.preview_eligibility()[0]  # no fixture or current review yet
    proposal=prepare_preview_mounts(w.ordered_models(),[m.model_id],MountSpec(side='BOTTOM',height=100.),w.layout_config)
    w.commit_preview_mounts(proposal,[m.model_id],w.revision)
    w.configure_layout(w.layout_config,True)
    assert w.layout_locked and not w.preview_eligibility()[0]  # review still required
    report=Report(Status.VALID,(),w.revision,(m.model_id,),review_key(w.ordered_models(),w.layout_config,True))
    w.layout_report=report
    assert not w.units_verified() and w.generation_eligibility()[0]
    before=m.transform.copy();rev=w.revision
    result=w.propose_unit_change(m.model_id,g,resolve_import_unit(d,'mm'),revision=rev)
    w.commit_unit_change(m.model_id,result,revision=rev)
    assert w.units_verified() and w.revision==rev and w.layout_report is report
    np.testing.assert_array_equal(m.transform,before)
    assert w.layout_locked and w.generation_eligibility()[0]
    w.configure_layout(w.layout_config,False);assert not w.layout_locked


def test_factory_unit_change_preserves_identity_settings_and_other_geometry():
    w=cell(positions=((0.,0.),(800.,0.)));m,b=w.ordered_models();old=m.geometry;other=b.transform.copy();mid=m.model_id
    m.settings.pitch_mm=77.;m.regions={'TOP'};before=m.transform.copy();w.c1.sync();old_key=w.c1.physical[mid]
    d=UnitDetection('mm','DETECTED','STL metadata',1.)
    resolution=resolve_import_unit(d,'um');new=geometry(rescale_normalized_mesh(old.trimesh_mesh,'mm','um'))
    rev=w.revision;proposal=w.propose_unit_change(mid,new,resolution,revision=rev)
    w.commit_unit_change(mid,proposal,revision=rev);w.c1.sync()
    assert w.get(mid) is m and m.geometry is new and b.geometry is old and m.source_unit=='um'
    assert m.settings.pitch_mm==77. and m.regions=={'TOP'} and w.c1.physical[mid]!=old_key
    np.testing.assert_array_equal(b.transform,other);assert abs(group_bounds(m)[0][2])<1e-9
    np.testing.assert_allclose(m.transform[:2,3],before[:2,3])


def test_scale_change_rejects_mounted_model_and_stale_result():
    w=cell(positions=((0.,0.),));m=w.active;m.fixture=fixture_for(m);m.transform[2,3]=130.
    d=UnitDetection(None,'UNKNOWN','Missing',None);rev=w.revision
    with pytest.raises(ValueError,match='Remove the stand'):w.propose_unit_change(m.model_id,geometry(trimesh.creation.box()),resolve_import_unit(d,'in'))
    with pytest.raises(ValueError,match='Workspace changed'):w.propose_unit_change(m.model_id,m.geometry,resolve_import_unit(d,'mm'),revision=rev-1)
    assert w.revision==rev and m.source_unit=='mm'


def test_unknown_auto_worker_resolves_without_modal_or_reload(tmp_path):
    @dataclass(frozen=True)
    class Request:
        source_unit:str='AUTO';up_axis:int=2;unit_resolution:object=None
    p=tmp_path/'unknown.obj';p.write_text('v 0 0 0\n')
    loader=Mock(side_effect=lambda *a,**kw:trimesh.creation.box(extents=[4.5,1.8,1.5]))
    run=method('app/factory/importer.py','ImportWorker','_auto_request',__name__='app.factory.importer',__package__='app.factory')
    w=NS(repair=True,cache={},isInterruptionRequested=lambda:False)
    req,unit,key,raw=run(w,p,Request(),loader,p.stat(),{})
    assert unit=='cm' and not req.unit_resolution.verified and raw is not None
    w.cache[key]=NS(trimesh_mesh=rescale_normalized_mesh(raw,'mm',unit))
    again,unit,key,raw=run(w,p,Request(),loader,p.stat(),{})
    assert not again.unit_resolution.verified and raw is None;loader.assert_called_once()


def test_source_unit_ui_no_confirmation_popup_and_single_parameters_unit():
    main=(ROOT/'app/main_window.py').read_text();controller=(ROOT/'app/factory/controller.py').read_text();ribbon=(ROOT/'app/ui/ribbon.py').read_text()
    assert '_confirm_standard_unit' not in main and '_confirm_import_unit' not in controller
    assert 'unit_mailbox' not in main and 'unit_mailbox' not in (ROOT/'app/factory/importer.py').read_text()
    assert 'self._unit_combo.currentTextChanged.connect(self._on_unit_changed)' not in ribbon
    assert 'self.source_units=SourceUnitControl(g,compact=True)' in ribbon
    assert 'self._build_source_units()' not in ribbon
    assert 'self._ribbon.source_units.requested.connect(self._change_standard_source_unit)' in main
    assert 'self.source_units.requested.connect(self.change_source_unit)' in controller


def _native_sidebar_scroll_child():
    import gc

    from PySide6.QtCore import QCoreApplication, QEvent
    from PySide6.QtWidgets import (
        QApplication,
        QLabel,
        QPushButton,
        QVBoxLayout,
        QWidget,
    )
    from shiboken6 import delete, isValid

    from app.factory.c21_sidebars import _Pane
    app=QApplication([]);app.setQuitOnLastWindowClosed(False);host=QWidget();layout=QVBoxLayout(host)
    content=QWidget();content_layout=QVBoxLayout(content)
    for i in range(20):content_layout.addWidget(QLabel('Geometry details'))
    footer=QPushButton('Go to Review');content_layout.addWidget(footer)
    pane=_Pane(content,'right',lambda _:None);pane.expanded(True);layout.addWidget(pane)
    host.resize(360,280);host.show();app.processEvents()
    try:
        assert pane.scroll.verticalScrollBar().maximum()>0
        pane.scroll.ensureWidgetVisible(footer);app.processEvents()
        p=footer.mapTo(pane.scroll.viewport(),footer.rect().topLeft())
        assert p.y()>=0 and p.y()+footer.height()<=pane.scroll.viewport().height()
        pane.expanded(False);app.processEvents();assert not content.isVisible()
    finally:
        host.close()
        if isValid(host):delete(host)
        gc.collect();QCoreApplication.sendPostedEvents(None,QEvent.Type.DeferredDelete);app.processEvents();QCoreApplication.sendPostedEvents(None,QEvent.Type.DeferredDelete)
        if isValid(app):delete(app)
        gc.collect()


def test_native_sidebar_scroll_at_small_height():
    env=os.environ.copy();env['QT_QPA_PLATFORM']='offscreen';env['QT_SCALE_FACTOR']='1.5'
    p=subprocess.run([sys.executable,'-X','faulthandler','-u','-c','from tests.test_factory_c261 import _native_sidebar_scroll_child;_native_sidebar_scroll_child()'],cwd=ROOT,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,errors='replace',timeout=30)
    assert p.returncode==0,p.stdout
