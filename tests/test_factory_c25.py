"""Sequential-only Factory refinement: real state contracts and GUI acceptance gates."""
import sys
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from app.factory.c22_transfers import CellGeometry, plan_pair
from tests.test_factory_b51 import preview, selected_workspace
from tests.test_factory_c22_transfers import route

ROOT=Path(__file__).resolve().parents[1]


def test_direct_mount_all_without_selection_commits_existing_mount_proposals():
    w,ids=selected_workspace(3)
    w.select([])
    proposed=preview(w,ids)
    w.commit_preview_mounts(proposed,ids,w.revision,expected_selection=())
    assert not w.selected_ids and w.active_id is None
    assert all(m.fixture is not None for m in w.ordered_models())
    assert tuple(m.model_id for m in w.ordered_models())==ids


def test_direct_mount_captured_selection_stale_rejected_atomically():
    w,ids=selected_workspace(2); w.select([])
    revision=w.revision; proposed=preview(w,ids)
    w.select(ids[:1]); before=[m.transform.copy() for m in w.ordered_models()]
    with pytest.raises(ValueError,match='selection changed'):
        w.commit_preview_mounts(proposed,ids,revision,expected_selection=())
    assert all(m.fixture is None for m in w.ordered_models())
    for m,t in zip(w.ordered_models(),before): np.testing.assert_array_equal(m.transform,t)


def test_global_lock_and_unlock_without_selection():
    w,ids=selected_workspace(2); w.select([])
    w.configure_layout(w.layout_config,True); assert w.layout_locked and not w.selected_ids
    w.configure_layout(w.layout_config,False); assert not w.layout_locked and not w.selected_ids


def test_existing_route_fallback_uses_both_lateral_endpoint_directions(monkeypatch):
    calls=[]
    class Geometry:
        cell=NS(radius=5.); eps=1e-7; deadline=None
        mesh=NS(bounds=np.array([[-50.,-50.,0.],[850.,50.,200.]]))
        obstacle_bounds=[]
        def checkpoint(self): pass
        def validate(self,pts,cert,c): return True
    def transfer(start,end,u,v,g,c):
        calls.append((tuple(u),tuple(v)))
        if not (np.array_equal(u,[1,0,0]) and np.array_equal(v,[0,1,0])):
            raise ValueError('blocked candidate')
        return np.array([start,start+[0,0,40],end+[0,0,40],end]),[u,u,v]
    monkeypatch.setitem(sys.modules,'app.meshflow.global_route_planner',NS(_transfer=transfer))
    t=plan_pair(route('a'),route('b',400.),Geometry())
    assert t.points is not None and len(t.points)==4 and not t.gun_on
    assert ((1,0,0),(0,1,0)) in calls and t.candidate_count>1
    np.testing.assert_array_equal(t.points[0],route('a').world[-1].points[-1])
    np.testing.assert_array_equal(t.points[-1],route('b',400.).world[0].points[0])


def test_new_fallback_does_not_publish_straight_line(monkeypatch):
    class Geometry:
        cell=NS(radius=5.); eps=1e-7; deadline=None
        mesh=NS(bounds=np.array([[-50.,-50.,0.],[850.,50.,200.]]))
        obstacle_bounds=[]
        def checkpoint(self): pass
        def validate(self,pts,cert,c): return True
    def transfer(start,end,u,v,g,c):
        if np.array_equal(u,[1,0,0]) and np.array_equal(v,[0,1,0]): return np.array([start,end]),[u]
        raise ValueError('blocked candidate')
    monkeypatch.setitem(sys.modules,'app.meshflow.global_route_planner',NS(_transfer=transfer))
    t=plan_pair(route('a'),route('b',400.),Geometry())
    assert t.points is None and t.reason


def test_exterior_support_fast_path_keeps_near_and_toward_obstacle_checks():
    calls=[]
    g=CellGeometry.__new__(CellGeometry); g.cell=NS(floor=0.); g.eps=1e-7
    g.cancel=lambda:False; g.deadline=None
    obstacle=NS(exterior_segment=lambda *args:calls.append(args) or False)
    g.items=[(obstacle,np.eye(3),np.zeros(3),np.array([-10.,-10.,0.]),np.array([10.,10.,100.]))]
    assert g.exterior_segment([20.,0.,50.],[30.,0.,50.],[1.,0.,0.],5.) and not calls
    assert not g.exterior_segment([20.,0.,50.],[30.,0.,50.],[-1.,0.,0.],5.) and len(calls)==1
    assert not g.exterior_segment([12.,0.,50.],[30.,0.,50.],[1.,0.,0.],5.) and len(calls)==2
    assert not g.exterior_segment([20.,0.,50.],[20.,0.,50.],[1.,0.,0.],5.)


def test_sequential_only_and_visibility_source_contract():
    gui=(ROOT/'app/factory/c2_gui.py').read_text(encoding='utf-8')
    controller=(ROOT/'app/factory/controller.py').read_text(encoding='utf-8')
    assert 'ThreadPoolExecutor' not in gui and 'self.processing' not in gui
    assert 'local_cache_key(job)' in gui and 'plan_available()' in gui
    assert "QCheckBox('Paint paths')" not in gui and "QCheckBox('Direction arrows')" in gui
    assert '_travel_arrow_segments' in gui and 'self.arrows.isChecked()' in gui
    assert 'Advanced workpiece settings' not in controller and "menu.addMenu('Geometry Type')" in controller
    assert 'setChecked(intents=={intent})' in controller
    assert 'self._factory_settings.remove("processing_mode")' in controller


def test_arrow_geometry_follows_ordered_points_without_mutation():
    import ast
    tree=ast.parse((ROOT/'app/ui/viewer.py').read_text(encoding='utf-8'))
    node=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='_travel_arrow_segments')
    env={'np':np}; exec(compile(ast.Module(body=[node],type_ignores=[]),'viewer.py','exec'),env)
    f=env['_travel_arrow_segments']; pts=np.array([[0.,0.,10.],[500.,0.,10.]])
    forward=f(pts,None,None,50.); backward=f(pts[::-1],None,None,50.)
    assert forward and len(forward)==len(backward)
    assert all(h[1,0]>h[0,0] for h in forward)
    assert all(h[1,0]<h[0,0] for h in backward)
    np.testing.assert_array_equal(pts,[[0,0,10],[500,0,10]])
    assert not f(np.repeat(pts[:1],2,axis=0),None,None,50.)


def _exercise_factory_settings_dialog(tmp_path,monkeypatch,app):
    from PySide6.QtCore import QSettings, QTimer
    from PySide6.QtWidgets import (
        QApplication,
        QCheckBox,
        QDialogButtonBox,
        QDoubleSpinBox,
        QMessageBox,
        QWidget,
    )

    from app.factory.controller import FactoryController
    from app.factory.layout import LayoutConfig
    window=QWidget(); window.show(); errors=[]; warnings=[]
    workspace=NS(layout_config=LayoutConfig(confirmed_mm=True),layout_locked=False)
    def configure(cfg,locked):
        if cfg.floor_x<500.: raise ValueError('No arrangement fits')
        workspace.layout_config=cfg
    workspace.configure_layout=configure
    settings=QSettings(str(tmp_path/'settings.ini'),QSettings.Format.IniFormat)
    c=NS(window=window,workspace=workspace,busy=False,closing=False,automatic_mesh_repair=True,_factory_settings=settings,refresh=lambda:None)
    monkeypatch.setattr(QMessageBox,'warning',lambda parent,title,message:warnings.append((parent.isVisible(),message)))
    def drive():
        dialog=app.activeModalWidget()
        if dialog is None:
            errors.append('Editor not opened'); return
        try:
            floor=next(q for q in dialog.findChildren(QCheckBox) if 'Fixed factory floor' in q.text()); floor.setChecked(True)
            x,y,edge=dialog.findChildren(QDoubleSpinBox); x.setValue(100.); y.setValue(2000.); edge.setValue(5.)
            ok=dialog.findChild(QDialogButtonBox).button(QDialogButtonBox.StandardButton.Ok); ok.click()
            assert dialog.isVisible() and x.value()==100. and y.value()==2000. and edge.value()==5.
            assert workspace.layout_config.floor_x is None and not settings.contains('fixed_floor')
            x.setValue(1000.); ok.click(); assert not dialog.isVisible()
        except BaseException as exc:
            errors.append(str(exc)); dialog.reject()
    def abort():
        dialog=app.activeModalWidget()
        if dialog is not None: errors.append('Dialog timeout'); dialog.reject()
    timer=QTimer(); timer.setSingleShot(True); timer.timeout.connect(abort); timer.start(5000)
    from shiboken6 import delete, isValid
    driver=QTimer(window); driver.setSingleShot(True); driver.timeout.connect(drive)
    try:
        driver.start(0)
        FactoryController.configure_factory_settings(c)
        assert not errors and warnings==[(True,'No arrangement fits')]
        assert workspace.layout_config.floor_x==1000. and settings.value('fixed_floor',type=bool)
    finally:
        driver.stop(); timer.stop()
        driver.timeout.disconnect(); timer.timeout.disconnect()
        settings.sync()
        window.close()
        # Dispose the dialog (a child of window) while QApplication is alive.
        if isValid(window): delete(window)
        if isValid(timer): delete(timer)
        if isValid(settings): delete(settings)



def _run_factory_settings_dialog_child(tmp_path):
    import gc

    from PySide6.QtCore import QCoreApplication, QEvent
    from PySide6.QtWidgets import QApplication
    from shiboken6 import delete, isValid
    app=QApplication([])
    app.setQuitOnLastWindowClosed(False)
    try:
        with pytest.MonkeyPatch.context() as mp:
            _exercise_factory_settings_dialog(Path(tmp_path),mp,app)
    finally:
        gc.collect()
        QCoreApplication.sendPostedEvents(None,QEvent.Type.DeferredDelete)
        app.processEvents()
        QCoreApplication.sendPostedEvents(None,QEvent.Type.DeferredDelete)
        if isValid(app): delete(app)
        gc.collect()


def test_qt_factory_settings_validation_keeps_editor_and_values(tmp_path,monkeypatch):
    # Run the same native dialog assertions in a process that owns its own Qt
    # application. A native teardown crash is a failure, never a passing test.
    import os
    import subprocess
    env=os.environ.copy(); env['QT_QPA_PLATFORM']='offscreen'
    cmd=[sys.executable,'-X','faulthandler','-u','-c',
         'import sys; from tests.test_factory_c25 import _run_factory_settings_dialog_child; '
         '_run_factory_settings_dialog_child(sys.argv[1])',str(tmp_path)]
    result=subprocess.run(cmd,cwd=ROOT,env=env,stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT,text=True,errors='replace',timeout=30)
    assert result.returncode==0, (f'Native dialog process exited {result.returncode} '
                                 f'(0x{result.returncode & 0xffffffff:08X}):\n{result.stdout}')


def test_tighter_body_envelope_can_reduce_routed_distance_without_dropping_fixture(monkeypatch):
    calls=[]
    class Geometry:
        cell=NS(radius=5.); eps=1e-7; deadline=None
        mesh=NS(bounds=np.array([[-100.,-100.,0.],[900.,100.,300.]]))
        obstacle_bounds=[('a',np.array([-50.,-50.,100.]),np.array([50.,50.,200.])),
                         ('a:fixture:0',np.array([-100.,-100.,0.]),np.array([100.,100.,100.])),
                         ('b',np.array([350.,-50.,100.]),np.array([450.,50.,200.])),
                         ('b:fixture:0',np.array([300.,-100.,0.]),np.array([500.,100.,100.]))]
        def checkpoint(self): pass
        def validate(self,pts,cert,c):
            calls.append((pts.copy(),c,len(self.obstacle_bounds))); return True
    def transfer(start,end,u,v,g,c):
        height=250.+g.mesh.bounds[1,0]/10.
        return np.array([start,start+[0,0,height],end+[0,0,height],end]),[u,u,v]
    monkeypatch.setitem(sys.modules,'app.meshflow.global_route_planner',NS(_transfer=transfer))
    g=Geometry(); result=plan_pair(route('a'),route('b',400.),g)
    assert result.points is not None and result.length_mm<result.reference_length_mm
    assert result.points[1,2]==525.
    assert all(c>5 and obstacles==4 for _,c,obstacles in calls)


def test_real_exterior_router_three_mixed_obstacles(monkeypatch):
    # Exercise the exact existing routing function and physical cell predicates
    # without importing PyVista (required only by the full generation module).
    import ast

    import trimesh

    from app.factory.c22_transfers import capture_cell, plan_transfers
    from app.meshflow.geometry import unit
    from tests.test_factory_c22_transfers import body
    tree=ast.parse((ROOT/'app/meshflow/global_route_planner.py').read_text(encoding='utf-8'))
    node=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='_transfer')
    env={'np':np,'unit':unit}; exec(compile(ast.Module(body=[node],type_ignores=[]),'global_route_planner.py','exec'),env)
    monkeypatch.setitem(sys.modules,'app.meshflow.global_route_planner',NS(_transfer=env['_transfer']))
    cyl=trimesh.creation.cylinder(radius=45.,height=100.,sections=12)
    panel=trimesh.Trimesh(vertices=[[-50.,-40.,40.],[50.,-40.,50.],[50.,40.,50.],[-50.,40.,40.]],faces=[[0,1,2],[0,2,3]],process=False)
    models=[body('a'),body('b',400.,mesh=cyl),body('c',800.,mesh=panel)]
    cell=capture_cell(models,NS(nozzle_radius_mm=5.))
    routes=[route('a'),route('b',400.),route('c',800.)]
    transfers=plan_transfers(cell,routes)
    assert [(t.source,t.target) for t in transfers]==[('a','b'),('b','c')]
    assert all(t.points is not None and not t.gun_on for t in transfers)
    g=CellGeometry(cell)
    for i,t in enumerate(transfers):
        np.testing.assert_array_equal(t.points[0],routes[i].world[-1].points[-1])
        np.testing.assert_array_equal(t.points[-1],routes[i+1].world[0].points[0])
        for a,b in zip(t.points[:-1],t.points[1:]):
            assert min(a[2],b[2])>5.
            assert all(geom.segment_clear((a-pos)@R,(b-pos)@R,5.) for geom,R,pos,_,_ in g.items)
