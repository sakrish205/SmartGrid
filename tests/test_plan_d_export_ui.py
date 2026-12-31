"""Plan D preview export integration, excluding Qt display (Windows smoke test separately)."""
import ast
import json
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from app.export import factory_adapter as adapter
from app.factory.c22_transfers import Transfer, route_identity
from app.factory.d_export_ui import export_separate, prepare_contexts, selected_ids
from app.robot.robot_profile import RobotProfile
from tests.test_factory_c2_routes import repo
from tests.test_plan_d_core import ready

ROOT=Path(__file__).resolve().parents[1]


def controller(repo):
    w=ready(repo);w.active_id='a';w.selected_ids={'b'}
    ui=NS(repo=repo,transfers=(Transfer('a','b',np.array([[1.,0,0],[100.,0,0]]),99.),))
    def key():
        return (w.c1.cell,w.c1.profile,route_identity(tuple(r for m in w.models for r in (repo.current(m.model_id),) if r is not None)))
    ui.current_transfer_key=key;ui.transfer_key=key()
    return NS(workspace=w,c2_ui=ui,busy=False,closing=False)


def test_scope_and_current_transfers(repo):
    c=controller(repo)
    assert selected_ids(c.workspace,'active')==('a',)
    assert selected_ids(c.workspace,'selected')==('b',)
    assert selected_ids(c.workspace,'all')==('a','b')
    ctx=prepare_contexts(c,'all',False,None)[0]
    assert not ctx.gaps and len(ctx.routes[0].connections)==1
    c.c2_ui.transfer_key=('stale',)
    ctx=prepare_contexts(c,'all',False,None)[0]
    assert ctx.gaps==((0,1),) and not ctx.routes[0].connections
    contexts=prepare_contexts(c,'all',True,None)
    assert len(contexts)==2 and all(not x.gaps for x in contexts)


def test_busy_and_profile_fail_closed(repo):
    c=controller(repo);c.busy=True
    with pytest.raises(ValueError,match='operation'):prepare_contexts(c,'all',False,None)
    c.busy=False
    with pytest.raises(ValueError,match='profile changed'):prepare_contexts(c,'all',False,RobotProfile(name='Other'))
    c.workspace.models[0].settings.pitch_mm=55
    with pytest.raises(ValueError,match='stale'):prepare_contexts(c,'all',False,None)


def test_batch_publication_and_no_partial_files(repo,tmp_path,monkeypatch):
    c=controller(repo);contexts=prepare_contexts(c,'all',True,None)
    target=export_separate(contexts,'json',tmp_path)
    paths=sorted(target.glob('*.json'))
    assert len(paths)==2 and all(json.loads(p.read_text())['factory']['execution_authority'] is False for p in paths)
    assert not any(x.name.startswith('.smartgrid-export-') for x in tmp_path.iterdir())
    original=adapter.export
    def fail(ctx,*args,**kwargs):
        if ctx is contexts[1]:raise OSError('injected failure')
        original(ctx,*args,**kwargs)
    monkeypatch.setattr(adapter,'export',fail)
    with pytest.raises(OSError):export_separate(contexts,'json',tmp_path)
    assert list(tmp_path.iterdir())==[target]


def test_mode_menu_and_ribbon_wiring():
    mw=(ROOT/'app/main_window.py').read_text(encoding='utf-8')
    ctl=(ROOT/'app/factory/controller.py').read_text(encoding='utf-8')
    ast.parse(mw);ast.parse(ctl)
    assert 'self._factory_export_menu.menuAction().setVisible(enabled)' in mw
    assert 'self._standard_export_menu.menuAction().setVisible(not enabled)' in mw
    assert 'self._factory_export_actions[key] = action' in mw
    assert 'b.clicked.connect(action.trigger)' in ctl
    assert 'SmartGrid V7.4B.0-preview.8.3  -  3D Surface Grid & Pitch Mapper' in mw


def _native_ribbon_smoke():
    import tempfile

    from PySide6.QtCore import QSettings
    from PySide6.QtGui import QAction
    from PySide6.QtWidgets import QApplication, QMainWindow, QWidget

    from app.factory.controller import FactoryController
    from app.ui.ribbon import SmartRibbon
    app=QApplication([])
    with tempfile.TemporaryDirectory() as settings:
        QSettings.setDefaultFormat(QSettings.Format.IniFormat)
        QSettings.setPath(QSettings.Format.IniFormat,QSettings.Scope.UserScope,settings)
        host=QMainWindow();host.setCentralWidget(QWidget(host));host._ribbon=SmartRibbon(host);host._factory_active=True
        host._factory_export_actions={};events=[]
        menu=host.menuBar().addMenu('Export')
        for key in ('json','csv','olp','stl','full_pack'):
            action=QAction(key,host);menu.addAction(action)
            action.triggered.connect(lambda checked=False,key=key:events.append(key))
            host._factory_export_actions[key]=action
        c=FactoryController(host,lambda:None)
        try:
            assert set(c.export_buttons)==set(host._factory_export_actions)
            for key,button in c.export_buttons.items():
                button.click();assert events[-1]==key
                host._factory_export_actions[key].trigger();assert events[-1]==key
            assert len(events)==10
            import trimesh

            from tests.test_factory_layout import geometry
            models=c.workspace.make_instances('part.stl',geometry(trimesh.creation.box(extents=[100,100,100])),3)
            a,b,d=models
            for m in models: c.workspace.add(m)
            c.workspace.set_individual_path([a.model_id],True,{'mode':'Adaptive','pitch_mm':80.,'standoff_mm':90.})
            c.workspace.set_individual_path([b.model_id],True,{'mode':'Conform','pitch_mm':120.,'standoff_mm':180.})
            c.workspace.select([a.model_id,b.model_id]); c.refresh()
            c.configure_individual_path()
            assert c.path_scope.currentText()=='Selected'
            assert c.mode.currentText()=='Mixed' and c.pitch.spin.text()=='Mixed' and c.standoff.spin.text()=='Mixed'
            c.pitch.spin.setValue(200.)
            assert a.settings.pitch_mm==b.settings.pitch_mm==200.
            assert a.settings.mode=='Adaptive' and b.settings.mode=='Conform'
            assert (a.settings.standoff_mm,b.settings.standoff_mm)==(90.,180.)
            assert not d.individual_path
            c.reset_selected_path()
            assert not a.individual_path and not b.individual_path
            c.workspace.select([]); c.refresh(); assert c.path_scope.currentText()=='Global'
            from PySide6.QtWidgets import QMenu
            menu=QMenu(host); c.context_menu(menu)
            assert {'Visibility','Mounting','Path Settings','View'} <= {x.text() for x in menu.actions()}
        finally:
            c.shutdown();host.close();app.processEvents()


def test_native_factory_export_button_actions():
    pytest.importorskip('PySide6')
    import os
    import subprocess
    import sys
    env=os.environ.copy();env['QT_QPA_PLATFORM']='offscreen'
    run=subprocess.run([sys.executable,'-X','faulthandler','-c','from tests.test_plan_d_export_ui import _native_ribbon_smoke; _native_ribbon_smoke()'],cwd=ROOT,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,errors='replace',timeout=90)
    assert run.returncode==0,run.stdout
