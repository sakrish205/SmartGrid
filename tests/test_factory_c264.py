"""Source interpretation, layout conflict preview and actual async actor publication."""
import os
import subprocess
import sys
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
import pytest
import trimesh

from app.factory.layout import group_bounds
from app.factory.manual_layout import layout_problems
from app.factory.unit_detector import UnitDetection, resolve_import_unit
from app.factory.units import rescale_normalized_mesh
from tests.test_factory_b3_shutdown import method
from tests.test_factory_c26 import cell
from tests.test_factory_layout import geometry

ROOT=Path(__file__).resolve().parents[1]


def replacement(model,unit='cm'):
    resolution=resolve_import_unit(UnitDetection('mm','ESTIMATED','Test',1.),unit)
    return geometry(rescale_normalized_mesh(model.geometry.trimesh_mesh,model.source_unit,unit)),resolution


@pytest.mark.parametrize('manual',[False,True])
@pytest.mark.parametrize('count',[1,2])
def test_fixed_floor_scale_is_committed_as_unlocked_preview(manual,count):
    w=cell(positions=((-100.,0.),(100.,0.))[:count],extents=(160.,80.,60.))
    w.configure_layout(replace(w.layout_config,manual=manual,columns=0))
    models=w.ordered_models();m=models[0];old=m.geometry;floor=w.layout_config
    other=models[-1];other_geometry=other.geometry;other_pose=other.transform.copy()
    # 160 mm becomes 160 m, impossible within the 2400 mm fixed floor.
    proposal=w.propose_unit_changes({m.model_id:replacement(m,'m')},revision=w.revision,allow_layout_conflict=True)
    w.commit_unit_changes(proposal,revision=w.revision)
    assert m.source_unit=='m' and m.geometry is not old
    np.testing.assert_allclose(m.geometry.trimesh_mesh.extents,old.trimesh_mesh.extents*1000.)
    assert (w.layout_config.floor_x,w.layout_config.floor_y)==(floor.floor_x,floor.floor_y)
    assert not w.layout_locked and layout_problems(w.ordered_models(),w.layout_config)
    assert not w.generation_eligibility()[0]
    with pytest.raises(ValueError):w.configure_layout(w.layout_config,True)
    assert not w.layout_locked
    if count==2:
        assert other.geometry is other_geometry and other.source_unit=='mm'
        np.testing.assert_array_equal(other.transform,other_pose)
    # Returning to a valid unit restores feasible geometry without reimport.
    proposal=w.propose_unit_changes({m.model_id:replacement(m,'mm')},revision=w.revision,allow_layout_conflict=True)
    w.commit_unit_changes(proposal,revision=w.revision)
    assert not layout_problems(w.ordered_models(),w.layout_config)


def test_workspace_exception_rolls_back_complete_scale_batch(monkeypatch):
    w=cell(positions=((-250.,0.),(250.,0.)),fixed=False)
    models=w.ordered_models();old=[dict(m.__dict__) for m in models]
    revision=w.revision;cfg=w.layout_config;report=w.layout_report;state=w.c1.cell
    proposal=w.propose_unit_changes({m.model_id:replacement(m) for m in models},revision=revision,allow_layout_conflict=True)
    def fail():
        w.c1.sync()
        raise RuntimeError('injected review invalidation failure')
    monkeypatch.setattr(w,'invalidate_layout',fail)
    with pytest.raises(RuntimeError,match='injected'):w.commit_unit_changes(proposal,revision=revision)
    assert w.revision==revision and w.layout_config==cfg and w.layout_report is report and w.c1.cell==state
    for m,before in zip(models,old):
        assert m.geometry is before['geometry'] and m.source_unit==before['source_unit']
        assert m.revision==before['revision']
        np.testing.assert_array_equal(m.transform,before['transform'])


class Actor:
    def __init__(self,visible=True,pickable=True):self.visible=visible;self.pickable=pickable
    def GetVisibility(self):return self.visible
    def GetPickable(self):return self.pickable
    def SetVisibility(self,value):self.visible=bool(value)
    def SetPickable(self,value):self.pickable=bool(value)


@pytest.mark.parametrize('failure',['commit','cleanup','none'])
def test_scene_publication_keeps_one_visible_actor(failure):
    w=cell(positions=((0.,0.),),fixed=False);m=w.active;mid=m.model_id
    old=m.geometry;body=Actor();cap=Actor(True,False);actors=[body,cap]
    def remove(actor,render=False):
        if failure=='cleanup' and actor is body:raise RuntimeError('injected renderer removal failure')
        actors.remove(actor)
    scene=NS(_factory_actors={mid:body},_factory_models={mid:m},_repair_actors={mid:cap},
             _source_locators={id(old.trimesh_mesh):object()},plotter=NS(remove_actor=remove))
    def add(model):
        a=Actor();actors.append(a);scene._factory_actors[model.model_id]=a;scene._factory_models[model.model_id]=model
    scene.add_workpiece=add
    retire=method('app/factory/scene.py','FactoryScene','_retire_unit_actor')
    scene._retire_unit_actor=lambda actor:retire(scene,actor)
    publish=method('app/factory/scene.py','FactoryScene','replace_workpiece_geometries')
    revision=w.revision;proposal=w.propose_unit_changes({mid:replacement(m)},revision=revision)
    def commit():
        if failure=='commit':raise RuntimeError('injected commit failure')
        return w.commit_unit_changes(proposal,revision=revision)
    if failure=='commit':
        with pytest.raises(RuntimeError,match='commit failure'):publish(scene,proposal[0],commit)
        assert m.geometry is old and scene._factory_actors[mid] is body
        assert body.visible and body.pickable and cap.visible and not cap.pickable
        assert actors==[body,cap]
    else:
        publish(scene,proposal[0],commit)
        assert m.geometry is not old and scene._factory_models[mid] is m
        assert not body.visible and not body.pickable
        assert not cap.visible and not cap.pickable
        assert sum(a.visible and a.pickable for a in actors)==1
        assert scene._factory_actors[mid] is not body
        assert id(old.trimesh_mesh) not in scene._source_locators
        if failure=='cleanup':assert scene._retired_unit_actors==[body]
    assert set(scene._factory_actors)==set(scene._factory_models)=={mid}


def _native_async_scale_child():
    # Real controller, real Qt queued signals and ImportWorker.start(), and
    # the actual FactoryScene actor methods on a PyVista renderer. No OpenGL
    # presentation is needed; this intentionally checks VTK actor bounds.
    import gc
    import tempfile
    import time

    import pyvista as pv
    from PySide6.QtCore import QCoreApplication, QEvent, QSettings
    from PySide6.QtWidgets import QApplication, QMainWindow, QVBoxLayout, QWidget
    from shiboken6 import delete, isValid

    from app.factory.controller import FactoryController
    from app.factory.layout import LayoutConfig
    from app.factory.scene import FactoryScene
    from app.factory.workspace import Workpiece
    from app.mesh.preprocessor import preprocess
    from app.mesh.regions import classify_regions
    from app.ui.ribbon import SmartRibbon
    from app.ui.view_settings_dialog import DEFAULTS

    app=QApplication([]);app.setQuitOnLastWindowClosed(False)
    with tempfile.TemporaryDirectory() as settings_dir:
        QSettings.setDefaultFormat(QSettings.Format.IniFormat)
        QSettings.setPath(QSettings.Format.IniFormat,QSettings.Scope.UserScope,settings_dir)
        host=QMainWindow();host.setCentralWidget(QWidget(host));layout=QVBoxLayout(host.centralWidget())
        host._ribbon=SmartRibbon(host);host._factory_active=True
        def no_reload(*args,**kwargs):raise AssertionError('Manual rescaling must not reopen source')
        c=FactoryController(host,lambda:(None,no_reload,preprocess,classify_regions))
        layout.addWidget(c.ribbon);layout.addWidget(c.container)
        c.automatic_mesh_repair=True
        class Scene:
            # Use production actor lifecycle methods, not mocked replacements.
            add_workpiece=FactoryScene.add_workpiece
            remove_workpiece=FactoryScene.remove_workpiece
            replace_workpiece_geometries=FactoryScene.replace_workpiece_geometries
            _retire_unit_actor=FactoryScene._retire_unit_actor
            refresh=FactoryScene.refresh
            set_active=FactoryScene.set_active
            _refresh_fixtures=FactoryScene._refresh_fixtures
            _remove_fixture=FactoryScene._remove_fixture
            _refresh_floor=FactoryScene._refresh_floor
            fit_all=FactoryScene.fit_all
            _fit_bounds=FactoryScene._fit_bounds
            def __init__(self):
                self.plotter=pv.Plotter(off_screen=True)
                self._factory_actors={};self._factory_models={};self._repair_actors={}
                self._fixture_actors={};self._fixture_keys={};self._source_locators={}
                self._floor_actor=None;self._floor_key=None;self.floor_visible=True;self.stands_visible=True
                self._colors=dict(DEFAULTS)
            def shutdown(self):self.plotter.close()
        c.scene=Scene();w=c.workspace
        try:
            def add(name,g):
                model=Workpiece('part.stl',name,g,source_unit='mm')
                model.unit_resolution=resolve_import_unit(UnitDetection('mm','ESTIMATED','Test',1.))
                model.transform[2,3]=-g.bbox_min[2];w.add(model);c.scene.add_workpiece(model)
                w.configure_layout(LayoutConfig(confirmed_mm=True,gap_x=300.,gap_y=300.));c.refresh()
                return model
            g=preprocess(trimesh.creation.box(extents=[1800.,500.,600.]),'part.stl',2)
            a=add('bumper 1',g)
            def change(ids,unit):
                w.select(ids);c.refresh();combo=c.source_units.combo
                assert combo.isEnabled(),combo.toolTip()
                combo.setCurrentIndex(combo.findData(unit));combo.activated.emit(combo.currentIndex())
                assert c.worker is not None,host.statusBar().currentMessage()
                deadline=time.monotonic()+30
                while c.worker is not None and time.monotonic()<deadline:
                    app.processEvents();time.sleep(.005)
                assert c.worker is None,'Queued scale worker did not complete'
                assert not c.errors,c.errors
                assert combo.currentData()==unit,host.statusBar().currentMessage()
                assert not host.statusBar().currentMessage().startswith('Source unit not applied')
                for mid in ids:
                    m=w.get(mid);assert m.source_unit==unit
                    actor=c.scene._factory_actors[mid]
                    assert actor.GetVisibility() and actor.GetPickable()
                    lo,hi=group_bounds(m)
                    np.testing.assert_allclose(np.array(actor.GetBounds()).reshape(3,2),np.column_stack([lo,hi]),rtol=1e-6,atol=1e-5)
                assert set(c.scene._factory_actors)==set(c.scene._factory_models)=={m.model_id for m in w.ordered_models()}
            change([a.model_id],'cm')
            np.testing.assert_allclose(a.geometry.bbox_extents,g.bbox_extents*10.)
            change([a.model_id],'mm')
            b=add('bumper 2',a.geometry);old=b.geometry
            change([a.model_id],'cm')
            assert b.geometry is old and b.source_unit=='mm'
            change([a.model_id],'mm')
            change([a.model_id,b.model_id],'cm')
            np.testing.assert_allclose(a.geometry.bbox_extents,g.bbox_extents*10.)
            np.testing.assert_allclose(b.geometry.bbox_extents,g.bbox_extents*10.)
            change([a.model_id,b.model_id],'mm')
            w.configure_layout(replace(w.layout_config,floor_x=10000.,floor_y=6000.));c.refresh()
            change([a.model_id],'cm')
            assert w.layout_config.floor_x==10000. and not w.layout_locked
            assert 'conflict' in host.statusBar().currentMessage().lower()
            assert not w.generation_eligibility()[0]
            with pytest.raises(ValueError):w.configure_layout(w.layout_config,True)
        finally:
            c.shutdown();host.close()
            if isValid(host):delete(host)
            gc.collect();QCoreApplication.sendPostedEvents(None,QEvent.Type.DeferredDelete);app.processEvents()
    if isValid(app):delete(app)
    gc.collect()


def test_native_async_factory_controller_and_real_actor_bounds():
    env=os.environ.copy();env['QT_QPA_PLATFORM']='offscreen'
    result=subprocess.run([sys.executable,'-X','faulthandler','-u','-c',
        'from tests.test_factory_c264 import _native_async_scale_child; _native_async_scale_child()'],
        cwd=ROOT,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,errors='replace',timeout=120)
    assert result.returncode==0,result.stdout
