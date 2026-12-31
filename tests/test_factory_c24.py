"""C2.4 regression contracts: source identity, fixed floor and transfer selection."""
import sys
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from app.factory.c22_transfers import plan_pair
from app.factory.c24_support import display_name, progress_scope, report, stage_fraction
from app.factory.layout import (
    LayoutConfig,
    clearance_violations,
    grid_plan,
    group_bounds,
    validate_floor,
)
from app.factory.workspace import Workpiece, Workspace
from tests.test_factory_c22_transfers import route


@pytest.mark.parametrize('sizes,xy', [([[120,60],[100,50],[80,40]],(380,100)), ([[120,60],[100,50],[80,40]],(160,250)), ([[100,80],[80,80],[90,70],[70,70]],(250,250))])
def test_fixed_grid_fits(sizes,xy):
    sizes=np.asarray(sizes,float); cfg=LayoutConfig(gap_x=10.,gap_y=10.,floor_x=xy[0],floor_y=xy[1],edge=5.)
    p=grid_plan(sizes,cfg); lim=np.asarray(xy)/2-5
    lo=p.centres-sizes/2; hi=p.centres+sizes/2
    assert np.all(lo>=-lim-1e-7) and np.all(hi<=lim+1e-7)
    assert not clearance_violations([(str(i),lo[i],hi[i]) for i in range(len(sizes))],p.gaps)
    np.testing.assert_array_equal(p.centres,grid_plan(sizes,cfg).centres)

@pytest.mark.parametrize('cfg',[LayoutConfig(floor_x=10),LayoutConfig(floor_x=0,floor_y=10),LayoutConfig(floor_x=10,floor_y=10,edge=5),LayoutConfig(floor_x=10,floor_y=10,edge=-1)])
def test_invalid_floor_even_empty(cfg):
    w=Workspace()
    with pytest.raises(ValueError): w.configure_layout(cfg)
    assert w.layout_config==LayoutConfig()


def make_workspace():
    w=Workspace(); geom=NS(bbox_min=np.zeros(3),bbox_max=np.array([100.,70.,50.]),up_axis=2)
    for name in ('cuboid','car','bumper'):
        w.add(Workpiece(name,'01 — '+name,geom))
    return w


def test_fixed_floor_hidden_occupancy_and_atomic_failure():
    w=make_workspace(); m=w.ordered_models()[1]; w.set_visible(m.model_id,False)
    cfg=LayoutConfig(confirmed_mm=True,gap_x=10,gap_y=10,floor_x=400,floor_y=200,edge=10)
    w.configure_layout(cfg); assert len(w.layout_plan.centres)==3
    transforms=[x.transform.copy() for x in w.ordered_models()]
    with pytest.raises(ValueError,match='No arrangement'): w.configure_layout(replace(cfg,floor_x=50))
    assert w.layout_config==cfg
    for a,b in zip(w.ordered_models(),transforms): np.testing.assert_array_equal(a.transform,b)
    for x in w.ordered_models():
        lo,hi=group_bounds(x); lim=np.array([190.,90.]); assert np.all(lo[:2]>=-lim) and np.all(hi[:2]<=lim)
    w.clear(); assert w.layout_config.floor_x==400 and not w.layout_locked


def test_display_numbering_preserves_internal_ids():
    w=make_workspace(); a,b,c=w.ordered_models(); original=(a.name,c.name,a.model_id,c.model_id)
    assert [display_name(w,m) for m in w.ordered_models()]==['01 — cuboid','02 — car','03 — bumper']
    w.set_visible(b.model_id,False); w.select([c.model_id]); assert display_name(w,c)=='03 — bumper'
    w.remove(b.model_id); assert display_name(w,c)=='02 — bumper'
    assert original==(a.name,c.name,a.model_id,c.model_id)
    w.clear(); w.add(a); assert display_name(w,a)=='01 — cuboid'


def test_progress_scope_is_thread_local_and_stage_work_is_measured():
    from concurrent.futures import ThreadPoolExecutor
    def run(tag):
        values=[]
        with progress_scope(lambda *event: values.append(event)):
            report(tag,1,4); report(tag,2,4)
        report('outside'); return values
    with ThreadPoolExecutor(2) as pool: a,b=pool.map(run,('A','B'))
    assert a==[('A',1,4),('A',2,4)] and b==[('B',1,4),('B',2,4)]
    assert stage_fraction('Adaptive grid sampling',2,4)>stage_fraction('Adaptive grid sampling',1,4)
    assert stage_fraction('Coverage sampling',4,4)<1
    assert stage_fraction('Transfer candidates',4,4)<1


def test_existing_transfer_candidates_choose_shorter_routed_valid_one(monkeypatch):
    # Test selection logic in isolation; the existing native clearance tests
    # separately exercise the real exterior predicates on the user's machine.
    calls=[]; validated=[]
    bounds=np.array([[-50.,-50.,0.],[850.,50.,200.]])
    class Geometry:
        cell=NS(radius=5.); eps=1e-7; deadline=None
        mesh=NS(bounds=bounds.copy())
        obstacle_bounds=[('a',np.array([-50.,-50.,0.]),np.array([50.,50.,200.])),('b',np.array([350.,-50.,0.]),np.array([450.,50.,200.]))]
        def checkpoint(self): pass
        def validate(self,points,cert,c):
            validated.append(points.copy()); return points[1,2]!=240.
    def transfer(start,end,u,v,g,c):
        calls.append(g.mesh.bounds.copy()); height=700. if g.mesh.bounds[1,0]>500 else 260.
        if len(calls)==3: height=240. # shorter but rejected by full validation
        pts=np.array([start,[start[0],0,height],[end[0],0,height],end]); return pts,[u,u,v]
    monkeypatch.setitem(sys.modules,'app.meshflow.global_route_planner',NS(_transfer=transfer))
    g=Geometry(); t=plan_pair(route('a'),route('b',400.),g)
    assert t.points is not None and len(t.points)==4 and t.points[1,2]==260.
    assert len(validated)>1 and not t.gun_on
    assert t.reference_length_mm>t.length_mm and t.candidate_count>1
    np.testing.assert_array_equal(g.mesh.bounds,bounds)
    assert g.deadline is None


def test_ui_controls_source_contract():
    root=Path(__file__).resolve().parents[1]; gui=(root/'app/factory/c2_gui.py').read_text(); controller=(root/'app/factory/controller.py').read_text(); setup=(root/'app/factory/layout_ui.py').read_text()
    assert 'coverage_scope' not in gui and 'self.stage_progress' in gui
    assert 'Mount Selected' in controller and 'Mount All' in controller
    assert 'Reset Sidebar Layout' not in controller and 'Advanced workpiece settings' not in controller
    assert 'self.close_button' not in setup


def test_native_sequential_engines_and_progress_equivalence():
    from app.factory.c2_routes import generate
    from tests.test_factory_c2_native import job
    jobs=[replace(job(mode,['TOP']),model_id=mode) for mode in ('Adaptive','Conform','Mesh Flow')]
    baseline=[generate(j) for j in jobs]
    def run(j):
        events=[]
        with progress_scope(lambda *event:events.append(event)): result=generate(j)
        return result,events
    results=[run(j) for j in jobs]
    for a,(b,events) in zip(baseline,results):
        assert events and any(total is not None and total>0 for _,_,total in events)
        assert a.coverage==pytest.approx(b.coverage) and np.array_equal(a.coverage_states,b.coverage_states)
        assert len(a.world)==len(b.world)
        for x,y in zip(a.world,b.world):
            assert x.kind==y.kind and x.gun_on==y.gun_on
            np.testing.assert_allclose(x.points,y.points,atol=1e-7,rtol=0)
            if x.gun_on:
                np.testing.assert_allclose(x.normals,y.normals,atol=1e-7,rtol=0)
                np.testing.assert_allclose(x.tangents,y.tangents,atol=1e-7,rtol=0)


def test_qt_incremental_transfers(monkeypatch):
    monkeypatch.setenv('QT_QPA_PLATFORM','offscreen')
    from PySide6.QtCore import QEventLoop, Qt, QTimer
    from PySide6.QtWidgets import QApplication

    from app.factory import c2_gui
    from app.factory.c22_transfers import Transfer
    global _QAPP
    _QAPP=QApplication.instance() or QApplication([]); loop=QEventLoop(); events=[]; errors=[]
    jobs=[NS(model_id=mid) for mid in ('a','b','c')]
    monkeypatch.setattr(c2_gui,'local_cache_key',lambda job:job.model_id)
    monkeypatch.setattr(c2_gui,'generate',lambda job,cancel:route(job.model_id))
    monkeypatch.setattr(c2_gui,'CellGeometry',lambda cell,cancel:object())
    monkeypatch.setattr(c2_gui,'plan_pair',lambda a,b,g:Transfer(a.model_id,b.model_id,None,0.,'test'))
    worker=c2_gui.Worker(jobs,None,object(),order=('a','b','c'))
    def accept(result): events.append(('route',result.model_id)); worker.acknowledge(True)
    def transfer(t,identity): events.append(('transfer',t.source,t.target))
    worker.result_ready.connect(accept,Qt.ConnectionType.QueuedConnection)
    worker.transfer_ready.connect(transfer,Qt.ConnectionType.QueuedConnection)
    worker.finished.connect(loop.quit,Qt.ConnectionType.QueuedConnection)
    timer=QTimer(); timer.setSingleShot(True)
    def timeout(): errors.append('Timed out'); worker.requestInterruption(); loop.quit()
    timer.timeout.connect(timeout); timer.start(5000); worker.start(); loop.exec(); timer.stop(); worker.requestInterruption(); assert worker.wait(5000)
    assert not errors and not worker.errors
    assert [(t.source,t.target) for t in worker.transfers]==[('a','b'),('b','c')]
    for a,b in [('a','b'),('b','c')]: assert events.index(('transfer',a,b))>max(events.index(('route',a)),events.index(('route',b)))
    assert events.index(('transfer','a','b'))<events.index(('route','c'))


def test_fixed_floor_fixture_footprint_is_included():
    from app.factory.layout import propose_transforms
    w=make_workspace(); m=w.ordered_models()[0]
    m.fixture=NS(parts=(NS(vertices=np.array([[-180.,-20.,0.],[180.,20.,10.]])),),translation=lambda matrix: matrix[:3,3])
    with pytest.raises(ValueError,match='No arrangement'):
        propose_transforms((m,),LayoutConfig(floor_x=350,floor_y=300,gap_x=10,gap_y=10))
    transforms,plan=propose_transforms((m,),LayoutConfig(floor_x=400,floor_y=300,gap_x=10,gap_y=10))
    assert plan.extent[0]>=360 and set(transforms)=={m.model_id}


@pytest.mark.parametrize('all_models,expected',[(False,('b',)),(True,('b','c'))])
def test_direct_mount_reuses_mount_entry_point_and_skips_mounted(all_models,expected):
    from app.factory.mounting import MountSpec
    from tests.test_factory_b3_shutdown import method
    calls=[]; models=[NS(model_id='a',fixture=object()),NS(model_id='b',fixture=None),NS(model_id='c',fixture=None)]
    w=NS(layout_locked=False,layout_config=NS(confirmed_mm=True),selected_ids={'a','b'},ordered_models=lambda:models,select=lambda ids:calls.append(('select',tuple(ids))))
    c=NS(busy=False,workspace=w,create_scene=lambda:None,refresh=lambda:None,setup_panel=NS(mount_editor=NS(spec=lambda:MountSpec(height=900.))),apply_mount=lambda spec,*,target_ids:calls.append(('mount',spec,tuple(target_ids))),window=None)
    direct=method('app/factory/controller.py','FactoryController','direct_mount',replace=replace,QMessageBox=NS(warning=lambda *a:pytest.fail(str(a))))
    direct(c,all_models); assert calls==[('mount',MountSpec(height=900.),expected)]
    calls.clear(); w.layout_locked=True; direct(c,all_models); assert not calls


def test_lock_action_reuses_existing_review_and_unlock():
    from tests.test_factory_b3_shutdown import method
    calls=[]; w=NS(layout_locked=False,ordered_models=lambda:(object(),)); panel=NS(_unlock=lambda:calls.append('unlock'),_review=lambda:calls.append('review'),open_stage=lambda stage:calls.append(stage))
    c=NS(busy=False,workspace=w,setup_panel=panel,create_scene=lambda:None,set_setup_visible=lambda shown:calls.append(shown))
    toggle=method('app/factory/controller.py','FactoryController','toggle_position_lock')
    toggle(c); assert calls==[True,2,'review']
    calls.clear(); w.layout_locked=True; toggle(c); assert calls==['unlock']
