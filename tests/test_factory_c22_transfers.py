"""C2.2 physical snapshot, transfer and queued-publication regressions."""
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest
import trimesh

from app.factory.c1_state import immutable_array
from app.factory.c22_transfers import (
    CellGeometry,
    capture_cell,
    plan_transfers,
    route_identity,
)


def body(mid, x=0., visible=True, mesh=None):
    mesh=trimesh.creation.box(extents=[100.,100.,100.]) if mesh is None else mesh
    T=np.eye(4); T[:3,3]=[x,0.,150.]
    stand=trimesh.creation.box(extents=[40.,40.,100.]); stand.apply_translation([0.,0.,50.])
    fixture=NS(parts=(NS(vertices=stand.vertices,faces=stand.faces),),
               translation=lambda matrix: np.array([matrix[0,3],matrix[1,3],0.]))
    return NS(model_id=mid,geometry=NS(trimesh_mesh=mesh),fixture=fixture,transform=T,visible=visible)


def route(mid,x=0.,z=230.,normal=(0.,0.,1.),operation='batch'):
    pts=immutable_array(np.array([[x-20.,0.,z],[x+20.,0.,z]]))
    n=immutable_array(np.tile(np.asarray(normal,float),(2,1)))
    t=immutable_array(np.tile([1.,0.,0.],(2,1)))
    return NS(model_id=mid,key='key-'+mid,operation=operation,
              world=(NS(points=pts,normals=n,tangents=t,gun_on=True),))


def test_snapshot_includes_hidden_and_fixtures():
    a=body('a'); b=body('b',400.,False,a.geometry.trimesh_mesh)
    cell=capture_cell([a,b],NS(nozzle_radius_mm=5.))
    assert {o.name for o in cell.obstacles}=={'a','b','a:fixture:0','b:fixture:0'}
    assert cell.obstacles[0].vertices is cell.obstacles[2].vertices
    assert cell.radius==5. and cell.floor==0.
    old=cell.obstacles[2].transform.copy(); b.transform[0,3]+=999.
    np.testing.assert_array_equal(cell.obstacles[2].transform,old)
    with pytest.raises(ValueError): cell.obstacles[0].vertices.setflags(write=True)


def test_snapshot_requires_fixture_and_valid_radius():
    a=body('a'); a.fixture=None
    with pytest.raises(ValueError,match='fixture'): capture_cell([a],None)
    with pytest.raises(ValueError,match='radius'): capture_cell([body('a')],NS(nozzle_radius_mm=-1.))


def test_route_identity_includes_operation():
    assert route_identity([route('a')])!=route_identity([route('a',operation='new')])


def test_no_pairs_does_not_construct_geometry():
    assert plan_transfers(None,[route('a')])==()
    assert plan_transfers(None,[])==()


def test_adapter_rejects_floor_before_querying_obstacles():
    g=CellGeometry.__new__(CellGeometry); g.cell=NS(floor=0.); g.eps=1e-7
    g.cancel=lambda:False; g.deadline=None; g.items=[object()]
    assert not g.exterior_segment([0.,0.,5.],[1.,0.,10.],[0.,0.,1.],5.)


def test_adapter_checks_all_obstacles_in_local_frame():
    calls=[]
    def predicate(name,allowed):
        def check(a,b,n,c): calls.append((name,a,b,n,c)); return allowed
        return NS(exterior_segment=check)
    g=CellGeometry.__new__(CellGeometry); g.cell=NS(floor=0.); g.eps=1e-7
    g.cancel=lambda:False; g.deadline=None
    R=np.array([[0.,-1.,0.],[1.,0.,0.],[0.,0.,1.]])
    g.items=[(predicate('source',True),np.eye(3),np.zeros(3),None,None),
             (predicate('hidden fixture',False),R,np.array([10.,20.,0.]),None,None)]
    assert not g.exterior_segment([10.,21.,50.],[10.,22.,50.],[0.,1.,0.],5.)
    assert [c[0] for c in calls]==['source','hidden fixture']
    np.testing.assert_allclose(calls[1][1],[1.,0.,50.]); np.testing.assert_allclose(calls[1][3],[1.,0.,0.])


def test_cancel_checkpoint():
    g=CellGeometry.__new__(CellGeometry); g.cancel=lambda:True; g.deadline=None
    with pytest.raises(InterruptedError): g.checkpoint()


def test_native_three_body_transfers():
    models=[body('a'),body('b',400.),body('c',800.)]
    cell=capture_cell(models,NS(nozzle_radius_mm=5.))
    routes=[route('a'),route('b',400.),route('c',800.)]
    result=plan_transfers(cell,routes)
    assert len(result)==2 and all(t.points is not None and not t.gun_on for t in result)
    for i,t in enumerate(result):
        assert (t.source,t.target)==(routes[i].model_id,routes[i+1].model_id)
        np.testing.assert_array_equal(t.points[0],routes[i].world[-1].points[-1])
        np.testing.assert_array_equal(t.points[-1],routes[i+1].world[0].points[0])
        assert t.length_mm==pytest.approx(np.linalg.norm(np.diff(t.points,axis=0),axis=1).sum())
        assert len(t.endpoint_frames)==2 and not t.points.flags.writeable


def test_native_hidden_obstacle_and_fixture_are_checked():
    a,b=body('a'),body('b',400.,False)
    cell=capture_cell([a,b],NS(nozzle_radius_mm=5.)); g=CellGeometry(cell)
    assert not g.exterior_segment([320.,0.,150.],[480.,0.,150.],[0.,0.,1.],5.)
    assert not g.exterior_segment([360.,0.,50.],[440.,0.,50.],[0.,0.,1.],5.)
    assert g.exterior_segment([100.,0.,300.],[500.,0.,300.],[0.,0.,1.],5.)


def test_native_blocked_endpoint_reports_gap():
    # Exit is embedded in a closed source body; no emitted route is allowed.
    cell=capture_cell([body('a'),body('b',400.)],NS(nozzle_radius_mm=5.))
    result=plan_transfers(cell,[route('a',z=150.),route('b',400.)])
    assert len(result)==1 and result[0].points is None and result[0].reason and result[0].length_mm==0.


def test_native_detour_around_hidden_body():
    # A raised hidden body blocks the direct transfer. An exterior route must
    # go around it or explicitly remain unresolved, never cross it.
    models=[body('a'),body('b',400.),body('hidden',200.,False)]
    models[-1].transform[2,3]=250.
    cell=capture_cell(models,NS(nozzle_radius_mm=5.)); g=CellGeometry(cell)
    assert not g.exterior_segment([20.,0.,230.],[380.,0.,230.],[0.,0.,1.],5.)
    t=plan_transfers(cell,[route('a'),route('b',400.)])[0]
    if t.points is None: assert t.reason
    else:
        for a,b in zip(t.points[:-1],t.points[1:]):
            assert all(geom.segment_clear((a-pos)@R,(b-pos)@R,5.) for geom,R,pos,_,_ in g.items)
            assert min(a[2],b[2])>5.


def test_controller_removes_only_bottom_buttons():
    root=Path(__file__).resolve().parents[1]
    gui=(root/'app/factory/c2_gui.py').read_text(encoding='utf-8')
    controller=(root/'app/factory/controller.py').read_text(encoding='utf-8')
    assert "QCheckBox('Show Paths')" not in gui
    assert "for label in ('Show All','Remove')" not in controller
    assert "self.perform_action('Remove')" in controller
    assert "QPushButton('Coverage Report')" in gui
    assert "QPushButton('Generate All')" in gui


_QAPP=None

def test_qt_worker_waits_for_gui_publication(monkeypatch):
    global _QAPP
    monkeypatch.setenv('QT_QPA_PLATFORM','offscreen')
    from PySide6.QtCore import QEventLoop, QObject, Qt, QTimer
    from PySide6.QtWidgets import QApplication, QVBoxLayout, QWidget

    from app.factory import c2_gui
    from app.robot import robot_profile
    _QAPP=QApplication.instance() or QApplication([])
    events=[]; errors=[]; loop=QEventLoop()
    jobs=[NS(model_id='a'),NS(model_id='b')]
    def gen(job,cancel):
        events.append('generate:'+job.model_id)
        return route(job.model_id)
    monkeypatch.setattr(c2_gui,'generate',gen)
    monkeypatch.setattr(c2_gui,'local_cache_key',lambda job:job.model_id)
    monkeypatch.setattr(robot_profile,'get_active_profile',lambda:None)
    controller=QObject(); controller.closing=False
    controller.workspace=NS(c1=NS(set_profile=lambda profile:None))
    host=QWidget(); ui=c2_gui.RouteUI(controller,QVBoxLayout(host))
    published=[]
    def publish(ticket,jobs,result):
        published.append(result.model_id); return True
    ui.repo=NS(publish=publish)
    ui.sync=lambda:events.append('display:'+published[-1])
    worker=c2_gui.Worker(jobs,ui); ui.worker=worker; ui.ticket=object()
    original_ack=worker.acknowledge
    def acknowledge(accepted):
        events.append('ack:'+published[-1]); original_ack(accepted)
    worker.acknowledge=acknowledge
    # Exercise the production GUI slot, not an independent test-only signal bridge.
    worker.result_ready.connect(ui.result_ready,Qt.ConnectionType.QueuedConnection)
    worker.finished.connect(loop.quit,Qt.ConnectionType.QueuedConnection)
    timer=QTimer(); timer.setSingleShot(True)
    def timeout(): errors.append('Timed out'); worker.requestInterruption(); loop.quit()
    timer.timeout.connect(timeout); timer.start(5000)
    worker.start(); loop.exec(); timer.stop(); worker.requestInterruption(); assert worker.wait(5000)
    assert not errors and not worker.errors
    assert events==['generate:a','display:a','ack:a','generate:b','display:b','ack:b']
    assert set(worker.results)=={'a','b'}
    ui.worker=None; host.close()
