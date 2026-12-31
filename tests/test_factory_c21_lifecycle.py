"""C2.1 lifecycle and existing clearance integration contracts."""
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest


def test_c21_last_remove_unlocks_and_preserves_settings():
    from app.factory.validation import Status
    from app.factory.workspace import Workpiece, Workspace
    w=Workspace(); w.global_settings.pitch_mm=73.
    geometry=NS(bbox_min=np.zeros(3),bbox_max=np.ones(3),up_axis=2)
    a=Workpiece('a','a',geometry); b=Workpiece('b','b',geometry)
    w.add(a); w.add(b); w.layout_locked=True; w.c1.sync()
    w.remove(a.model_id); assert w.layout_locked
    w.remove(b.model_id); assert not w.layout_locked and w.layout_plan is None
    assert w.layout_report.status==Status.NOT_CHECKED and w.active_id is None and not w.selected_ids
    assert w.global_settings.pitch_mm==73.
    assert w.arrange_preview() is None and w.layout_plan is None
    w.add(Workpiece('c','c',geometry)); assert len(w.ordered_models())==1


def test_c21_existing_clearance_blocks_connector(monkeypatch):
    import app.path.automatic_clearance as clearance
    from app.path.generation_service import checked_preview_routes
    from app.path.path_model import Connection, PaintRoute
    points=np.array([[0.,0.,0.],[1.,0.,0.]])
    c=Connection(0,0,1,points,True)
    route=PaintRoute('TOP',[],[c],'mm',100.,0,1.)
    def check(routes,mesh,radius,details):
        assert not routes[0].passes
        details.append({'route':'TOP','kind':'connector','id':0})
    monkeypatch.setattr(clearance,'detect_automatic_clearance',check)
    result,notes=checked_preview_routes([route],object(),'Adaptive',100.,10.)
    assert not result[0].connections and route.connections==[c] and notes


def test_c21_shared_service_source_contract():
    root=Path(__file__).resolve().parents[1]
    standard=(root/'app/main_window.py').read_text(encoding='utf-8')
    factory=(root/'app/factory/c2_routes.py').read_text(encoding='utf-8')
    service=(root/'app/path/generation_service.py').read_text(encoding='utf-8')
    for fn in ('generate_adaptive','generate_conform','generate_meshflow','estimate_route_coverage'):
        assert fn in standard and 'engine.'+fn in factory
    for fn in ('generate_improved_adaptive_route','generate_improved_conform_route','generate_global_route'):
        assert fn in service
    assert 'allow_preview_bridges' not in factory


_QAPP=None

def test_c21_native_sidebar_collapse_resize_and_restore(tmp_path,monkeypatch):
    global _QAPP
    monkeypatch.setenv('QT_QPA_PLATFORM','offscreen')
    from PySide6.QtCore import QSettings
    from PySide6.QtWidgets import QApplication, QHBoxLayout, QPushButton, QWidget

    from app.factory.c21_sidebars import SidebarLayout
    _QAPP=QApplication.instance() or QApplication([])
    host=QWidget(); host.resize(1200,650)
    layout=QHBoxLayout(host); left=QWidget(host); layout.addWidget(left)
    scene=QWidget(host); right=QWidget(host)
    settings=QSettings(str(tmp_path/'sidebar.ini'),QSettings.Format.IniFormat)
    c=NS(container=host,container_layout=layout,panel=left,scene=scene,setup_panel=right,
         workspace=NS(ordered_models=lambda:(object(),)),_factory_settings=settings,
         manage_button=QPushButton(),arrange_button=QPushButton(),panel_preference=True)
    c.manage_button.setCheckable(True); c.arrange_button.setCheckable(True)
    sidebars=SidebarLayout(c); host.show(); _QAPP.processEvents()
    sidebars.set_expanded('right',True); _QAPP.processEvents()
    assert left.isVisible() and right.isVisible()
    sidebars.splitter.setSizes([330,500,320]); _QAPP.processEvents(); sidebars._moved()
    saved=sidebars.widths['left']; assert saved>=250
    sidebars.set_expanded('left',False); _QAPP.processEvents()
    assert not left.isVisible() and sidebars.panes['left'].width()==40
    sidebars.set_maximized(True); _QAPP.processEvents()
    assert not sidebars.panes['left'].isVisible() and not sidebars.panes['right'].isVisible()
    sidebars.set_maximized(False); sidebars.set_expanded('left',True); _QAPP.processEvents()
    assert left.isVisible() and right.isVisible() and sidebars.widths['left']==saved
    assert settings.value('c21/left_width',type=int)==saved
    sidebars.reset(); _QAPP.processEvents()
    assert sidebars.desired=={'left':True,'right':False} and not right.isVisible()
    host.close()
