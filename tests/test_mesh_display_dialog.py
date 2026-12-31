"""Qt regression checks; run with the application's installed dependencies."""
import os

os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
import pytest
from PySide6.QtWidgets import QApplication

from app.ui.view_settings_dialog import DEFAULTS, ViewSettingsDialog


@pytest.fixture(scope='module')
def qapp():
    return QApplication.instance() or QApplication([])


def test_mesh_display_live_preview_cancel_and_reset(qapp):
    dlg = ViewSettingsDialog({**DEFAULTS,'mesh_display':'wireframe'})
    received=[]
    dlg.colors_changed.connect(received.append)
    dlg._disp_combo.setCurrentIndex(1)
    assert received[-1]['mesh_display']=='edges'
    dlg._reset_defaults()
    assert dlg._disp_combo.currentIndex()==0
    assert received[-1]['mesh_display']=='solid'
    dlg.reject()
    assert received[-1]['mesh_display']=='wireframe'


def test_mesh_display_invalid_selection_and_accept(qapp):
    dlg=ViewSettingsDialog({**DEFAULTS,'mesh_display':'invalid'})
    assert dlg.colors['mesh_display']=='solid'
    dlg._on_disp_changed(-1)
    assert dlg.colors['mesh_display']=='solid'
    dlg._disp_combo.setCurrentIndex(2)
    dlg.accept()
    assert dlg.colors['mesh_display']=='wireframe'
