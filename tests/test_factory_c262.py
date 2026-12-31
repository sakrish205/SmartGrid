"""Custom arrangement, position-lock separation and non-modal unit integration."""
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
from tests.test_factory_b3_shutdown import method
from tests.test_factory_c26 import cell
from tests.test_factory_layout import geometry

ROOT = Path(__file__).resolve().parents[1]


def test_custom_columns_pack_then_preserve_mouse_edits_and_lock():
    w = cell(positions=((-600., 0.), (600., 0.), (0., 600.)))
    w.configure_layout(replace(w.layout_config, manual=False, columns=0))
    w.configure_layout(replace(w.layout_config, manual=True, columns=2))
    assert w.layout_plan.columns == 2 and w.layout_config.manual
    m = w.active
    w.commit_manual(m.model_id, xy=(-700., -700.))
    w.commit_manual(m.model_id, steps=1)
    before = [m.transform.copy() for m in w.ordered_models()]
    grid = w.layout_config.manual_grid
    for locked in (False, True, False):
        w.configure_layout(w.layout_config, locked)
        assert w.layout_config.manual and w.layout_config.columns == 2
        assert w.layout_config.manual_grid == grid
        for model, original in zip(w.ordered_models(), before):
            np.testing.assert_array_equal(model.transform, original)
    assert not layout_problems(w.ordered_models(), w.layout_config)
    w.configure_layout(replace(w.layout_config, columns=1))
    assert w.layout_plan.columns == 1 and w.layout_config.manual


def test_review_click_locks_estimated_units_and_starts_validation():
    w = cell(positions=((0., 0.),))
    m = w.active
    m.unit_resolution = resolve_import_unit(UnitDetection(None, 'UNKNOWN', 'Missing', None))
    controller = NS(apply_arrangement=w.configure_layout, start_validation=Mock())
    panel = NS(workspace=w, controller=controller, _arrange_dirty=False, _mount_dirty=False,
               _perform=lambda action: (action(), True)[1], sync=Mock())
    review = method('app/factory/layout_ui.py', 'FactorySetupPanel', '_review')
    review(panel)
    assert w.layout_locked and not w.generation_eligibility()[0]
    controller.start_validation.assert_called_once()
    from app.factory.mounting import MountSpec
    with pytest.raises(ValueError, match='Unlock'):
        w.mount_models([m.model_id], MountSpec())
    result = w.propose_unit_change(m.model_id, m.geometry, resolve_import_unit(m.unit_resolution.detection, 'mm'))
    w.commit_unit_change(m.model_id, result, revision=w.revision)
    assert w.layout_locked and w.units_verified()
    review(panel)
    assert controller.start_validation.call_count==2


def test_factory_callback_same_assumed_unit_confirms_locked_selection():
    w = cell(positions=((0., 0.),))
    m = w.active
    m.unit_resolution = resolve_import_unit(UnitDetection(None, 'UNKNOWN', 'Missing', None))
    w.configure_layout(w.layout_config, True)
    status = Mock()
    c = NS(workspace=w, busy=False, window=NS(statusBar=lambda:status), refresh=Mock(), start_import=Mock())
    callback = method('app/factory/controller.py', 'FactoryController', 'change_source_unit', __name__='app.factory.controller', __package__='app.factory')
    original = m.geometry
    callback(c, 'mm')
    assert w.units_verified() and w.layout_locked and m.geometry is original
    c.start_import.assert_not_called()
    callback(c, 'cm')
    c.start_import.assert_not_called()
    assert 'Unlock positions' in status.showMessage.call_args.args[0]


def _native_unit_callbacks_and_geometry_commit_child():
    # Called in a separate native subprocess, never during headless collection.
    import gc

    from PySide6.QtCore import QCoreApplication, QEvent
    from PySide6.QtWidgets import QApplication, QVBoxLayout, QWidget
    from shiboken6 import delete, isValid

    import app.main_window as main
    from app.factory.controller import FactoryController
    from app.factory.importer import ImportWorker
    from app.factory.unit_controls import SourceUnitControl
    from app.mesh.preprocessor import preprocess
    from app.mesh.regions import classify_regions
    from app.ui.ribbon import SmartRibbon

    app = QApplication([])
    app.setQuitOnLastWindowClosed(False)
    host = QWidget()
    layout = QVBoxLayout(host)
    ribbon = SmartRibbon(host)
    control = SourceUnitControl(host)
    layout.addWidget(ribbon)
    layout.addWidget(control)
    evidence = UnitDetection('mm', 'ESTIMATED', 'Size only', 1.)
    auto = resolve_import_unit(evidence)
    w = cell(positions=((0., 0.),), fixed=False)
    m = w.active
    m.unit_resolution = auto
    status = Mock()
    errors = []
    deps = lambda: (None, Mock(side_effect=AssertionError('No file reload allowed')), preprocess, classify_regions)
    c = NS(workspace=w, busy=False, window=NS(statusBar=lambda:status), closing=False,
           errors=errors, worker=None)
    c.refresh = lambda:control.present(m.unit_resolution, m.geometry, True, m.source_unit)
    c._failed = lambda path, message:errors.append(message)
    c.scene = NS(replace_workpiece_geometries=lambda candidates, commit:commit())

    def start_factory(requests):
        worker = ImportWorker(requests, deps, repair=False)
        c.worker = worker
        c._unit_replacement_results={}
        c._unit_batch_selection=set(w.selected_ids)
        worker.loaded.connect(lambda req, geo:FactoryController._loaded(c, req, geo))
        worker.failed.connect(c._failed)
        worker.run()
        FactoryController._commit_unit_replacements(c,worker)
        c.refresh()
        worker.loaded.disconnect()
        worker.failed.disconnect()
        c.worker = None
        worker.deleteLater()

    c.start_import = start_factory
    control.requested.connect(lambda unit:FactoryController.change_source_unit(c, unit))
    c.refresh()
    original = m.geometry.trimesh_mesh.extents.copy()
    old_dependencies = main._mesh_dependencies
    try:
        w.configure_layout(w.layout_config, True)
        control.combo.activated.emit(control.combo.findData('mm'))
        assert w.layout_locked and w.units_verified()
        w.configure_layout(w.layout_config, False)
        control.combo.activated.emit(control.combo.findData('cm'))
        assert not errors, errors
        assert m.source_unit == 'cm' and control.combo.currentData() == 'cm'
        np.testing.assert_allclose(m.geometry.trimesh_mesh.extents, original * 10)
        control.combo.activated.emit(control.combo.findData('mm'))
        assert not errors, errors
        np.testing.assert_allclose(m.geometry.trimesh_mesh.extents, original)
        # Real multi-selection ribbon activation and one geometry batch.
        other=w.make_instances('part.stl',m.geometry,1,source_unit='mm')[0]
        other.transform[:3,3]=[600.,0.,m.transform[2,3]]
        other.unit_resolution=m.unit_resolution
        w.add(other);w.arrange_preview();w.select([m.model_id,other.model_id])
        c.refresh=lambda:control.present_selection(w.ordered_models(),True)
        c.refresh()
        assert control.combo.isEnabled()
        control.combo.activated.emit(control.combo.findData('cm'))
        assert not errors,errors
        assert m.source_unit==other.source_unit=='cm'
        assert m.geometry is other.geometry
        np.testing.assert_allclose(m.geometry.trimesh_mesh.extents,original*10.)

        class Model:
            @property
            def data(self): return self._data
            @property
            def is_loaded(self): return self._data is not None

        main._mesh_dependencies = lambda:(Model, deps()[1], preprocess, classify_regions)
        standard = Model()
        standard._data = preprocess(trimesh.creation.box(extents=[10., 20., 30.]), 'part.stl', 2)
        standard.data.source_unit = 'mm'
        standard.data.unit_resolution = auto
        standard.data.unit_evidence = evidence
        s = NS(_model=standard, _ribbon=ribbon, _factory_active=False, _closing=False,
               _worker=None, _load_worker=None, _clear_paths=Mock(), _current_routes=[],
               _viewer=None, statusBar=lambda:status)
        s._present_standard_source_unit = lambda:main.MainWindow._present_standard_source_unit(s)

        def start_standard(worker):
            worker.error.connect(errors.append)
            worker.finished.connect(lambda model:main.MainWindow._on_load_ready(s, model))
            worker.run()
            worker.error.disconnect()
            worker.finished.disconnect()
            worker.deleteLater()
            s._present_standard_source_unit()

        s._start_load_worker = start_standard
        ribbon.source_units.requested.connect(lambda unit:main.MainWindow._change_standard_source_unit(s, unit))
        ribbon.set_model_loaded(True)
        s._present_standard_source_unit()
        pitch, standoff = ribbon.get_spray_width_mm(), ribbon.get_standoff_mm()
        ribbon.source_units.combo.activated.emit(ribbon.source_units.combo.findData('in'))
        assert not errors, errors
        assert s._model.data.source_unit == 'in'
        np.testing.assert_allclose(s._model.data.bbox_extents, np.array([10., 20., 30.]) * 25.4)
        assert ribbon.get_spray_width_mm() == pitch and ribbon.get_standoff_mm() == standoff
        assert ribbon.source_units.combo.currentData() == 'in'
        s._clear_paths.assert_called()
        assert app.activeModalWidget() is None
        step = resolve_import_unit(UnitDetection('in', 'DETECTED', 'CAD kernel', 25.4, True))
        ribbon.source_units.present(step, s._model.data)
        assert not ribbon.source_units.combo.isEnabled()
    finally:
        main._mesh_dependencies = old_dependencies
        control.requested.disconnect()
        ribbon.source_units.requested.disconnect()
        host.close()
        if isValid(host): delete(host)
        gc.collect()
        QCoreApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete)
        app.processEvents()
        QCoreApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete)
        if isValid(app): delete(app)
        gc.collect()


def test_native_unit_callbacks_and_geometry_commit():
    env = os.environ.copy()
    env['QT_QPA_PLATFORM'] = 'offscreen'
    result = subprocess.run([sys.executable, '-X', 'faulthandler', '-u', '-c',
        'from tests.test_factory_c262 import _native_unit_callbacks_and_geometry_commit_child; '
        '_native_unit_callbacks_and_geometry_commit_child()'], cwd=ROOT, env=env,
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors='replace', timeout=60)
    assert result.returncode == 0, result.stdout


def test_standard_same_scale_confirms_without_geometry_reload():
    evidence = UnitDetection('mm', 'ESTIMATED', 'Size only', 1.)
    data = NS(source_unit='mm', unit_resolution=resolve_import_unit(evidence),
              trimesh_mesh=trimesh.creation.box(extents=[100., 200., 300.]))
    status = Mock()
    s = NS(_factory_active=False, _closing=False, _model=NS(data=data),
           _worker=None, _load_worker=None, _present_standard_source_unit=Mock(),
           statusBar=lambda:status, _clear_paths=Mock(), _start_load_worker=Mock())
    from app import standard_state
    cb = method('app/main_window.py', 'MainWindow', '_change_standard_source_unit', standard_state=standard_state)
    mesh = data.trimesh_mesh
    cb(s, 'mm')
    assert data.unit_resolution.verified and data.trimesh_mesh is mesh
    s._start_load_worker.assert_not_called()
    cb(s, 'AUTO')
    assert not data.unit_resolution.verified and data.trimesh_mesh is mesh
    s._clear_paths.assert_not_called()
    s._start_load_worker.assert_not_called()


def test_large_source_scale_rebases_automatic_custom_lattice():
    from app.factory.units import rescale_normalized_mesh
    w = cell(positions=((0., 0.),), fixed=False)
    m = w.active
    original = m.geometry.trimesh_mesh.extents.copy()
    d = UnitDetection('mm', 'DETECTED', 'Explicit', 1.)
    new = geometry(rescale_normalized_mesh(m.geometry.trimesh_mesh, 'mm', 'm'))
    revision = w.revision
    proposal = w.propose_unit_change(m.model_id, new, resolve_import_unit(d, 'm'), revision=revision)
    w.commit_unit_change(m.model_id, proposal, revision=revision)
    assert w.layout_config.manual and w.layout_config.manual_grid is not None
    np.testing.assert_allclose(m.geometry.trimesh_mesh.extents, original * 1000)
    assert not layout_problems(w.ordered_models(), w.layout_config)


def _native_setup_custom_palette_child():
    import gc

    from PySide6.QtCore import QCoreApplication, QEvent
    from PySide6.QtGui import QColor, QPalette
    from PySide6.QtWidgets import QApplication, QVBoxLayout, QWidget
    from shiboken6 import delete, isValid

    from app.factory.c21_sidebars import _Pane
    from app.factory.controller import FACTORY_STYLE
    from app.factory.layout_ui import FactorySetupPanel
    app = QApplication([])
    app.setQuitOnLastWindowClosed(False)
    dark = app.palette()
    dark.setColor(QPalette.ColorRole.Window, QColor('#202020'))
    dark.setColor(QPalette.ColorRole.Base, QColor('#202020'))
    app.setPalette(dark)
    host = QWidget()
    layout = QVBoxLayout(host)
    w = cell(positions=((-600., 0.), (600., 0.), (0., 600.)))
    w.configure_layout(replace(w.layout_config, manual=False, columns=0))
    c = NS(workspace=w, busy=False, mount_worker=None, validation_worker=None,
           cancel_setup_operation=lambda:None, show_validation_report=lambda:None,
           apply_arrangement=w.configure_layout, start_validation=lambda:None)
    panel = FactorySetupPanel(c, FACTORY_STYLE)
    pane = _Pane(panel, 'right', lambda _:None)
    pane.expanded(True)
    layout.addWidget(pane)
    host.resize(440, 450)
    host.show()
    app.processEvents()
    try:
        assert [panel.arrangement.itemText(i) for i in range(panel.arrangement.count())] == ['Automatic', 'Custom']
        panel.arrangement.setCurrentIndex(1)
        panel.columns.setValue(2)
        assert not hasattr(panel,"arrange_apply")
        panel.sync()
        assert w.layout_config.manual and w.layout_config.columns == 2
        assert w.layout_plan.columns == 2
        for widget in (panel, panel.tabs, panel.tabs.tabBar(), pane, pane.scroll.viewport(), panel.tabs.widget(0).viewport()):
            assert widget.palette().color(QPalette.ColorRole.Window).lightness() >= 200
        # Review and locking remain accessible with estimated source units.
        w.active.unit_resolution = resolve_import_unit(UnitDetection(None, 'UNKNOWN', 'Missing', None))
        panel.sync()
        assert not hasattr(panel,'unit_warning') and panel.review_button.text() == 'Lock & Validate'
        panel.tabs.setCurrentIndex(2)
        panel.review_button.click()
        assert w.layout_locked and not w.generation_eligibility()[0]
    finally:
        host.close()
        if isValid(host): delete(host)
        gc.collect()
        QCoreApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete)
        app.processEvents()
        QCoreApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete)
        if isValid(app): delete(app)
        gc.collect()


def test_native_setup_custom_palette():
    env = os.environ.copy()
    env['QT_QPA_PLATFORM'] = 'offscreen'
    env['QT_SCALE_FACTOR'] = '1.5'
    result = subprocess.run([sys.executable, '-X', 'faulthandler', '-u', '-c',
        'from tests.test_factory_c262 import _native_setup_custom_palette_child; '
        '_native_setup_custom_palette_child()'], cwd=ROOT, env=env,
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors='replace', timeout=45)
    assert result.returncode == 0, result.stdout
