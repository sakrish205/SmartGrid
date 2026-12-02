"""Qt tests; run in the application's existing PySide6/PyVista environment."""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
import pytest
from PySide6.QtWidgets import QApplication, QDialogButtonBox, QDoubleSpinBox, QSpinBox, QListWidget
from app.robot import robot_profile as rp
from app.robot.robot_manager_dialog import RobotSettingsDialog
from app.ui.view_settings_dialog import ViewSettingsDialog, DEFAULTS

@pytest.fixture(scope='module')
def qapp():
    return QApplication.instance() or QApplication([])


def test_robot_dialog_has_eight_fields_and_save_cancel(qapp, tmp_path, monkeypatch):
    monkeypatch.setattr(rp, 'PROFILES_PATH', tmp_path/'robots.json')
    dialog = RobotSettingsDialog()
    assert set(dialog._fields) == {'tcp_spray_speed_mmps', 'approach_speed_mmps',
        'max_orientation_change_deg','standoff_optimal_mm','standoff_min_mm',
        'standoff_max_mm','nozzle_radius_mm','default_waypoint_spacing_mm'}
    assert len(dialog.findChildren(QDoubleSpinBox)) == 7
    assert isinstance(dialog._fields['default_waypoint_spacing_mm'], QSpinBox)
    assert not dialog.findChildren(QListWidget)
    buttons = dialog.findChild(QDialogButtonBox)
    assert buttons.standardButtons() == (QDialogButtonBox.StandardButton.Save |
                                         QDialogButtonBox.StandardButton.Cancel)
    dialog._fields['approach_speed_mmps'].setValue(777.)
    dialog.reject()
    assert not rp.PROFILES_PATH.exists()
    dialog = RobotSettingsDialog()
    dialog._fields['approach_speed_mmps'].setValue(888.)
    assert dialog._fields['default_waypoint_spacing_mm'].value() == 50.
    assert dialog._fields['default_waypoint_spacing_mm'].isEnabled()
    assert not dialog._fields['default_waypoint_spacing_mm'].isReadOnly()
    dialog._fields['default_waypoint_spacing_mm'].setValue(40)
    dialog._save()
    assert rp.get_active_profile().approach_speed_mmps == 888.
    reopened = RobotSettingsDialog()
    assert reopened._fields['approach_speed_mmps'].value() == 888.
    assert reopened._fields['default_waypoint_spacing_mm'].value() == 40.


def test_view_settings_adds_marker_defaults_to_old_settings_and_restores_cancel(qapp):
    original = {k:v for k,v in DEFAULTS.items() if k not in {'travel_marker','orientation_marker'}}
    original['pass_forward'] = '#123456'
    original['pass_reverse'] = '#654321'
    original['connector'] = '#112233'
    dlg = ViewSettingsDialog(original)
    assert dlg.colors['travel_marker'] == '#F97316'
    assert dlg.colors['orientation_marker'] == '#3B82F6'
    assert 'travel_marker' in dlg._btns and 'orientation_marker' in dlg._btns
    received = []
    dlg.colors_changed.connect(received.append)
    dlg._colors.update(travel_marker='#ABCDEF', orientation_marker='#FEDCBA')
    dlg.reject()
    assert received[-1] == {**DEFAULTS, **original}
    assert dlg.colors['pass_forward'] == '#123456'
    assert dlg.colors['pass_reverse'] == '#654321'
    assert dlg.colors['connector'] == '#112233'


def test_marker_colours_update_existing_actors_without_recolouring_path(qapp):
    from types import SimpleNamespace
    from app.ui.viewer import MeshViewer
    class Prop:
        def __init__(self, color): self.color=color
        def SetColor(self,*color): self.color=color
    class Actor:
        def __init__(self,color): self.prop=Prop(color)
        def GetProperty(self): return self.prop
    actors = {'pass_0_#123456':Actor((.1,.2,.3)),
              'arr_direction_0_old':Actor((1.,0.,0.)),
              'arr_0_0_0_chev':Actor((0.,1.,0.)),
              'arr_0_0_0_chev_dots':Actor((1.,1.,0.)),
              'conn_0':Actor((1.,.4,.7))}
    plotter = SimpleNamespace(set_background=lambda *_:None,render=lambda:None)
    viewer = SimpleNamespace(_actors=actors, plotter=plotter, _meshflow_colors=False)
    from app.ui.viewer import _hex_to_rgb
    colors={**DEFAULTS, 'travel_marker':'#123456', 'orientation_marker':'#ABCDEF'}
    actors['conn_0'].prop.color=_hex_to_rgb(colors['connector'])
    MeshViewer.apply_colors(viewer, colors)
    assert actors['arr_direction_0_old'].prop.color == _hex_to_rgb('#123456')
    assert actors['arr_0_0_0_chev'].prop.color == _hex_to_rgb('#ABCDEF')
    assert actors['pass_0_#123456'].prop.color == (.1,.2,.3)
    assert actors['arr_0_0_0_chev_dots'].prop.color == (1.,1.,0.)
    assert actors['conn_0'].prop.color == _hex_to_rgb(colors['connector'])


def test_manual_standoff_remains_available_without_saved_settings(qapp):
    from app.ui.ribbon import SmartRibbon
    ribbon = SmartRibbon()
    ribbon.set_standoff_from_profile(None)
    ribbon.set_model_loaded(True)
    assert ribbon._standoff_spin.isEnabled()
    ribbon.set_standoff_mm(25.)
    assert ribbon.get_standoff_mm() == pytest.approx(25.)
    ribbon.set_standoff_from_profile(rp.RobotProfile('Settings', standoff_min_mm=15.,
                                                    standoff_optimal_mm=25., standoff_max_mm=30.))
    assert ribbon.get_standoff_mm() == pytest.approx(25.)
    assert not ribbon._standoff_spin.isEnabled()


def test_view_categories_preserve_all_controls_and_expand(qapp):
    dlg = ViewSettingsDialog(DEFAULTS)
    assert list(dlg._sections) == ['Model & Environment', 'Path & Connectors',
        'Direction & Orientation', 'Waypoints', 'Face Selection', 'Mesh Display']
    assert set(dlg._btns) | set(dlg._spins) | {'mesh_display'} == set(DEFAULTS)
    for header, body in dlg._sections.values():
        header.setChecked(True)
        assert not body.isHidden()
        header.setChecked(False)
        assert body.isHidden()
    assert dlg.colors == DEFAULTS
    dlg._reset_defaults()
    assert dlg.colors == DEFAULTS


def test_waypoints_standoff_are_two_aligned_rows(qapp):
    from PySide6.QtWidgets import QGridLayout
    from app.ui.ribbon import SmartRibbon
    ribbon = SmartRibbon()
    ribbon.set_waypoint_controls_visible(True)
    grid = ribbon._waypoints_group.findChild(QGridLayout)
    assert grid is not None
    assert grid.itemAtPosition(0, 1).widget() is ribbon._wpt_interval_spin
    assert grid.itemAtPosition(1, 1).widget() is ribbon._standoff_spin
    assert grid.itemAtPosition(0, 2).widget() is ribbon._custom_check
    assert grid.itemAtPosition(1, 2).widget() is ribbon._standoff_custom_check
    assert ribbon._wpt_interval_spin.minimumWidth() == ribbon._standoff_spin.minimumWidth()
    assert ribbon._wpt_interval_spin.maximumWidth() == ribbon._standoff_spin.maximumWidth()


def test_saved_waypoint_default_and_custom_override(qapp):
    from app.ui.ribbon import SmartRibbon
    ribbon = SmartRibbon()
    ribbon.set_standoff_from_profile(None)
    assert ribbon.get_waypoint_spacing_mm() == pytest.approx(50.)
    ribbon.set_model_loaded(True)
    ribbon._pitch_spin.setValue(200.)
    assert ribbon.get_waypoint_spacing_mm() == pytest.approx(50.)
    ribbon.set_standoff_from_profile(rp.RobotProfile('Settings', default_waypoint_spacing_mm=40.))
    assert ribbon.get_waypoint_spacing_mm() == pytest.approx(40.)
    ribbon.set_waypoint_controls_visible(True)
    ribbon._custom_check.setChecked(True)
    assert ribbon._wpt_interval_spin.isEnabled() and not ribbon._wpt_interval_spin.isReadOnly()
    ribbon._wpt_interval_spin.setValue(25)
    assert ribbon.get_waypoint_spacing_mm() == pytest.approx(25.)
    ribbon._custom_check.setChecked(False)
    assert ribbon.get_waypoint_spacing_mm() == pytest.approx(40.)


def test_waypoint_editor_restored_after_generation_and_reset(qapp, tmp_path, monkeypatch):
    from app.ui.ribbon import SmartRibbon
    from PySide6.QtWidgets import QPushButton
    from PySide6.QtTest import QTest
    from PySide6.QtCore import Qt
    monkeypatch.setattr(rp, 'PROFILES_PATH', tmp_path/'robots.json')
    ribbon = SmartRibbon()
    ribbon.set_model_loaded(True)
    ribbon.set_waypoint_controls_visible(True)
    ribbon._custom_check.setChecked(True)
    spin = ribbon._wpt_interval_spin
    spin.lineEdit().selectAll()
    QTest.keyClicks(spin.lineEdit(), '65')
    QTest.keyClick(spin.lineEdit(), Qt.Key.Key_Return)
    assert ribbon.get_waypoint_spacing_mm() == pytest.approx(65.)
    ribbon.set_generating(True)
    assert not spin.isEnabled()
    ribbon.set_generating(False)
    assert spin.isEnabled() and not spin.isReadOnly()
    assert ribbon.get_waypoint_spacing_mm() == pytest.approx(65.)
    ribbon._custom_check.setChecked(False)
    assert not spin.isEnabled() and ribbon.get_waypoint_spacing_mm() == 50.
    dlg = RobotSettingsDialog()
    field = dlg._fields['default_waypoint_spacing_mm']
    field.setValue(75)
    next(b for b in dlg.findChildren(QPushButton) if b.text() == 'Reset waypoint spacing to 50 mm').click()
    assert field.value() == 50.


def test_whole_mm_waypoint_input_independent_of_display_units(qapp):
    from app.ui.ribbon import SmartRibbon
    from PySide6.QtTest import QTest
    from PySide6.QtCore import Qt
    ribbon = SmartRibbon()
    ribbon.set_model_loaded(False)
    ribbon.set_waypoint_controls_visible(True)
    ribbon._custom_check.setChecked(True)
    spin = ribbon._wpt_interval_spin
    assert isinstance(spin, QSpinBox) and spin.isEnabled()
    assert not spin.lineEdit().isReadOnly()
    spin.lineEdit().selectAll()
    QTest.keyClicks(spin.lineEdit(), '125')
    QTest.keyClick(spin.lineEdit(), Qt.Key.Key_Return)
    assert ribbon.get_waypoint_spacing_mm() == 125
    for unit in ('cm','m','mm'):
        ribbon.set_unit(unit)
        assert spin.suffix().strip() == 'mm'
        assert ribbon.get_waypoint_spacing_mm() == 125
    ribbon._custom_check.setChecked(False)
    assert ribbon.get_waypoint_spacing_mm() == 50
    assert not spin.isEnabled()


def test_robot_default_actual_keyboard_input(qapp, tmp_path, monkeypatch):
    from PySide6.QtCore import Qt
    from PySide6.QtTest import QTest
    monkeypatch.setattr(rp, 'PROFILES_PATH', tmp_path/'robots.json')
    dialog = RobotSettingsDialog()
    spin = dialog._fields['default_waypoint_spacing_mm']
    assert isinstance(spin, QSpinBox) and not spin.lineEdit().isReadOnly()
    spin.lineEdit().selectAll()
    QTest.keyClicks(spin.lineEdit(), '75')
    QTest.keyClick(spin.lineEdit(), Qt.Key.Key_Tab)
    dialog._save()
    assert rp.get_active_profile().default_waypoint_spacing_mm == 75


def test_waypoint_controls_hidden_by_default_and_override_cleared(qapp):
    from app.ui.ribbon import SmartRibbon
    ribbon = SmartRibbon()
    assert ribbon._wpt_interval_spin.isHidden()
    assert ribbon._custom_check.isHidden()
    assert not ribbon._standoff_spin.isHidden()
    ribbon.set_waypoint_controls_visible(True)
    assert not ribbon._wpt_interval_spin.isHidden()
    ribbon._custom_check.setChecked(True)
    ribbon._wpt_interval_spin.setValue(125)
    assert ribbon.get_waypoint_spacing_mm() == 125
    ribbon.set_waypoint_controls_visible(False)
    assert not ribbon._custom_check.isChecked()
    assert ribbon.get_waypoint_spacing_mm() == 50
    ribbon.set_waypoint_controls_visible(True)
    assert not ribbon._custom_check.isChecked()


def test_view_settings_waypoint_visibility_reset(qapp):
    from app.ui.view_settings_dialog import ViewSettingsDialog
    dlg = ViewSettingsDialog({})
    assert not dlg._waypoint_controls_check.isChecked()
    dlg._waypoint_controls_check.setChecked(True)
    assert dlg.colors['show_custom_waypoint_controls'] == 'true'
    dlg._reset_defaults()
    assert dlg.colors['show_custom_waypoint_controls'] == 'false'
    assert not dlg._waypoint_controls_check.isChecked()
