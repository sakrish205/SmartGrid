"""Qt tests; run in the application's existing PySide6/PyVista environment."""
import os

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
import pytest
from PySide6.QtWidgets import (
    QApplication,
    QDialogButtonBox,
    QDoubleSpinBox,
    QListWidget,
    QSpinBox,
)

from app.robot import robot_profile as rp
from app.robot.robot_manager_dialog import RobotSettingsDialog
from app.ui.view_settings_dialog import DEFAULTS, ViewSettingsDialog


@pytest.fixture(scope='module')
def qapp():
    return QApplication.instance() or QApplication([])


def test_robot_dialog_has_seven_fields_and_save_cancel(qapp, tmp_path, monkeypatch):
    monkeypatch.setattr(rp, 'PROFILES_PATH', tmp_path/'robots.json')
    dialog = RobotSettingsDialog()
    assert set(dialog._fields) == {'tcp_spray_speed_mmps', 'approach_speed_mmps',
        'max_orientation_change_deg','standoff_optimal_mm','standoff_min_mm',
        'standoff_max_mm','nozzle_radius_mm'}
    assert len(dialog.findChildren(QDoubleSpinBox)) == 7
    assert not dialog.findChildren(QListWidget)
    buttons = dialog.findChild(QDialogButtonBox)
    assert buttons.standardButtons() == (QDialogButtonBox.StandardButton.Save |
                                         QDialogButtonBox.StandardButton.Cancel)
    dialog._fields['approach_speed_mmps'].setValue(777.)
    dialog.reject()
    assert not rp.PROFILES_PATH.exists()
    dialog = RobotSettingsDialog()
    dialog._fields['approach_speed_mmps'].setValue(888.)
    dialog._save()
    assert rp.get_active_profile().approach_speed_mmps == 888.
    reopened = RobotSettingsDialog()
    assert reopened._fields['approach_speed_mmps'].value() == 888.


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
    assert set(dlg._btns) | set(dlg._spins) | set(dlg._checks) | {'mesh_display'} == set(DEFAULTS)
    for header, body in dlg._sections.values():
        header.setChecked(True)
        assert not body.isHidden()
        header.setChecked(False)
        assert body.isHidden()
    assert dlg.colors == DEFAULTS
    dlg._reset_defaults()
    assert dlg.colors == DEFAULTS



def test_standoff_remains_and_no_fixed_waypoint_controls(qapp):
    from PySide6.QtWidgets import QGridLayout

    from app.ui.ribbon import SmartRibbon
    ribbon=SmartRibbon()
    grid=ribbon._waypoints_group.findChild(QGridLayout)
    assert grid.itemAtPosition(0,1).widget() is ribbon._standoff_spin
    assert grid.itemAtPosition(0,2).widget() is ribbon._standoff_custom_check
    assert not hasattr(ribbon,'_wpt_interval_spin')
    assert not hasattr(ribbon,'_custom_check')
    ribbon.set_model_loaded(True)
    ribbon.set_standoff_from_profile(None)
    assert ribbon._standoff_spin.isEnabled()


def test_marker_visibility_legacy_migration_live_reset_cancel(qapp):
    dlg=ViewSettingsDialog({**DEFAULTS,'show_custom_waypoint_controls':'true'})
    assert 'show_custom_waypoint_controls' not in dlg.colors
    changes=[]
    dlg.colors_changed.connect(changes.append)
    check=dlg._checks['show_waypoint_markers']
    assert check.isChecked()
    check.setChecked(False)
    assert changes[-1]['show_waypoint_markers']=='false'
    dlg._reset_defaults()
    assert check.isChecked() and dlg.colors==DEFAULTS
    check.setChecked(False)
    dlg.reject()
    assert changes[-1]==DEFAULTS


def test_standard_ribbon_keeps_coverage_without_algorithm_selector(qapp):
    from app.ui.ribbon import SmartRibbon
    ribbon = SmartRibbon()
    assert not hasattr(ribbon, 'original_radio')
    assert not hasattr(ribbon, 'improved_radio')
    assert not hasattr(ribbon, 'comparison_group')
    assert not ribbon.coverage_check.isEnabled()
    ribbon.set_model_loaded(True)
    for radio, enabled in ((ribbon._fg_shadow_radio, True),
                           (ribbon._fg_mesh_radio, True),
                           (ribbon._bbox_radio, False),
                           (ribbon._mesh_flow_radio, True)):
        radio.click()
        assert ribbon.coverage_check.isEnabled() == enabled
    ribbon._fg_mesh_radio.click()
    assert not hasattr(ribbon, 'coverage_group')
    assert not hasattr(ribbon, 'coverage_report_btn')
    assert not hasattr(ribbon, 'coverage_width_btn')
    parent = ribbon.coverage_check.parentWidget()
    assert parent is ribbon._connectors_check.parentWidget()
    from PySide6.QtWidgets import QVBoxLayout
    layouts = parent.findChildren(QVBoxLayout)
    assert any(layout.indexOf(ribbon.coverage_check) == layout.indexOf(ribbon._connectors_check) + 1
               and layout.indexOf(ribbon._connectors_check) >= 0 for layout in layouts)
    ribbon.set_generating(True)
    assert not ribbon.coverage_check.isEnabled()
    ribbon.set_generating(False)
    assert ribbon.coverage_check.isEnabled()
    ribbon.set_model_loaded(False)
    assert not ribbon.coverage_check.isEnabled()


def test_olp_dialog_default_and_custom_speed_units(qapp):
    from app.main_window import _OlpExportDialog
    dialog = _OlpExportDialog({'ABB': None})
    assert dialog._custom_radio.isChecked()
    assert dialog._speed_spin.isEnabled()
    assert dialog._speed_spin.value() == 450.0
    assert dialog._speed_spin.suffix().strip() == 'mm/s'
    assert dialog.values() == ('ABB', 'custom', 27000.0)
    dialog._speed_spin.setValue(475.0)
    assert dialog.values() == ('ABB', 'custom', 28500.0)
    dialog._auto_radio.setChecked(True)
    assert dialog.values() == ('ABB', 'auto', None)
    assert not dialog._speed_spin.isEnabled()
    assert '400–500 mm/s' in dialog._auto_radio.text()
    dialog.reject()


def test_olp_dialog_preserves_saved_speed_choice(qapp):
    from app.main_window import _OlpExportDialog
    dialog = _OlpExportDialog({'ABB': None}, profile_speed_mmpm=25500.0)
    assert dialog._profile_radio.isChecked()
    assert '425 mm/s' in dialog._profile_radio.text()
    assert dialog.values() == ('ABB', 'profile', None)
    assert not dialog._speed_spin.isEnabled()
    dialog._custom_radio.setChecked(True)
    assert dialog._speed_spin.isEnabled()
    assert dialog.values() == ('ABB', 'custom', 25500.0)
    dialog.reject()


def test_stl_export_dialog_defaults_persistence_and_cancel(qapp, tmp_path):
    from PySide6.QtCore import QSettings
    from PySide6.QtWidgets import QComboBox

    from app.ui.stl_export_dialog import StlExportDialog, load_stl_export_options
    settings = QSettings(str(tmp_path / 'stl.ini'), QSettings.Format.IniFormat)
    # Legacy settings must not override the newly requested defaults.
    settings.setValue('stl_export/path_diameter', 2.0)
    settings.setValue('stl_export/waypoint_diameter', 5.0)
    settings.setValue('stl_export/representation', 'waypoints')
    defaults = dict(tube_radius_mm=1.5, waypoint_radius_mm=3.0, representation='both')
    assert load_stl_export_options(settings) == defaults
    dlg = StlExportDialog(settings=settings)
    assert dlg.export_options() == defaults
    assert not dlg.findChildren(QComboBox)
    dlg.path_diameter.setValue(1.2)
    dlg.waypoint_diameter.setValue(4.2)
    dlg.reject()
    assert load_stl_export_options(settings) == defaults
    dlg = StlExportDialog(settings=settings)
    dlg.path_diameter.setValue(1.2)
    dlg.waypoint_diameter.setValue(4.2)
    dlg.accept()
    dlg.save_settings()
    expected = dict(tube_radius_mm=0.6, waypoint_radius_mm=2.1, representation='both')
    assert load_stl_export_options(settings) == expected
    reopened = StlExportDialog(settings=settings)
    assert reopened.export_options() == expected
    reopened.restore_defaults()
    assert reopened.export_options() == defaults
    assert load_stl_export_options(settings) == expected
    reopened.save_settings()
    assert load_stl_export_options(settings) == defaults


def test_stl_export_options_invalid_settings_fallback(qapp, tmp_path):
    from PySide6.QtCore import QSettings

    from app.ui.stl_export_dialog import load_stl_export_options
    settings = QSettings(str(tmp_path / 'stl.ini'), QSettings.Format.IniFormat)
    for invalid in ('bad', 'nan', 'inf', -1, 0, 1001):
        settings.setValue('stl_export/v2/path_diameter', invalid)
        settings.setValue('stl_export/v2/waypoint_diameter', invalid)
        assert load_stl_export_options(settings) == dict(tube_radius_mm=1.5, waypoint_radius_mm=3.0, representation='both')
