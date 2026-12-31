"""Persistent STL visualization settings, independent of export and robot settings."""
import math

from PySide6.QtCore import QSettings
from PySide6.QtWidgets import (
    QDialog,
    QDialogButtonBox,
    QDoubleSpinBox,
    QFormLayout,
    QLabel,
    QVBoxLayout,
)

from app.export.mesh_export import (
    DEFAULT_PATH_DIAMETER_MM,
    DEFAULT_WAYPOINT_DIAMETER_MM,
)

# Versioned keys intentionally start the revised defaults at 3/6 mm.
_PREFIX = 'stl_export/v2/'


def _settings_or_default(settings=None):
    return settings if settings is not None else QSettings('SmartGrid', 'SmartGrid')


def _read_diameter(settings, key, default):
    try:
        value = float(settings.value(_PREFIX + key, default))
    except (TypeError, ValueError):
        return default
    return value if math.isfinite(value) and 0.01 <= value <= 1000.0 else default


def load_stl_export_options(settings=None):
    settings = _settings_or_default(settings)
    return dict(tube_radius_mm=_read_diameter(settings, 'path_diameter', DEFAULT_PATH_DIAMETER_MM) / 2.0,
                waypoint_radius_mm=_read_diameter(settings, 'waypoint_diameter', DEFAULT_WAYPOINT_DIAMETER_MM) / 2.0,
                representation='both')


class StlExportDialog(QDialog):
    def __init__(self, parent=None, settings=None):
        super().__init__(parent)
        self._settings = _settings_or_default(settings)
        self.setWindowTitle('STL Export Settings')
        layout = QVBoxLayout(self)
        form = QFormLayout()
        layout.addLayout(form)
        self.path_diameter = self._diameter('path_diameter', DEFAULT_PATH_DIAMETER_MM)
        self.waypoint_diameter = self._diameter('waypoint_diameter', DEFAULT_WAYPOINT_DIAMETER_MM)
        form.addRow('Path diameter (mm)', self.path_diameter)
        form.addRow('Waypoint diameter (mm)', self.waypoint_diameter)
        layout.addWidget(QLabel('Exports path and waypoints only; all connectors and the workpiece are excluded.'))
        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Ok |
                                   QDialogButtonBox.StandardButton.Cancel |
                                   QDialogButtonBox.StandardButton.RestoreDefaults)
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        buttons.button(QDialogButtonBox.StandardButton.RestoreDefaults).clicked.connect(self.restore_defaults)
        layout.addWidget(buttons)

    def _diameter(self, key, default):
        spin = QDoubleSpinBox()
        spin.setDecimals(2)
        spin.setRange(0.01, 1000.0)
        spin.setSingleStep(0.1)
        spin.setValue(_read_diameter(self._settings, key, default))
        return spin

    def restore_defaults(self):
        self.path_diameter.setValue(DEFAULT_PATH_DIAMETER_MM)
        self.waypoint_diameter.setValue(DEFAULT_WAYPOINT_DIAMETER_MM)

    def export_options(self):
        return dict(tube_radius_mm=self.path_diameter.value() / 2.0,
                    waypoint_radius_mm=self.waypoint_diameter.value() / 2.0,
                    representation='both')

    def save_settings(self):
        self._settings.setValue(_PREFIX + 'path_diameter', self.path_diameter.value())
        self._settings.setValue(_PREFIX + 'waypoint_diameter', self.waypoint_diameter.value())
        self._settings.sync()
