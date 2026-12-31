"""Single Robot Settings dialog; legacy profiles are migrated only on Save."""
from __future__ import annotations

from dataclasses import replace

from PySide6.QtWidgets import (
    QDialog,
    QDialogButtonBox,
    QDoubleSpinBox,
    QFormLayout,
    QGroupBox,
    QMessageBox,
    QPushButton,
    QSpinBox,
    QVBoxLayout,
)

from app.robot.robot_profile import (
    RobotProfile,
    get_active_profile,
    save_single_settings,
)

_DIALOG_CSS = (
    'QDialog{background:#ffffff;}'
    'QLabel{color:#252525;background:transparent;}'
    'QListWidget{background:#ffffff;color:#252525;border:1px solid #d2d0ce;'
    '  border-radius:2px;outline:none;}'
    'QListWidget::item{padding:4px 8px;color:#252525;}'
    'QListWidget::item:selected{background:#0078d4;color:#ffffff;}'
    'QListWidget::item:hover{background:#edebe9;}'
    'QPushButton{background:#ffffff;color:#252525;border:1px solid #d2d0ce;'
    '  border-radius:2px;padding:5px 14px;min-width:80px;}'
    'QPushButton:hover{background:#edebe9;border-color:#8a8886;}'
    'QPushButton:pressed{background:#d2d0ce;}'
    'QPushButton:disabled{color:#a19f9d;border-color:#e1dfdd;}'
    'QLineEdit{background:#ffffff;color:#252525;border:1px solid #d2d0ce;'
    '  border-radius:2px;padding:3px 6px;}'
    'QLineEdit:focus{border-color:#0078d4;}'
    'QDoubleSpinBox,QSpinBox{background:#ffffff;color:#252525;border:1px solid #d2d0ce;'
    '  border-radius:2px;padding:2px 4px;}'
    'QFormLayout QLabel{color:#252525;}'
)


class RobotSettingsDialog(QDialog):
    """One configuration; no profile management controls."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle('Robot Settings')
        self.setMinimumWidth(400)
        self.setStyleSheet(_DIALOG_CSS)
        self._original = get_active_profile() or RobotProfile(name='Robot Settings')
        self._fields = {}
        layout = QVBoxLayout(self)
        specs = [
            ('Motion', [
                ('tcp_spray_speed_mmps', 'Spray speed', 0.001, 5000, 'mm/s'),
                ('max_orientation_change_deg', 'Max orientation change', 0.001, 90, '°'),
                ('approach_speed_mmps', 'Approach speed', 0.001, 5000, 'mm/s'),
            ]),
            ('Standoff', [
                ('standoff_optimal_mm', 'Optimal standoff', 0.001, 2000, 'mm'),
                ('standoff_min_mm', 'Minimum standoff', 0.001, 2000, 'mm'),
                ('standoff_max_mm', 'Maximum standoff', 0.001, 2000, 'mm'),
            ]),
            ('Collision', [
                ('nozzle_radius_mm', 'Nozzle radius', 0, 500, 'mm'),
            ]),
        ]
        for section, fields in specs:
            group = QGroupBox(section)
            form = QFormLayout(group)
            for key, label, lo, hi, unit in fields:
                original = getattr(self._original, key)
                w = QDoubleSpinBox()
                w.setDecimals(3)
                w.setRange(lo, max(hi, original))
                w.setValue(original)
                w.setSuffix('  ' + unit)
                if key == 'tcp_spray_speed_mmps':
                    w.setToolTip('Nominal 450 mm/s; typical example 400–500 mm/s. Validate for the actual process.')
                if key == 'approach_speed_mmps':
                    w.setToolTip('Saved only; not exported.')
                form.addRow(label, w)
                self._fields[key] = w
            layout.addWidget(group)
        buttons = QDialogButtonBox(QDialogButtonBox.Save | QDialogButtonBox.Cancel)
        buttons.accepted.connect(self._save)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def _save(self):
        for w in self._fields.values():
            w.interpretText()
        values = {k: w.value() for k, w in self._fields.items()}
        try:
            profile = replace(self._original, name='Robot Settings', **values)
            save_single_settings(profile)
        except (ValueError, OSError) as exc:
            QMessageBox.warning(self, 'Robot settings', str(exc))
            return
        self.accept()
