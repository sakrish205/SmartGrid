"""View Settings dialog — colour pickers for all viewer elements."""
from __future__ import annotations

from PySide6.QtCore import Qt, Signal
from PySide6.QtGui import QColor
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDialog,
    QDialogButtonBox,
    QDoubleSpinBox,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QToolButton,
    QVBoxLayout,
    QWidget,
)

# All settings in one dict — colour keys are hex strings, numeric keys are
# stored as float-formatted strings so the dict stays homogeneous.
DEFAULTS: dict[str, str] = {
    # mesh display mode: 'solid' | 'edges' | 'wireframe'
    'mesh_display':   'solid',
    # colours
    'background':     '#e8e8e8',
    'mesh':           '#78909c',
    'bbox_wire':      '#0078D4',
    'pass_forward':   '#2196F3',
    'pass_reverse':   '#FF5722',
    'connector':      '#FF69B4',
    'travel_marker':  '#F97316',
    'orientation_marker': '#3B82F6',
    'waypoint':       '#FFD700',
    'grid':           '#546e7a',
    'face_highlight': '#FFD700',
    'face_highlight_negative': '#E53935',
    # line widths
    'arrow_line_width': '4.0',
    'pass_line_width':  '5.0',
    'waypoint_size':    '8.0',
    'show_waypoint_markers': 'true',
}

_COLOR_LABELS: dict[str, str] = {
    'background':     'Background',
    'mesh':           'Mesh surface',
    'bbox_wire':      'Bounding box',
    'pass_forward':   'Pass — forward',
    'pass_reverse':   'Pass — reverse',
    'connector':      'Connector',
    'travel_marker':  'Travel-direction arrow',
    'orientation_marker': 'Tool orientation marker',
    'waypoint':       'Waypoints',
    'grid':           'Grid lines',
    'face_highlight': 'Face highlight',
    'face_highlight_negative': 'Face highlight (excluded)',
}


class ViewSettingsDialog(QDialog):
    """Modal dialog; call exec() and read .colors on accept."""

    colors_changed = Signal(dict)   # emitted live as user picks colours

    def __init__(self, current: dict[str, str], parent=None) -> None:
        super().__init__(parent)
        self.setWindowTitle("View Settings")
        self.setStyleSheet("""
            QDialog, QWidget#viewSettingsContent, QWidget#viewSettingsBody {
                background-color: #ffffff; color: #263238;
            }
            QScrollArea#viewSettingsScroll { background: #ffffff; border: none; }
            QFrame#viewSettingsPanel { background: #ffffff; border: 1px solid #d0d5da; }
            QLabel { background: transparent; color: #263238; }
            QDoubleSpinBox, QComboBox { background: #ffffff; color: #263238;
                border: 1px solid #bfc5ca; min-height: 24px; }
            QComboBox QAbstractItemView { background: #ffffff; color: #263238;
                selection-background-color: #0078d4; selection-color: white; }
        """)
        self.setMinimumWidth(380)
        self.setWindowFlag(Qt.WindowType.WindowMaximizeButtonHint, True)
        # Compact initial size; the user may resize or maximize as needed.
        screen = parent.screen() if parent is not None else self.screen()
        available = screen.availableGeometry().height() if screen is not None else 800
        self.resize(440, min(540, max(1, available - 64)))
        self._colors: dict[str, str] = {k: current.get(k, v) for k,v in DEFAULTS.items()}
        if self._colors['mesh_display'] not in ('solid', 'edges', 'wireframe'):
            self._colors['mesh_display'] = DEFAULTS['mesh_display']
        self._original = dict(self._colors)
        self._btns:   dict[str, QPushButton] = {}
        self._build_ui()

    # ------------------------------------------------------------------

    def _build_ui(self) -> None:
        outer = QVBoxLayout(self)
        outer.setSpacing(8)
        outer.setContentsMargins(12, 12, 12, 12)
        scroll = QScrollArea()
        scroll.setObjectName("viewSettingsScroll")
        scroll.viewport().setStyleSheet("background-color: #ffffff;")
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        content = QWidget()
        content.setObjectName("viewSettingsContent")
        content.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        stack = QVBoxLayout(content)
        stack.setContentsMargins(0, 0, 4, 0)
        stack.setSpacing(6)
        self._spins: dict[str, QDoubleSpinBox] = {}
        self._sections = {}
        self._checks = {}
        categories = [
            ('Model & Environment', ('background', 'mesh', 'bbox_wire', 'grid')),
            ('Path & Connectors', ('pass_forward', 'pass_reverse', 'connector', 'pass_line_width')),
            ('Direction & Orientation', ('travel_marker', 'orientation_marker', 'arrow_line_width')),
            ('Waypoints', ('waypoint', 'waypoint_size', 'show_waypoint_markers')),
            ('Face Selection', ('face_highlight', 'face_highlight_negative')),
            ('Mesh Display', ('mesh_display',)),
        ]
        numeric_labels = {'arrow_line_width': 'Arrow thickness',
                          'pass_line_width': 'Pass thickness',
                          'waypoint_size': 'Waypoint size'}
        for title, keys in categories:
            panel = QFrame()
            panel.setObjectName("viewSettingsPanel")
            panel.setFrameShape(QFrame.Shape.StyledPanel)
            layout = QVBoxLayout(panel)
            layout.setContentsMargins(0, 0, 0, 0)
            layout.setSpacing(0)
            header = QToolButton()
            header.setText(title.replace("&", "&&"))
            header.setCheckable(True)
            header.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
            header.setStyleSheet('QToolButton { text-align:left; padding:7px; font-weight:600; background:#eef0f2; color:#263238; border:0; }')
            header.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
            body = QWidget()
            body.setObjectName("viewSettingsBody")
            body.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
            grid = QGridLayout(body)
            grid.setContentsMargins(10, 8, 10, 8)
            grid.setHorizontalSpacing(10)
            grid.setVerticalSpacing(6)
            grid.setColumnStretch(0, 1)
            for row, key in enumerate(keys):
                if key in _COLOR_LABELS:
                    label = _COLOR_LABELS[key]
                    widget = self._make_swatch(key)
                    self._btns[key] = widget
                elif key in numeric_labels:
                    label = numeric_labels[key]
                    widget = QDoubleSpinBox()
                    widget.setRange(1.0, 12.0)
                    widget.setSingleStep(0.5)
                    widget.setDecimals(1)
                    widget.setValue(float(self._colors[key]))
                    widget.valueChanged.connect(lambda v, k=key: self._on_spin(k, v))
                    self._spins[key] = widget
                elif key == 'show_waypoint_markers':
                    label = 'Show waypoint markers'
                    widget = QCheckBox()
                    widget.setChecked(self._colors[key] == 'true')
                    widget.toggled.connect(self._on_waypoint_markers_changed)
                    self._checks[key] = widget
                else:
                    label = 'Style'
                    widget = self._disp_combo = QComboBox()
                    widget.addItems(['Solid', 'Solid + Edges', 'Wireframe'])
                    widget.setCurrentIndex({'solid': 0, 'edges': 1, 'wireframe': 2}.get(self._colors.get('mesh_display', 'solid'), 0))
                    widget.currentIndexChanged.connect(self._on_disp_changed)
                if key == "mesh_display":
                    widget.setMinimumWidth(160)
                    widget.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToContents)
                else:
                    widget.setFixedWidth(108)
                lbl = QLabel(label)
                lbl.setBuddy(widget)
                grid.addWidget(lbl, row, 0)
                grid.addWidget(widget, row, 1)
            def toggle(checked, h=header, b=body):
                h.setArrowType(Qt.ArrowType.DownArrow if checked else Qt.ArrowType.RightArrow)
                b.setVisible(checked)
            header.toggled.connect(toggle)
            opened = title in ('Model & Environment', 'Mesh Display')
            layout.addWidget(header)
            layout.addWidget(body)
            header.setChecked(opened)
            toggle(opened)
            stack.addWidget(panel)
            self._sections[title] = (header, body)
        stack.addStretch(1)
        scroll.setWidget(content)
        outer.addWidget(scroll, 1)

        # Reset to defaults
        reset_btn = QPushButton("Reset to defaults")
        reset_btn.clicked.connect(self._reset_defaults)
        outer.addWidget(reset_btn)

        sep = QFrame()
        sep.setFrameShape(QFrame.Shape.HLine)
        outer.addWidget(sep)

        bb = QDialogButtonBox(
            QDialogButtonBox.StandardButton.Ok |
            QDialogButtonBox.StandardButton.Cancel
        )
        bb.accepted.connect(self.accept)
        bb.rejected.connect(self.reject)
        outer.addWidget(bb)

    # ------------------------------------------------------------------

    def _make_swatch(self, key: str) -> QPushButton:
        btn = QPushButton()
        btn.setFixedSize(108, 26)
        btn.setFlat(False)
        self._apply_swatch_style(btn, self._colors[key])
        btn.clicked.connect(lambda _, k=key: self._pick(k))
        return btn

    def _apply_swatch_style(self, btn: QPushButton, hex_color: str) -> None:
        qc  = QColor(hex_color)
        lum = 0.299 * qc.red() + 0.587 * qc.green() + 0.114 * qc.blue()
        text = '#000000' if lum > 140 else '#ffffff'
        btn.setStyleSheet(
            f"QPushButton {{ background:{hex_color}; color:{text};"
            f" border:1px solid #909090; border-radius:0px; font-size:11px; }}"
            f"QPushButton:hover {{ border:2px solid #0078D4; }}"
        )
        btn.setText(hex_color.upper())

    def _pick(self, key: str) -> None:
        from PySide6.QtWidgets import QColorDialog
        dlg = QColorDialog(QColor(self._colors[key]), self)
        dlg.setOption(QColorDialog.ColorDialogOption.ShowAlphaChannel, False)
        if dlg.exec() == QColorDialog.DialogCode.Accepted:
            hex_color = dlg.currentColor().name()
            self._colors[key] = hex_color
            self._apply_swatch_style(self._btns[key], hex_color)
            self.colors_changed.emit(dict(self._colors))

    def _on_spin(self, key: str, value: float) -> None:
        self._colors[key] = str(value)
        self.colors_changed.emit(dict(self._colors))

    def _on_disp_changed(self, idx: int) -> None:
        modes = ['solid', 'edges', 'wireframe']
        if not 0 <= idx < len(modes):
            return
        self._colors['mesh_display'] = modes[idx]
        self.colors_changed.emit(dict(self._colors))

    def _on_waypoint_markers_changed(self, checked: bool) -> None:
        self._colors['show_waypoint_markers'] = 'true' if checked else 'false'
        self.colors_changed.emit(dict(self._colors))

    def _reset_defaults(self) -> None:
        self._colors = dict(DEFAULTS)
        for key, check in self._checks.items():
            check.blockSignals(True)
            check.setChecked(self._colors[key] == 'true')
            check.blockSignals(False)
        for key, btn in self._btns.items():
            self._apply_swatch_style(btn, self._colors[key])
        for key, spin in self._spins.items():
            spin.blockSignals(True)
            spin.setValue(float(self._colors[key]))
            spin.blockSignals(False)
        _mode_to_idx = {'solid': 0, 'edges': 1, 'wireframe': 2}
        self._disp_combo.blockSignals(True)
        self._disp_combo.setCurrentIndex(
            _mode_to_idx.get(self._colors.get('mesh_display', 'solid'), 0))
        self._disp_combo.blockSignals(False)
        self.colors_changed.emit(dict(self._colors))

    def reject(self) -> None:
        # Cancel, Escape and the title-bar close must restore the live preview.
        self._colors = dict(self._original)
        self.colors_changed.emit(dict(self._colors))
        super().reject()

    # ------------------------------------------------------------------

    @property
    def colors(self) -> dict[str, str]:
        return dict(self._colors)
