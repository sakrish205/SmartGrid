"""SmartGrid — single-strip professional Ribbon bar."""
from __future__ import annotations
import os
from typing import Optional

# Mesh Flow (Phase 3) — invisible until a human opts in; see convertmdfiles'
# Mesh Flow implementation plan. Fully testable headlessly regardless of visibility.
MESH_FLOW_UI_ENABLED = os.environ.get('SMARTGRID_MESH_FLOW_UI', '1') == '1'

from PySide6.QtWidgets import (
    QWidget, QHBoxLayout, QVBoxLayout, QGridLayout,
    QLabel, QPushButton, QToolButton, QComboBox, QDoubleSpinBox, QSpinBox,
    QCheckBox, QRadioButton, QButtonGroup, QSizePolicy, QFrame,
)
from PySide6.QtCore import Signal, Qt, QSize, QByteArray
from PySide6.QtGui import QIcon, QPixmap, QPainter, QFont
from PySide6.QtSvg import QSvgRenderer

from app.path.path_model import UNIT_TO_MM, PaintRoute
from app.robot.robot_profile import DEFAULT_WAYPOINT_SPACING_MM, normalize_waypoint_spacing

_UNITS   = ['mm', 'cm', 'm', 'in', 'ft']
_REGIONS = ['TOP', 'BOTTOM', 'FRONT', 'REAR', 'LEFT', 'RIGHT']

RIBBON_H = 104  # total ribbon height in pixels — enough for 3-radio groups

# ---------------------------------------------------------------------------
# Minimal monochrome SVG icons  (20 × 20 viewBox)
# ---------------------------------------------------------------------------
_SVG: dict[str, bytes] = {
    'open': (
        b'<svg viewBox="0 0 20 20" xmlns="http://www.w3.org/2000/svg">'
        b'<path d="M2 6.5h5.8L9.3 8H18v9H2V6.5zm1 1.5v7h14V9.5H8.7L7.2 8H3z"'
        b' fill="#3c3c3c"/>'
        b'<path d="M3 4h5v1.5H3V4z" fill="#3c3c3c"/>'
        b'</svg>'
    ),
    'generate': (
        b'<svg viewBox="0 0 20 20" xmlns="http://www.w3.org/2000/svg">'
        b'<path d="M4 2h12v16H4V2zm1 1.5v13h10v-13H5z" fill="#3c3c3c"/>'
        b'<path d="M7 6.5h6v1H7v-1zm0 3h6v1H7v-1zm0 3h4v1H7v-1z" fill="#3c3c3c"/>'
        b'</svg>'
    ),
    'clear': (
        b'<svg viewBox="0 0 20 20" xmlns="http://www.w3.org/2000/svg">'
        b'<path d="M7 1.5h6v2h5v1.5H2V3.5h5V1.5zm-2 5h10l-1 12H6L5 6.5z'
        b'M8.5 8.5v7h1v-7h-1zm3 0v7h1v-7h-1z" fill="#3c3c3c"/>'
        b'</svg>'
    ),
    'export': (
        b'<svg viewBox="0 0 20 20" xmlns="http://www.w3.org/2000/svg">'
        b'<path d="M10 2v11l-3-3-1 1 4 4 4-4-1-1-3 3V2h-2z" fill="#3c3c3c"/>'
        b'<path d="M3 16h14v1.5H3V16z" fill="#3c3c3c"/>'
        b'</svg>'
    ),
    'settings': (
        b'<svg viewBox="0 0 20 20" xmlns="http://www.w3.org/2000/svg">'
        b'<path d="M8.1 1.5H12l.6 2.3c.5.2 1 .5 1.4.9l2.3-.8 1.9 3.3-1.8 1.5'
        b'c.1.3.1.6.1.8 0 .3 0 .6-.1.9l1.8 1.5-1.9 3.3-2.3-.8c-.4.4-.9.7-1.4.9'
        b'L12 17.5H8.1l-.6-2.3c-.5-.2-1-.5-1.4-.9l-2.3.8-1.9-3.3L3.7 10.3'
        b'C3.6 10 3.5 9.7 3.5 9.4c0-.3 0-.6.1-.9L1.8 7l1.9-3.3 2.3.8'
        b'c.4-.4.9-.7 1.4-.9L8 1.5zm1.9 5.5a2.5 2.5 0 100 5 2.5 2.5 0 000-5z"'
        b' fill="#3c3c3c"/>'
        b'</svg>'
    ),
}


def _make_icon(name: str, size: int = 18) -> QIcon:
    data = _SVG.get(name, _SVG['settings'])
    renderer = QSvgRenderer(QByteArray(data))
    pix = QPixmap(size, size)
    pix.fill(Qt.GlobalColor.transparent)
    p = QPainter(pix)
    renderer.render(p)
    p.end()
    return QIcon(pix)


# ---------------------------------------------------------------------------
# Style constants  — Windows sharp / flat design
# ---------------------------------------------------------------------------
_RIBBON_BG = '#f0f0f0'
_SEP_COLOR  = '#b0b0b0'   # crisper group separators
_GRP_LABEL_CSS = (         # uppercase small-caps group labels
    'color:#555;font-size:9px;font-family:"Segoe UI",Arial;font-weight:700;'
)

_BTN_CSS = (
    'QToolButton{'
    '  background:transparent;border:1px solid transparent;border-radius:0px;'
    '  padding:2px 4px;font-size:11px;font-family:"Segoe UI",Arial;color:#1f1f1f;'
    '}'
    'QToolButton:hover{background:#e5e5e5;border-color:#b0b0b0;}'
    'QToolButton:checked{background:#0078d4;border-color:#005a9e;color:#ffffff;}'
    'QToolButton:checked:hover{background:#106ebe;border-color:#004f87;}'
    'QToolButton:pressed{background:#005a9e;border-color:#004f87;color:#ffffff;}'
    'QToolButton:disabled{color:#a0a0a0;}'
)

_LARGE_BTN_CSS = (
    'QToolButton{'
    '  background:transparent;border:1px solid transparent;border-radius:0px;'
    '  padding:3px;font-size:11px;font-family:"Segoe UI",Arial;color:#1f1f1f;'
    '  min-width:46px;'
    '}'
    'QToolButton:hover{background:#e5e5e5;border-color:#b0b0b0;}'
    'QToolButton:pressed{background:#d0d0d0;border-color:#999;}'
    'QToolButton:disabled{color:#a0a0a0;}'
)

_TOGGLE_CSS = (
    'QPushButton{'
    '  background:#ffffff;border:1px solid #c0c0c0;border-radius:0px;'
    '  padding:2px 3px;font-size:10px;font-family:"Segoe UI",Arial;color:#1f1f1f;'
    '  min-height:20px;min-width:40px;max-width:56px;'
    '}'
    'QPushButton:hover{background:#e5e5e5;border-color:#888;}'
    'QPushButton:checked{background:#0078d4;border-color:#005a9e;color:#ffffff;}'
    'QPushButton:checked:hover{background:#106ebe;border-color:#004f87;color:#ffffff;}'
    'QPushButton:disabled{background:#f4f4f4;color:#aaa;border-color:#d0d0d0;}'
)

_PRIMARY_BTN_CSS = (
    'QToolButton{'
    '  background:#0078d4;border:1px solid #005a9e;border-radius:0px;'
    '  padding:3px;font-size:11px;font-family:"Segoe UI",Arial;color:#fff;'
    '  font-weight:700;min-width:78px;'
    '}'
    'QToolButton:hover{background:#106ebe;border-color:#004f87;}'
    'QToolButton:pressed{background:#005a9e;border-color:#003f72;}'
    'QToolButton:disabled{background:#e4e4e4;border-color:#d0d0d0;color:#aaa;}'
)

_DANGER_BTN_CSS = (
    'QToolButton{'
    '  background:#ffffff;border:1px solid #c50f1f;border-radius:0px;'
    '  padding:3px;font-size:11px;font-family:"Segoe UI",Arial;color:#c50f1f;'
    '  min-width:78px;font-weight:700;'
    '}'
    'QToolButton:hover{background:#fdf3f4;border-color:#960b17;}'
    'QToolButton:pressed{background:#f5c6c6;border-color:#960b17;}'
    'QToolButton:disabled{background:#f4f4f4;border-color:#d0d0d0;color:#aaa;}'
)

_COMBO_CSS = (
    'QComboBox{background:#fff;border:1px solid #c0c0c0;border-radius:0px;'
    '  padding:2px 4px;font-size:11px;font-family:"Segoe UI",Arial;'
    '  color:#1f1f1f;min-height:22px;}'
    'QComboBox:hover{border-color:#888;}'
    'QComboBox:focus{border-color:#0078d4;}'
    'QComboBox::drop-down{border-left:1px solid #c0c0c0;width:16px;'
    '  background:#e8e8e8;border-radius:0px;}'
    'QComboBox QAbstractItemView{background:#fff;color:#1f1f1f;border:1px solid #b0b0b0;'
    '  selection-background-color:#0078d4;selection-color:#fff;outline:none;}'
)

_SPIN_CSS = (
    'QDoubleSpinBox{background:#fff;border:1px solid #c0c0c0;border-radius:0px;'
    '  padding:2px 4px;font-size:11px;font-family:"Segoe UI",Arial;'
    '  color:#1f1f1f;min-height:22px;}'
    'QDoubleSpinBox:disabled{background:#f4f4f4;color:#a0a0a0;border-color:#d8d8d8;}'
    'QDoubleSpinBox:hover{border-color:#888;}'
    'QDoubleSpinBox:focus{border-color:#0078d4;}'
    'QDoubleSpinBox::up-button,QDoubleSpinBox::down-button'
    '{background:#e8e8e8;border-left:1px solid #c0c0c0;width:14px;border-radius:0px;}'
    'QDoubleSpinBox::up-button:hover,QDoubleSpinBox::down-button:hover'
    '{background:#d0d0d0;}'
)

_CHK_CSS = (
    'QCheckBox{font-size:11px;font-family:"Segoe UI",Arial;color:#1f1f1f;spacing:5px;}'
    'QCheckBox::indicator{width:13px;height:13px;border:1px solid #888;'
    '  border-radius:0px;background:#fff;}'
    'QCheckBox::indicator:hover{border-color:#0078d4;}'
    'QCheckBox::indicator:checked{background:#0078d4;border-color:#005a9e;}'
    'QCheckBox::indicator:checked:hover{background:#106ebe;}'
)

_RADIO_CSS = (
    'QRadioButton{font-size:11px;font-family:"Segoe UI",Arial;color:#1f1f1f;spacing:5px;}'
    'QRadioButton::indicator{width:13px;height:13px;border:1px solid #888;'
    '  border-radius:7px;background:#fff;}'
    'QRadioButton::indicator:hover{border-color:#0078d4;}'
    'QRadioButton::indicator:checked{background:#0078d4;border-color:#005a9e;}'
    'QRadioButton:disabled{color:#888;}'
    'QRadioButton::indicator:disabled{background:#eeeeee;border-color:#bbbbbb;}'
    'QRadioButton::indicator:checked:disabled{background:#b0b0b0;border-color:#a0a0a0;}'
)

_STAT_LABEL_CSS = 'font-size:10px;font-family:"Segoe UI",Arial;color:#555;'
_STAT_VALUE_CSS = 'font-size:11px;font-family:"Segoe UI",Arial;color:#1f1f1f;font-weight:700;'


# ---------------------------------------------------------------------------
# Ribbon group widget
# ---------------------------------------------------------------------------

class _Group(QWidget):
    def __init__(self, title: str, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Preferred)

        vl = QVBoxLayout(self)
        vl.setContentsMargins(4, 1, 4, 1)
        vl.setSpacing(0)

        self._content = QWidget()
        self._content.setSizePolicy(
            QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Expanding)
        self._hl = QHBoxLayout(self._content)
        self._hl.setContentsMargins(4, 0, 4, 0)
        self._hl.setSpacing(4)
        self._hl.setAlignment(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)

        sep_line = QFrame()
        sep_line.setFrameShape(QFrame.Shape.HLine)
        sep_line.setFixedHeight(1)
        sep_line.setStyleSheet('color:#d0d0d0;')

        lbl = QLabel(title.upper())
        lbl.setFixedHeight(13)
        lbl.setAlignment(Qt.AlignmentFlag.AlignCenter)
        lbl.setStyleSheet(_GRP_LABEL_CSS)
        lbl.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self._title_lbl = lbl

        vl.addWidget(self._content, 1)
        vl.addWidget(sep_line)
        vl.addWidget(lbl)

    def add(self, w: QWidget) -> None:
        self._hl.addWidget(w)

    def add_layout(self, layout) -> None:
        self._hl.addLayout(layout)

    def add_spacing(self, px: int) -> None:
        self._hl.addSpacing(px)


class _VSep(QFrame):
    """Vertical separator between groups."""
    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setFrameShape(QFrame.Shape.VLine)
        self.setFixedWidth(1)
        self.setStyleSheet(f'color:{_SEP_COLOR};')


# ---------------------------------------------------------------------------
# Button / control factories
# ---------------------------------------------------------------------------

def _large_btn(label: str, icon: QIcon) -> QToolButton:
    """Icon above text, full ribbon height, primary style."""
    b = QToolButton()
    b.setIcon(icon)
    b.setIconSize(QSize(20, 20))
    b.setText(label)
    b.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextUnderIcon)
    b.setStyleSheet(_LARGE_BTN_CSS)
    b.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Expanding)
    return b


def _primary_btn(label: str, icon: QIcon) -> QToolButton:
    b = QToolButton()
    b.setIcon(icon)
    b.setIconSize(QSize(20, 20))
    b.setText(label)
    b.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextUnderIcon)
    b.setStyleSheet(_PRIMARY_BTN_CSS)
    b.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Expanding)
    return b


def _danger_btn(label: str, icon: QIcon) -> QToolButton:
    b = QToolButton()
    b.setIcon(icon)
    b.setIconSize(QSize(20, 20))
    b.setText(label)
    b.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextUnderIcon)
    b.setStyleSheet(_DANGER_BTN_CSS)
    b.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Expanding)
    return b


def _small_btn(label: str, icon: Optional[QIcon] = None) -> QToolButton:
    b = QToolButton()
    if icon:
        b.setIcon(icon)
        b.setIconSize(QSize(16, 16))
        b.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextUnderIcon)
    else:
        b.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextOnly)
    b.setText(label)
    b.setStyleSheet(_BTN_CSS)
    return b


def _toggle_btn(label: str) -> QPushButton:
    b = QPushButton(label)
    b.setCheckable(True)
    b.setStyleSheet(_TOGGLE_CSS)
    return b


def _row_label(text: str) -> QLabel:
    lbl = QLabel(text)
    lbl.setStyleSheet('font-size:10px;font-family:"Segoe UI",Arial;color:#555;')
    return lbl


# ---------------------------------------------------------------------------
# Main Ribbon widget
# ---------------------------------------------------------------------------

class SmartRibbon(QWidget):
    # ── signals ──────────────────────────────────────────────────────────
    open_requested      = Signal()
    grid_changed        = Signal()
    arrows_changed      = Signal()
    connectors_changed  = Signal(bool)
    spacing_changed     = Signal()      # Pt Interval changed (not auto-connected; apply on Generate)
    pitch_changed       = Signal()      # Spray pitch changed (not auto-connected; apply on Generate)
    region_toggled      = Signal(str, bool)
    select_mode_changed = Signal(bool)
    generate_requested  = Signal()
    clear_requested     = Signal()
    sweep_changed       = Signal()
    export_json         = Signal()
    export_csv          = Signal()
    export_olp          = Signal()
    export_mesh         = Signal()
    view_settings_req   = Signal()
    path_mode_changed   = Signal()

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setMinimumHeight(RIBBON_H)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Minimum)
        self.setStyleSheet(
            f'SmartRibbon{{background:{_RIBBON_BG};'
            f'border-top:2px solid #0078d4;'
            f'border-bottom:1px solid {_SEP_COLOR};}}'
        )
        self._current_unit = 'mm'
        self._model_loaded = False
        self._generating = False
        self._waypoint_controls_visible = False
        self._region_btns: dict[str, QPushButton] = {}
        self._build()
        self._connect_internal()
        self.set_waypoint_controls_visible(False)

    # ------------------------------------------------------------------
    def _build(self) -> None:
        hl = QHBoxLayout(self)
        hl.setContentsMargins(4, 0, 4, 0)
        hl.setSpacing(4)

        # Keep alive on self so GC never destroys child widgets referenced elsewhere.
        self._stats_group      = self._build_stats()
        self._waypoints_group  = self._build_waypoints()

        groups = [
            self._build_file(),
            self._build_select(),
            self._build_parameters(),
            self._build_path_mode(),
            self._build_comparison(),
            self._build_sweep(),
            self._build_path(),
            self._build_display(),
            self._waypoints_group,
            # _stats_group: kept alive above; shown as 3-D viewport overlay only
            self._build_export(),
        ]

        for g in groups:
            hl.addWidget(_VSep())
            hl.addWidget(g)

        hl.addWidget(_VSep())
        hl.addStretch(1)

    # ── File ─────────────────────────────────────────────────────────────
    def _build_file(self) -> _Group:
        g = _Group('File')
        self._open_btn = _large_btn('Open', _make_icon('open', 20))
        self._open_btn.setFixedWidth(46)   # ~25% narrower than default large btn
        g.add(self._open_btn)
        return g

    # ── Select ────────────────────────────────────────────────────────────
    def _build_select(self) -> _Group:
        g = _Group('Select')

        vl = QVBoxLayout()
        vl.setContentsMargins(0, 0, 0, 0)
        vl.setSpacing(2)

        # Region toggle buttons
        row1 = QHBoxLayout()
        row1.setSpacing(2)
        row1.setContentsMargins(0, 0, 0, 0)
        for region in _REGIONS:
            btn = _toggle_btn(region)
            self._region_btns[region] = btn
            row1.addWidget(btn)

        # All / None / Select Faces
        row2 = QHBoxLayout()
        row2.setSpacing(4)
        row2.setContentsMargins(0, 0, 0, 0)

        self._all_btn  = _small_btn('All')
        self._none_btn = _small_btn('None')
        self._all_btn.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextOnly)
        self._none_btn.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextOnly)

        self._select_btn = QPushButton('Select Faces')
        self._select_btn.setCheckable(True)
        self._select_btn.setMaximumWidth(110)
        self._select_btn.setStyleSheet(
            'QPushButton{background:#fff;border:1px solid #c0c0c0;border-radius:0px;'
            '  padding:2px 6px;font-size:11px;font-family:"Segoe UI",Arial;color:#1f1f1f;'
            '  min-height:20px;}'
            'QPushButton:hover{background:#e5e5e5;border-color:#888;}'
            'QPushButton:checked{background:#0078d4;border-color:#005a9e;color:#ffffff;}'
            'QPushButton:checked:hover{background:#106ebe;border-color:#004f87;}'
        )

        row2.addWidget(self._all_btn)
        row2.addWidget(self._none_btn)
        row2.addSpacing(4)
        row2.addWidget(self._select_btn)
        row2.addStretch()

        vl.addLayout(row1)
        vl.addLayout(row2)
        g.add_layout(vl)
        g.setMaximumWidth(360)
        return g

    # ── Parameters ────────────────────────────────────────────────────────
    def _build_parameters(self) -> _Group:
        g = _Group('Parameters')

        vl = QVBoxLayout()
        vl.setSpacing(3)
        vl.setContentsMargins(0, 0, 0, 0)

        unit_hl = QHBoxLayout()
        unit_hl.setSpacing(4)
        unit_hl.addWidget(_row_label('Unit'))
        self._unit_combo = QComboBox()
        self._unit_combo.addItems(_UNITS)
        self._unit_combo.setCurrentText('mm')
        self._unit_combo.setFixedWidth(58)
        self._unit_combo.setStyleSheet(_COMBO_CSS)
        unit_hl.addWidget(self._unit_combo)

        pitch_hl = QHBoxLayout()
        pitch_hl.setSpacing(4)
        pitch_hl.addWidget(_row_label('Spray Width'))
        self._pitch_spin = QDoubleSpinBox()
        self._pitch_spin.setRange(0.1, 100_000.0)
        self._pitch_spin.setDecimals(1)
        self._pitch_spin.setSingleStep(5.0)
        self._pitch_spin.setValue(100.0)
        self._pitch_spin.setSuffix('  mm')
        self._pitch_spin.setMinimumWidth(90)
        self._pitch_spin.setMaximumWidth(110)
        self._pitch_spin.setStyleSheet(_SPIN_CSS)
        self._pitch_spin.setToolTip(
            'Centre-to-centre spacing between adjacent spray passes.\n'
            'Typical values: 80–150 mm for automotive surfaces.')
        pitch_hl.addWidget(self._pitch_spin)

        dir_hl = QHBoxLayout()
        dir_hl.setSpacing(8)
        dir_hl.addWidget(_row_label('Direction'))
        self._dir_h_radio = QRadioButton('H')
        self._dir_v_radio = QRadioButton('V')
        self._dir_h_radio.setChecked(True)
        self._dir_grp = QButtonGroup(self)
        self._dir_grp.addButton(self._dir_h_radio, 0)
        self._dir_grp.addButton(self._dir_v_radio, 1)
        for r in (self._dir_h_radio, self._dir_v_radio):
            r.setStyleSheet(_RADIO_CSS)
        dir_hl.addWidget(self._dir_h_radio)
        dir_hl.addWidget(self._dir_v_radio)
        dir_hl.addStretch()

        vl.addLayout(unit_hl)
        vl.addLayout(pitch_hl)
        vl.addLayout(dir_hl)
        g.add_layout(vl)
        return g

    # ── Path Mode ─────────────────────────────────────────────────────────
    def _build_path_mode(self) -> _Group:
        g = _Group('Path Mode')

        target_vl = QVBoxLayout()
        target_vl.setSpacing(2)
        target_vl.setContentsMargins(0, 0, 0, 0)
        self._bbox_radio      = QRadioButton('Boundary Box')
        self._fg_shadow_radio = QRadioButton('Adaptive')
        self._fg_mesh_radio   = QRadioButton('Conform')
        self._mesh_flow_radio = QRadioButton('Mesh Flow')
        self._bbox_radio.setChecked(True)
        self._bbox_radio.setToolTip(
            'Generates parallel passes across the full bounding-box face.\n'
            'Fast — best for flat or near-flat panels.')
        self._fg_shadow_radio.setToolTip(
            'Shadow projection — depth follows outermost surface vertex per band.\n'
            'Fast and accurate for most surfaces.')
        self._fg_mesh_radio.setToolTip(
            'Slices the actual 3D mesh surface.\n'
            'Use for highly curved surfaces with complex contours.')
        self._mesh_flow_radio.setToolTip(
            'Region-local, surface-adaptive raster planner (in development).\n'
            'Several production decisions are still unresolved — see the Mesh Flow spec.')
        for r in (self._bbox_radio, self._fg_shadow_radio, self._fg_mesh_radio, self._mesh_flow_radio):
            r.setStyleSheet(_RADIO_CSS)
        self._target_grp = QButtonGroup(self)
        self._target_grp.addButton(self._bbox_radio,      0)
        self._target_grp.addButton(self._fg_shadow_radio, 1)
        self._target_grp.addButton(self._fg_mesh_radio,   2)
        self._target_grp.addButton(self._mesh_flow_radio, 3)
        target_vl.addWidget(self._bbox_radio)
        target_vl.addWidget(self._fg_shadow_radio)
        target_vl.addWidget(self._fg_mesh_radio)
        target_vl.addWidget(self._mesh_flow_radio)
        self._mesh_flow_radio.setVisible(MESH_FLOW_UI_ENABLED)
        target_w = QWidget()
        target_w.setLayout(target_vl)
        target_w.setMinimumWidth(100)

        self._target_grp.idClicked.connect(lambda _: self._on_target_clicked())
        g.add(target_w)
        return g

    def _build_comparison(self) -> _Group:
        g = _Group('Comparison (temporary)')
        self.comparison_group = g
        self.original_radio = QRadioButton('Original')
        self.improved_radio = QRadioButton('Improved')
        self.comparison_radios = QButtonGroup(self)
        for r in (self.original_radio, self.improved_radio):
            r.setStyleSheet(_RADIO_CSS)
            self.comparison_radios.addButton(r)
        self.improved_radio.setChecked(True)
        row = QHBoxLayout()
        row.addWidget(self.original_radio)
        row.addWidget(self.improved_radio)
        stack = QVBoxLayout()
        stack.setSpacing(2)
        stack.addLayout(row)
        self.coverage_check = QCheckBox('Show Coverage')
        stack.addWidget(self.coverage_check)
        buttons = QHBoxLayout()
        self.coverage_report_btn = QPushButton('Report')
        self.coverage_width_btn = QPushButton('Width…')
        buttons.addWidget(self.coverage_report_btn)
        buttons.addWidget(self.coverage_width_btn)
        stack.addLayout(buttons)
        g.add_layout(stack)
        g.setEnabled(False)
        return g

    def _update_comparison_enabled(self):
        self.comparison_group.setEnabled(self._gen_btn.isEnabled() and self.get_path_target() in ('adaptive', 'conform'))

    def _on_target_clicked(self) -> None:
        self._update_comparison_enabled()
        self.set_direction_enabled(self.get_path_target() != 'mesh_flow')
        self.path_mode_changed.emit()

    # ── Sweep ─────────────────────────────────────────────────────────────
    def _build_sweep(self) -> _Group:
        g = _Group('Sweep')
        g.setMinimumWidth(76)
        vl = QVBoxLayout()
        vl.setSpacing(2)
        vl.setContentsMargins(2, 0, 2, 0)
        self._cw_radio  = QRadioButton('CW')
        self._ccw_radio = QRadioButton('CCW')
        self._cw_radio.setChecked(True)
        self._cw_radio.setToolTip('Clockwise pass order (first pass forward)')
        self._ccw_radio.setToolTip('Counter-clockwise pass order (first pass reversed)')
        for r in (self._cw_radio, self._ccw_radio):
            r.setStyleSheet(_RADIO_CSS)
            r.setMinimumWidth(r.sizeHint().width() + 4)
        self._sweep_grp = QButtonGroup(self)
        self._sweep_grp.addButton(self._cw_radio,  0)
        self._sweep_grp.addButton(self._ccw_radio, 1)
        vl.addWidget(self._cw_radio)
        vl.addWidget(self._ccw_radio)
        g.add_layout(vl)
        return g

    # ── Waypoints ─────────────────────────────────────────────────────────
    def _build_waypoints(self) -> _Group:
        g = _Group('Waypoints & Standoff')
        # Two aligned rows fit the existing ribbon height without extra panels.
        grid = QGridLayout()
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setHorizontalSpacing(7)
        grid.setVerticalSpacing(4)
        grid.setAlignment(Qt.AlignmentFlag.AlignVCenter)

        self._custom_check = QCheckBox('Custom')
        self._custom_check.setStyleSheet(_CHK_CSS)
        self._custom_check.setToolTip('Enable a custom whole-mm waypoint interval')
        waypoint_label = self._waypoint_label = _row_label('Waypoints')
        waypoint_label.setToolTip('Waypoint interval')
        self._wpt_interval_spin = QSpinBox()
        self._wpt_interval_spin.setRange(1, 10_000)
        self._wpt_interval_spin.setSingleStep(5)
        self._wpt_interval_spin.setValue(DEFAULT_WAYPOINT_SPACING_MM)
        self._wpt_interval_spin.setKeyboardTracking(False)
        self._wpt_interval_spin.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self._wpt_interval_spin.setSuffix('  mm')
        self._wpt_interval_spin.setFixedWidth(92)
        self._wpt_interval_spin.setStyleSheet(_SPIN_CSS.replace("QDoubleSpinBox", "QSpinBox"))
        self._wpt_interval_spin.setToolTip(
            'Requested interval in whole mm; independent of display units.\n'
            'Set a suitable robot trajectory spacing (e.g. 50 mm).')
        self._wpt_interval_spin.setEnabled(False)  # enabled only when Custom is checked
        grid.addWidget(waypoint_label, 0, 0)
        grid.addWidget(self._wpt_interval_spin, 0, 1)
        grid.addWidget(self._custom_check, 0, 2)

        # Standoff row
        self._standoff_label = _row_label('Standoff')
        self._standoff_spin  = QDoubleSpinBox()
        self._standoff_spin.setRange(0.0, 500.0)
        self._standoff_spin.setValue(0.0)
        self._standoff_spin.setSingleStep(5.0)
        self._standoff_spin.setDecimals(1)
        self._standoff_spin.setSuffix('  mm')
        self._standoff_spin.setFixedWidth(92)
        self._standoff_spin.setStyleSheet(_SPIN_CSS)
        self._standoff_spin.setToolTip(
            'Distance to lift waypoints above the mesh surface.\n'
            'Default: Robot Settings optimal standoff.\n'
            'Check Custom to override.')
        self._standoff_custom_check = QCheckBox('Custom')
        self._standoff_custom_check.setStyleSheet(_CHK_CSS)
        self._standoff_custom_check.setToolTip(
            'Override the saved Robot Settings standoff with a custom value.')
        self._standoff_custom_check.toggled.connect(self._on_standoff_custom_toggled)
        self._standoff_spin.setEnabled(False)   # locked until Custom or no profile
        grid.addWidget(self._standoff_label, 1, 0)
        grid.addWidget(self._standoff_spin, 1, 1)
        grid.addWidget(self._standoff_custom_check, 1, 2)

        # Respect the actual control size hints, including style padding.
        grid.setColumnMinimumWidth(0, max(waypoint_label.sizeHint().width(), self._standoff_label.sizeHint().width()))
        grid.setColumnMinimumWidth(1, 92)
        for check in (self._custom_check, self._standoff_custom_check):
            check.setMinimumWidth(check.sizeHint().width() + 2)
        grid.setColumnMinimumWidth(2, max(self._custom_check.minimumWidth(), self._standoff_custom_check.minimumWidth()))
        g.add_layout(grid)
        g.setMinimumWidth(grid.minimumSize().width() + 16)
        return g

    # ── Path ─────────────────────────────────────────────────────────────
    def _build_path(self) -> _Group:
        g = _Group('Path')
        self._gen_btn   = _primary_btn('Generate\nPath', _make_icon('generate', 20))
        self._clear_btn = _danger_btn('Clear\nPath',  _make_icon('clear', 20))
        self._gen_btn.setToolTip('Generate spray path for selected regions  [Ctrl+G / F5]')
        self._clear_btn.setToolTip('Remove all generated paths from the viewport')
        g.add(self._gen_btn)
        g.add_spacing(2)
        g.add(self._clear_btn)
        return g

    # ── Display ───────────────────────────────────────────────────────────
    def _build_display(self) -> _Group:
        g = _Group('Display')

        vl = QVBoxLayout()
        vl.setSpacing(3)
        vl.setContentsMargins(0, 0, 0, 0)

        self._grid_check   = QCheckBox('Grid')
        self._arrows_check = QCheckBox('Arrows')
        self._connectors_check = QCheckBox('Show Connectors')
        self._connectors_check.setChecked(True)
        self._connectors_check.setToolTip('Show or hide travel lines only; waypoints, validation and exports are unchanged')
        self._grid_check.setToolTip('Show the spray-pitch reference grid on the selected face plane')
        self._arrows_check.setToolTip('Show travel-direction chevrons along each pass')
        for c in (self._grid_check, self._arrows_check, self._connectors_check):
            c.setStyleSheet(_CHK_CSS)

        vl.addWidget(self._grid_check)
        vl.addWidget(self._arrows_check)
        vl.addWidget(self._connectors_check)
        g.add_layout(vl)
        return g

    # ── Statistics ────────────────────────────────────────────────────────
    def _build_stats(self) -> _Group:
        g = _Group('Statistics')

        grid = QGridLayout()
        grid.setHorizontalSpacing(8)
        grid.setVerticalSpacing(2)
        grid.setContentsMargins(0, 0, 0, 0)

        def _add_stat(row, col_lbl, col_val, label):
            lbl = QLabel(label)
            lbl.setStyleSheet(_STAT_LABEL_CSS)
            lbl.setMinimumWidth(60)
            val = QLabel('—')
            val.setStyleSheet(_STAT_VALUE_CSS)
            val.setMinimumWidth(55)
            grid.addWidget(lbl, row, col_lbl)
            grid.addWidget(val, row, col_val)
            return val

        self._tri_val    = _add_stat(0, 0, 1, 'Triangles')
        self._passes_val = _add_stat(1, 0, 1, 'Passes')
        self._conn_val   = _add_stat(0, 2, 3, 'Connections')
        self._len_val    = _add_stat(1, 2, 3, 'Length')
        self._spacing_val = _add_stat(0, 4, 5, 'Spacing')

        g.add_layout(grid)
        return g

    # ── Export ────────────────────────────────────────────────────────────
    def _build_export(self) -> _Group:
        g = _Group('Export')
        self._exp_json_btn = _small_btn('JSON', _make_icon('export', 16))
        self._exp_csv_btn  = _small_btn('CSV',  _make_icon('export', 16))
        self._exp_olp_btn  = _small_btn('OLP',  _make_icon('export', 16))
        self._exp_mesh_btn = _small_btn('Mesh', _make_icon('export', 16))
        grid = QGridLayout()
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setHorizontalSpacing(4)
        grid.setVerticalSpacing(4)
        grid.setAlignment(Qt.AlignmentFlag.AlignVCenter)
        for i, b in enumerate((self._exp_json_btn, self._exp_csv_btn,
                               self._exp_olp_btn, self._exp_mesh_btn)):
            b.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
            b.setToolTip('Export ' + b.text())
            b.setAccessibleName('Export ' + b.text())
            b.setMinimumSize(66, 28)
            b.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Fixed)
            grid.addWidget(b, i // 2, i % 2)
        grid.setColumnStretch(0, 1)
        grid.setColumnStretch(1, 1)
        g.add_layout(grid)
        return g

    # ------------------------------------------------------------------
    # Internal signal connections
    # ------------------------------------------------------------------

    def _on_standoff_custom_toggled(self, checked: bool) -> None:
        if checked:
            self._standoff_spin.setRange(0.0, 9999.0 / UNIT_TO_MM.get(self._current_unit, 1.0))
            self._standoff_spin.setEnabled(True)
        else:
            self._standoff_spin.setEnabled(False)
            prof = getattr(self, '_active_profile', None)
            factor = UNIT_TO_MM.get(self._current_unit, 1.0)
            if prof is not None:
                self._standoff_spin.setRange(prof.standoff_min_mm / factor,
                                             prof.standoff_max_mm / factor)
                self._standoff_spin.blockSignals(True)
                self._standoff_spin.setValue(prof.standoff_optimal_mm / factor)
                self._standoff_spin.blockSignals(False)
            else:
                self._standoff_spin.setRange(0.0, 500.0 / factor)
                self._standoff_spin.setEnabled(True)

    def _connect_internal(self) -> None:
        self._open_btn.clicked.connect(self.open_requested)
        self._grid_check.toggled.connect(lambda _: self.grid_changed.emit())
        self._arrows_check.toggled.connect(lambda _: self.arrows_changed.emit())
        self._connectors_check.toggled.connect(self.connectors_changed.emit)
        self._custom_check.toggled.connect(self._on_custom_toggled)
        self._wpt_interval_spin.valueChanged.connect(self._on_spacing_changed)

        for region, btn in self._region_btns.items():
            btn.toggled.connect(
                lambda checked, r=region: self.region_toggled.emit(r, checked))

        self._all_btn.clicked.connect(self._select_all_regions)
        self._none_btn.clicked.connect(self._clear_all_regions)
        self._select_btn.toggled.connect(self.select_mode_changed)

        self._unit_combo.currentTextChanged.connect(self._on_unit_changed)
        self._pitch_spin.valueChanged.connect(self._on_pitch_changed)

        # idClicked fires once per user click (not twice like toggled on both radios)
        self._sweep_grp.idClicked.connect(lambda _: self.sweep_changed.emit())

        self._gen_btn.clicked.connect(self.generate_requested)
        self._clear_btn.clicked.connect(self.clear_requested)

        self._exp_json_btn.clicked.connect(self.export_json)
        self._exp_csv_btn.clicked.connect(self.export_csv)
        self._exp_olp_btn.clicked.connect(self.export_olp)
        self._exp_mesh_btn.clicked.connect(self.export_mesh)

    def _on_pitch_changed(self, _value: float) -> None:
        """Spray pitch changed — update grid display and trigger regeneration."""
        self._refresh_default_waypoint_spacing()
        self.grid_changed.emit()
        self.pitch_changed.emit()

    def _on_custom_toggled(self, checked: bool) -> None:
        self._sync_waypoint_editability()
        self._refresh_default_waypoint_spacing()
        self.spacing_changed.emit()

    def _on_spacing_changed(self, _value: float) -> None:
        if self._custom_check.isChecked():
            self.spacing_changed.emit()

    def _select_all_regions(self) -> None:
        for region, btn in self._region_btns.items():
            btn.blockSignals(True)
            btn.setChecked(True)
            btn.blockSignals(False)
        for region in _REGIONS:
            self.region_toggled.emit(region, True)

    def _clear_all_regions(self) -> None:
        for region, btn in self._region_btns.items():
            btn.blockSignals(True)
            btn.setChecked(False)
            btn.blockSignals(False)
        for region in _REGIONS:
            self.region_toggled.emit(region, False)

    def _on_unit_changed(self, new_unit: str) -> None:
        factor_old = UNIT_TO_MM.get(self._current_unit, 1.0)
        factor_new = UNIT_TO_MM.get(new_unit, 1.0)

        ratio = factor_old / factor_new
        self._pitch_spin.blockSignals(True)
        self._pitch_spin.setRange(0.1 / factor_new, 100_000.0 / factor_new)
        self._pitch_spin.setValue(self._pitch_spin.value() * ratio)
        self._pitch_spin.setSuffix(f'  {new_unit}')
        self._pitch_spin.blockSignals(False)

        standoff_val = self._standoff_spin.value() * factor_old / factor_new
        self._standoff_spin.blockSignals(True)
        prof = getattr(self, '_active_profile', None)
        if prof is not None and not self._standoff_custom_check.isChecked():
            self._standoff_spin.setRange(prof.standoff_min_mm / factor_new,
                                         prof.standoff_max_mm / factor_new)
        else:
            self._standoff_spin.setRange(0.0, (9999.0 if self._standoff_custom_check.isChecked() else 500.0) / factor_new)
        self._standoff_spin.setValue(standoff_val)
        self._standoff_spin.setSuffix(f'  {new_unit}')
        self._standoff_spin.blockSignals(False)

        # Waypoint interval is always a whole number of millimetres.
        # Display units must not change the physical interval or its editor range.
        self._current_unit = new_unit
        self._refresh_default_waypoint_spacing()
        self.grid_changed.emit()

    # ------------------------------------------------------------------
    # Public accessors (mirror ParameterPanel API)
    # ------------------------------------------------------------------

    @property
    def current_unit(self) -> str:
        return self._current_unit

    def get_spray_width_mm(self) -> float:
        return self._pitch_spin.value() * UNIT_TO_MM.get(self._current_unit, 1.0)

    def get_v_width_mm(self) -> Optional[float]:
        return None   # vertical direction not exposed

    def get_direction(self) -> str:
        return 'vertical' if self._dir_v_radio.isChecked() else 'horizontal'

    def set_direction(self, direction: str, lock: bool = False) -> None:
        """Set H/V radio without emitting signals; when lock=True, disable the other radio."""
        self._dir_h_radio.blockSignals(True)
        self._dir_v_radio.blockSignals(True)
        if direction == 'vertical':
            self._dir_v_radio.setChecked(True)
            self._dir_h_radio.setEnabled(not lock)
            self._dir_v_radio.setEnabled(True)
        else:
            self._dir_h_radio.setChecked(True)
            self._dir_h_radio.setEnabled(True)
            self._dir_v_radio.setEnabled(not lock)
        self._dir_h_radio.blockSignals(False)
        self._dir_v_radio.blockSignals(False)
        if self.get_path_target() == 'mesh_flow':
            self.set_direction_enabled(False)

    def set_direction_enabled(self, enabled: bool) -> None:
        """Enable or disable both H and V direction radios."""
        enabled = bool(enabled) and self.get_path_target() != 'mesh_flow'
        self._dir_h_radio.setEnabled(enabled)
        self._dir_v_radio.setEnabled(enabled)
        hint = '' if self.get_path_target() != 'mesh_flow' else 'Mesh Flow selects direction automatically.'
        self._dir_h_radio.setToolTip(hint)
        self._dir_v_radio.setToolTip(hint)

    def get_path_target(self) -> str:
        if self._bbox_radio.isChecked():
            return 'bbox'
        if self._fg_mesh_radio.isChecked():
            return 'conform'
        if self._mesh_flow_radio.isChecked():
            return 'mesh_flow'
        return 'adaptive'

    def get_standoff_mm(self) -> float:
        return self._standoff_spin.value() * UNIT_TO_MM.get(self._current_unit, 1.0)

    def set_standoff_mm(self, mm: float) -> None:
        """Set standoff from a robot profile (ignored when Custom is checked)."""
        if self._standoff_custom_check.isChecked():
            return
        factor = UNIT_TO_MM.get(self._current_unit, 1.0)
        self._standoff_spin.blockSignals(True)
        self._standoff_spin.setValue(mm / factor)
        self._standoff_spin.blockSignals(False)

    def set_standoff_from_profile(self, profile) -> None:
        """Apply robot profile standoff range + optimal value; unlock spin when no profile."""
        self._active_profile = profile  # stored for unit-change rescaling
        self._refresh_default_waypoint_spacing()
        factor = UNIT_TO_MM.get(self._current_unit, 1.0)
        if profile is None:
            self._standoff_spin.setRange(0.0, 500.0 / factor)
            self._standoff_spin.setEnabled(True)  # no profile → always editable (bug 1: don't force-check Custom)
            self._standoff_spin.setToolTip(
                'Distance to lift waypoints above the mesh surface.\n'
                'No Robot Settings saved — enter value directly.')
            return
        lo  = profile.standoff_min_mm / factor
        hi  = profile.standoff_max_mm / factor
        opt = profile.standoff_optimal_mm / factor
        if not self._standoff_custom_check.isChecked():
            self._standoff_spin.setRange(lo, hi)
            self._standoff_spin.blockSignals(True)
            self._standoff_spin.setValue(opt)
            self._standoff_spin.blockSignals(False)
            self._standoff_spin.setEnabled(False)
        self._standoff_spin.setToolTip(
            'Saved Robot Settings\n'
            f'Optimal: {profile.standoff_optimal_mm:.0f} mm  '
            f'Range: {profile.standoff_min_mm:.0f}–{profile.standoff_max_mm:.0f} mm\n'
            'Check Custom to override.'
        )

    def is_direction_flipped(self) -> bool:
        return self._ccw_radio.isChecked()

    def is_show_grid(self) -> bool:
        return self._grid_check.isChecked()

    def is_show_arrows(self) -> bool:
        return self._arrows_check.isChecked()

    def is_show_connectors(self) -> bool:
        return self._connectors_check.isChecked()

    def is_show_waypoints(self) -> bool:
        """True when custom interval is active → show all intermediate dots."""
        return self._custom_check.isChecked()

    def _default_waypoint_spacing_mm(self) -> float:
        saved = getattr(getattr(self, '_active_profile', None), 'default_waypoint_spacing_mm', DEFAULT_WAYPOINT_SPACING_MM)
        return normalize_waypoint_spacing(saved)

    def set_waypoint_controls_visible(self, visible: bool) -> None:
        self._waypoint_controls_visible = bool(visible)
        if not visible:
            self._custom_check.setChecked(False)
        for widget in (self._waypoint_label, self._wpt_interval_spin, self._custom_check):
            widget.setVisible(visible)
        self._waypoints_group._title_lbl.setText('WAYPOINTS & STANDOFF' if visible else 'STANDOFF')
        self._refresh_default_waypoint_spacing()

    def _sync_waypoint_editability(self) -> None:
        enabled = self._waypoint_controls_visible and not self._generating
        self._custom_check.setEnabled(enabled)
        editable = enabled and self._custom_check.isChecked()
        self._wpt_interval_spin.setEnabled(editable)
        self._wpt_interval_spin.setReadOnly(not editable)
        self._wpt_interval_spin.lineEdit().setReadOnly(not editable)

    def _refresh_default_waypoint_spacing(self) -> None:
        self._sync_waypoint_editability()
        if self._custom_check.isChecked():
            return
        value = self._default_waypoint_spacing_mm()
        spin = self._wpt_interval_spin
        old = spin.blockSignals(True)
        spin.setRange(1, 10000)
        spin.setValue(value)
        spin.blockSignals(old)

    def get_waypoint_spacing_mm(self) -> float:
        """Ribbon override or saved fixed interval (50 mm fallback)."""
        if self._waypoint_controls_visible and self._custom_check.isChecked():
            self._wpt_interval_spin.interpretText()
            return self._wpt_interval_spin.value()
        return self._default_waypoint_spacing_mm()

    # ------------------------------------------------------------------
    # Public state setters (called by MainWindow)
    # ------------------------------------------------------------------

    def set_model_loaded(self, loaded: bool) -> None:
        self._model_loaded = bool(loaded)
        for btn in self._region_btns.values():
            btn.setEnabled(loaded)
        for w in (self._all_btn, self._none_btn, self._select_btn,
                  self._unit_combo, self._pitch_spin,
                  self._cw_radio, self._ccw_radio,
                  self._bbox_radio,
                  self._fg_shadow_radio, self._fg_mesh_radio, self._mesh_flow_radio,
                  self._standoff_custom_check,
                  self._custom_check, self._wpt_interval_spin,
                  self._gen_btn, self._grid_check, self._arrows_check):
            w.setEnabled(loaded)
        self.set_direction_enabled(loaded and self.get_path_target() != "mesh_flow")
        self._update_comparison_enabled()
        # Interval spinner only active when Custom is checked
        self._sync_waypoint_editability()
        # Standoff spin: enabled only when Custom is checked (profile controls it otherwise)
        self._standoff_spin.setEnabled(loaded and (self._standoff_custom_check.isChecked() or getattr(self, "_active_profile", None) is None))
        # Path-specific controls always start disabled on (re)load; set_path_exists enables them
        self._clear_btn.setEnabled(False)
        self._exp_json_btn.setEnabled(False)
        self._exp_csv_btn.setEnabled(False)
        self._exp_olp_btn.setEnabled(False)
        self._exp_mesh_btn.setEnabled(False)

    def set_generating(self, generating: bool) -> None:
        self._generating = bool(generating)
        self._gen_btn.setText('Generating…' if generating else 'Generate\nPath')
        enabled = not generating
        for btn in self._region_btns.values():
            btn.setEnabled(enabled)
        for w in (self._all_btn, self._none_btn, self._select_btn,
                  self._unit_combo, self._pitch_spin,
                  self._cw_radio, self._ccw_radio,
                  self._bbox_radio,
                  self._fg_shadow_radio, self._fg_mesh_radio, self._mesh_flow_radio,
                  self._standoff_custom_check,
                  self._custom_check, self._wpt_interval_spin,
                  self._gen_btn, self._grid_check, self._arrows_check,
                  self._clear_btn):
            w.setEnabled(enabled)
        self.set_direction_enabled(enabled and self.get_path_target() != "mesh_flow")
        self._standoff_spin.setEnabled(enabled and (self._standoff_custom_check.isChecked() or getattr(self, "_active_profile", None) is None))
        self._update_comparison_enabled()
        if generating:  # lock exports during generation; set_path_exists re-enables on finish
            for w in (self._exp_json_btn, self._exp_csv_btn, self._exp_olp_btn, self._exp_mesh_btn):
                w.setEnabled(False)
        # restore correct states once generation ends
        self._sync_waypoint_editability()
        if not generating:
            self._standoff_spin.setEnabled(self._standoff_custom_check.isChecked() or getattr(self, "_active_profile", None) is None)
            self.set_direction_enabled(self.get_path_target() != 'mesh_flow')

    def set_path_exists(self, exists: bool) -> None:
        self._clear_btn.setEnabled(exists)
        self._exp_json_btn.setEnabled(exists)
        self._exp_csv_btn.setEnabled(exists)
        self._exp_olp_btn.setEnabled(exists)
        self._exp_mesh_btn.setEnabled(exists)

    def set_unit(self, unit: str) -> None:
        if unit in _UNITS and unit != self._current_unit:
            self._unit_combo.setCurrentText(unit)  # triggers _on_unit_changed

    def set_region_checked(self, region: str, checked: bool) -> None:
        btn = self._region_btns.get(region)
        if btn is None:
            return
        btn.blockSignals(True)
        btn.setChecked(checked)
        btn.blockSignals(False)

    def flip_sweep_direction(self) -> None:
        """Toggle CW ↔ CCW and emit sweep_changed once."""
        if self._ccw_radio.isChecked():
            self._cw_radio.setChecked(True)
        else:
            self._ccw_radio.setChecked(True)
        self.sweep_changed.emit()

    def set_select_mode(self, active: bool) -> None:
        self._select_btn.blockSignals(True)
        self._select_btn.setChecked(active)
        self._select_btn.blockSignals(False)

    def update_mesh_stats(self, n_faces: int) -> None:
        self._tri_val.setText(f'{n_faces:,}')

    def update_route_stats(self, routes: list, display_unit: str) -> None:
        total_passes = sum(r.total_passes for r in routes)
        total_conns  = sum(len(r.connections) for r in routes)
        total_mm     = sum(r.total_length_mm for r in routes)
        factor       = UNIT_TO_MM.get(display_unit, 1.0)
        length_disp  = total_mm / factor
        spacing_mm   = routes[0].spacing_mm if routes else 0.0
        spacing_disp = spacing_mm / factor
        self._passes_val.setText(str(total_passes))
        self._conn_val.setText(str(total_conns))
        self._len_val.setText(f'{length_disp:.2f} {display_unit}')
        self._spacing_val.setText(f'{spacing_disp:.2f} {display_unit}')

    def clear_stats(self) -> None:
        for v in (self._passes_val, self._conn_val, self._len_val, self._spacing_val):
            v.setText('—')


# ---------------------------------------------------------------------------
# Helper
# ---------------------------------------------------------------------------

def _mk_vsep() -> QFrame:
    f = QFrame()
    f.setFrameShape(QFrame.Shape.VLine)
    f.setFixedWidth(1)
    f.setStyleSheet(f'color:{_SEP_COLOR};')
    return f
