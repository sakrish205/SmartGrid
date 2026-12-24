"""Top-level window — ribbon layout, no sidebar."""
from __future__ import annotations
import json
import logging
from threading import Lock
from time import perf_counter as _startup_clock

_STARTUP_BEGIN = _startup_clock()
_STARTUP_LOG = logging.getLogger("smartgrid.startup")
_STARTUP_LOG.setLevel(logging.INFO)
import math
import os
import pathlib
import traceback
from dataclasses import replace as _dc_replace
from copy import copy
from typing import Optional

import numpy as np

from PySide6.QtWidgets import (
    QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QFileDialog, QMessageBox, QDialog,
    QDialogButtonBox, QRadioButton, QButtonGroup,
    QLabel, QScrollArea, QFrame,
    QComboBox, QDoubleSpinBox, QTextBrowser,
    QTableWidget, QTableWidgetItem, QHeaderView,
)
from PySide6.QtCore import Qt, QThread, Signal, QEvent, QTimer, QUrl
from PySide6.QtGui import QAction, QDragEnterEvent, QDropEvent, QDesktopServices

# Keep optional exporters and mesh imports off the initial UI import path.
from app.path.path_model import PaintRoute, GenerationParams
from app import standard_state
from app.spray_speed import (
    DEFAULT_SPRAY_SPEED_MMPS,
    AUTO_MIN_SPRAY_SPEED_MMPS, AUTO_MAX_SPRAY_SPEED_MMPS,
    compute_dynamic_speeds as _compute_dynamic_speeds, spray_speed_mmpm,
)
from app.ui.ribbon import SmartRibbon
from app.robot.robot_profile import get_active_profile
from app.ui.view_settings_dialog import ViewSettingsDialog, DEFAULTS as _COLOR_DEFAULTS


def _olp_exporter(fmt_key):
    """Resolve the existing exporter only on an approved export request."""
    from app.export import olp_export
    names = {
        'abb_rapid': 'export_abb_rapid', 'fanuc_ls': 'export_fanuc_ls',
        'durr': 'export_durr', 'cad_dxf': 'export_cad_dxf',
        'robodk': 'export_robodk', 'vc': 'export_vc',
        'delmia': 'export_delmia_apt', 'gcode': 'export_gcode',
    }
    return getattr(olp_export, names[fmt_key])


_SIDE_REGIONS = frozenset({'FRONT', 'REAR', 'LEFT', 'RIGHT'})
_TB_REGIONS   = frozenset({'TOP', 'BOTTOM'})
_ALL_REGIONS  = _SIDE_REGIONS | _TB_REGIONS


# ---------------------------------------------------------------------------
# Export OLP dialog
# ---------------------------------------------------------------------------

class _OlpExportDialog(QDialog):
    def __init__(self, formats: dict, profile_speed_mmpm: float | None = None, parent=None) -> None:
        super().__init__(parent)
        self.setWindowTitle('Export OLP')
        self.setFixedWidth(380)

        vl = QVBoxLayout(self)
        vl.setSpacing(8)

        vl.addWidget(QLabel('Select OLP format:'))
        self._fmt_combo = QComboBox()
        self._fmt_combo.addItems(list(formats.keys()))
        vl.addWidget(self._fmt_combo)
        note = QLabel('Robot programs are review templates. Verify cell frames, recipes, '
                      'configuration and motion before execution.')
        note.setWordWrap(True)
        vl.addWidget(note)

        vl.addWidget(QLabel('Spray Speed:'))

        max_s = int(AUTO_MAX_SPRAY_SPEED_MMPS)
        min_s = int(AUTO_MIN_SPRAY_SPEED_MMPS)
        self._auto_radio    = QRadioButton(
            f'Auto ({min_s}–{max_s} mm/s) — varies with path curvature')
        self._auto_radio.setToolTip('Geometric speed estimate; validate for the actual paint process.')
        self._profile_radio = QRadioButton(
            f'From Robot Settings  ({profile_speed_mmpm / 60.0:g} mm/s)'
            if profile_speed_mmpm else 'From Robot Settings  (not saved)')
        self._custom_radio  = QRadioButton('Custom / fixed')

        self._profile_radio.setEnabled(profile_speed_mmpm is not None)
        self._profile_speed = profile_speed_mmpm or 0.0

        # Default to a saved speed, or nominal fixed speed; Auto is opt-in.
        if profile_speed_mmpm:
            self._profile_radio.setChecked(True)
        else:
            self._custom_radio.setChecked(True)

        self._speed_spin = QDoubleSpinBox()
        self._speed_spin.setDecimals(3)
        self._speed_spin.setRange(1.0 / 60.0, max(100_000.0, profile_speed_mmpm or 0.0) / 60.0)
        self._speed_spin.setSingleStep(10.0)
        self._speed_spin.setValue(
            profile_speed_mmpm / 60.0 if profile_speed_mmpm else DEFAULT_SPRAY_SPEED_MMPS)
        self._speed_spin.setSuffix('  mm/s')
        self._speed_spin.setMinimumWidth(120)
        self._speed_spin.setEnabled(self._custom_radio.isChecked())

        custom_row = QHBoxLayout()
        custom_row.addWidget(self._custom_radio)
        custom_row.addWidget(self._speed_spin)
        custom_row.addStretch()

        self._custom_radio.toggled.connect(self._speed_spin.setEnabled)

        vl.addWidget(self._auto_radio)
        vl.addWidget(self._profile_radio)
        vl.addLayout(custom_row)
        geometry_note = QLabel('Curve CSV and DXF contain geometry only; speed is not exported.')
        geometry_note.setWordWrap(True)
        vl.addWidget(geometry_note)

        btns = QDialogButtonBox(
            QDialogButtonBox.StandardButton.Ok |
            QDialogButtonBox.StandardButton.Cancel)
        btns.accepted.connect(self.accept)
        btns.rejected.connect(self.reject)
        vl.addSpacing(4)
        vl.addWidget(btns)

    def values(self):
        """Returns (fmt_label: str, speed_mode: str, custom_speed_mmpm: float | None)."""
        if self._profile_radio.isChecked():
            mode = 'profile'
        elif self._custom_radio.isChecked():
            mode = 'custom'
        else:
            mode = 'auto'
        return (
            self._fmt_combo.currentText(),
            mode,
            self._speed_spin.value() * 60.0 if mode == 'custom' else None,
        )


# ---------------------------------------------------------------------------
# Orientation report
# ---------------------------------------------------------------------------

def _build_orientation_report(routes: list, robot_profile) -> dict:
    """Return orientation issue summary for pre-export validation."""
    from app.path.collision import orientation_changes_deg
    total_wpt = total_exceeded = 0
    max_dev_deg = 0.0
    passes_with_issues = []
    for route in routes:
        for p in route.passes:
            total_wpt += len(p.points)
            degs = orientation_changes_deg(route, p)
            exceeded = degs > robot_profile.max_orientation_change_deg
            count = int(exceeded.sum())
            if count:
                max_d = float(degs[exceeded].max())
                max_dev_deg = max(max_dev_deg, max_d)
                total_exceeded += count
                passes_with_issues.append((p.id, p.region_id, count, round(max_d, 1)))
    return dict(total_waypoints=total_wpt, total_exceeded=total_exceeded,
                max_deviation_deg=round(max_dev_deg, 1), passes_with_issues=passes_with_issues,
                limit_deg=robot_profile.max_orientation_change_deg)


class OrientationReportDialog(QDialog):
    """Pre-export validation: shows orientation-exceeded waypoints per pass."""

    def __init__(self, report: dict, parent=None) -> None:
        super().__init__(parent)
        self.setWindowTitle('Orientation Validation Report')
        self.setMinimumSize(520, 360)

        vl = QVBoxLayout(self)

        summary = (
            f"<b>{report['total_exceeded']}</b> waypoint(s) exceed the orientation limit "
            f"({report['limit_deg']}°).  "
            f"Max deviation: <b>{report['max_deviation_deg']}°</b>."
        )
        vl.addWidget(QLabel(summary))

        table = QTableWidget(len(report['passes_with_issues']), 4)
        table.setHorizontalHeaderLabels(['Pass ID', 'Region', 'Exceeded', 'Max Δ (°)'])
        table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        table.setEditTriggers(QTableWidget.NoEditTriggers)
        for row, (pid, region, count, max_d) in enumerate(report['passes_with_issues']):
            for col, val in enumerate([str(pid), region, str(count), str(max_d)]):
                table.setItem(row, col, QTableWidgetItem(val))
        vl.addWidget(table)

        vl.addWidget(QLabel('Proceed with export despite orientation issues?'))
        btns = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        btns.button(QDialogButtonBox.Ok).setText('Proceed with Export')
        btns.accepted.connect(self.accept)
        btns.rejected.connect(self.reject)
        vl.addWidget(btns)


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _offset_route_by_standoff(route: 'PaintRoute', mesh, standoff_mm: float) -> 'PaintRoute':
    """Shift every waypoint outward along the nearest mesh face normal.

    Also populates PaintPass.normals and PaintPass.tangent for Mesh Surface passes
    that don't already carry them.  TCP frame math from Noether createTransform.
    """
    from app.path.path_model import PaintPass, Connection, PaintRoute as _PR
    from app.path.local_normals import build_tcp_frames, _query_for

    _query = _query_for(mesh)   # build BVH once; reused for all passes

    def _offset_pts(pts: np.ndarray):
        if len(pts) == 0:
            return pts, None
        try:
            _, _, face_ids = _query.on_surface(pts)
        except (IndexError, ValueError):
            # trimesh BVH off-by-one when points sit exactly on mesh surface;
            # tiny jitter breaks degenerate equidistant-triangle ties
            import trimesh.proximity as _tp
            _, _, face_ids = _tp.closest_point(mesh, pts + 1e-3)
        face_ids = np.asarray(face_ids).clip(0, len(mesh.faces) - 1)
        normals = mesh.face_normals[face_ids]
        return pts + normals * standoff_mm, normals

    new_passes = []
    for p in route.passes:
        new_pts, normals_arr = _offset_pts(p.points)
        # Carry existing normals/tangent (e.g. from Conform); populate for Mesh Surface
        out_normals = p.normals if p.normals is not None else normals_arr
        out_tangent = p.tangent
        if out_tangent is None and out_normals is not None and len(new_pts) >= 2:
            out_tangent = build_tcp_frames(new_pts, out_normals)
        new_passes.append(PaintPass(
            id=p.id, region_id=p.region_id, direction=p.direction,
            points=new_pts,
            is_forward=p.is_forward, sub_index=p.sub_index,
            slice_position=p.slice_position,
            normals=out_normals,
            tangent=out_tangent,
        ))
    new_conns = []
    for c in route.connections:
        new_conns.append(Connection(
            id=c.id, from_pass_id=c.from_pass_id, to_pass_id=c.to_pass_id,
            points=_offset_pts(c.points)[0],
            is_air_move=c.is_air_move,
        ))
    total_length = sum(
        float(np.sum(np.linalg.norm(np.diff(p.points, axis=0), axis=1)))
        for p in new_passes if len(p.points) >= 2
    )
    return _PR(
        region_id=route.region_id, passes=new_passes, connections=new_conns,
        unit=route.unit, spacing_mm=route.spacing_mm,
        total_passes=route.total_passes, total_length_mm=total_length,
        spray_normal=route.spray_normal.copy(),
    )


# ---------------------------------------------------------------------------
# Background workers
# ---------------------------------------------------------------------------

_MESH_IMPORT_LOCK = Lock()


def _mesh_dependencies():
    # Both callers are background workers; serialize the import chain, not file I/O.
    with _MESH_IMPORT_LOCK:
        from models.mesh_model import MeshModel
        from app.mesh.loader import load_mesh
        from app.mesh.preprocessor import preprocess
        from app.mesh.regions import classify_regions
        return MeshModel, load_mesh, preprocess, classify_regions


class _MeshPreloadWorker(QThread):
    def run(self):
        started = _startup_clock()
        try:
            _mesh_dependencies()
        except Exception:
            _STARTUP_LOG.exception('Mesh preload failed; file loader will retry')
        else:
            _STARTUP_LOG.info('Background mesh preload: %.3fs', _startup_clock() - started)


class _LoadWorker(QThread):
    finished = Signal(object)
    progress = Signal(str)
    error    = Signal(str)
    cancelled = Signal()

    def __init__(self, filepath: str, up_axis: int, source_unit: str = "AUTO", previous_data=None) -> None:
        super().__init__()
        self._filepath = filepath
        self._up_axis  = up_axis
        self._source_unit = source_unit
        self._previous_data=previous_data

    def run(self) -> None:
        try:
            self.progress.emit('Preparing mesh libraries…')
            import_started = _startup_clock()
            _MM, load_mesh, preprocess, classify_regions = _mesh_dependencies()
            _STARTUP_LOG.info('Mesh loading imports: %.3fs', _startup_clock() - import_started)
            name = os.path.basename(self._filepath)
            self.progress.emit(f'Reading {name}…')
            from time import perf_counter
            started = perf_counter()
            from app.factory.unit_detector import detect_unit,import_evidence,physical_dimensions_mm,resolve_import_unit,existing_unit_evidence
            from app.factory.units import normalize_mesh_mm,rescale_normalized_mesh
            previous=self._previous_data
            if previous is None:
                before=os.stat(self._filepath)
                detection=detect_unit(self._filepath,self.isInterruptionRequested)
                mesh=load_mesh(self._filepath,step_target_unit='MM') if detection.already_normalized else load_mesh(self._filepath)
                detection=import_evidence(detection,physical_dimensions_mm(mesh.vertices,'mm'))
                resolution=resolve_import_unit(detection,self._source_unit)
                after=os.stat(self._filepath)
                if (before.st_mtime_ns,before.st_size)!=(after.st_mtime_ns,after.st_size):raise ValueError('Source changed while importing; reopen the file')
                mesh=normalize_mesh_mm(mesh,resolution.unit,copy=False)
            else:
                detection=existing_unit_evidence(getattr(previous,'unit_resolution',None),previous.source_unit,previous.trimesh_mesh.vertices)
                resolution=resolve_import_unit(detection,self._source_unit)
                mesh=rescale_normalized_mesh(previous.trimesh_mesh,previous.source_unit,resolution.unit)
            if self.isInterruptionRequested():raise InterruptedError()
            unit=resolution.unit
            read_seconds = perf_counter() - started
            self.progress.emit(f'Preprocessing {len(mesh.faces):,} faces…')
            started = perf_counter()
            data = preprocess(mesh, self._filepath, up_axis=self._up_axis)
            data.source_unit=unit
            data.unit_evidence=detection
            data.unit_resolution=resolution
            data.unit_rescale=previous is not None
            preprocess_seconds = perf_counter() - started
            self.progress.emit('Classifying regions…')
            model = _MM()
            model._data    = data
            started = perf_counter()
            model._regions = classify_regions(data)
            _STARTUP_LOG.info("Mesh stages: read=%.3fs preprocess=%.3fs classify=%.3fs", read_seconds, preprocess_seconds, perf_counter()-started)
            print(f"SmartGrid load: {len(mesh.faces):,} triangles; read={read_seconds:.3f}s; preprocess={preprocess_seconds:.3f}s; classify={perf_counter()-started:.3f}s", flush=True)
            if self.isInterruptionRequested():raise InterruptedError()
            self.finished.emit(model)
        except InterruptedError:
            self.cancelled.emit()
        except Exception as exc:
            self.error.emit(f'{type(exc).__name__}: {exc}\n{traceback.format_exc()}')


class _MeshFlowWorker(QThread):
    """Mesh Flow (Phase 3) — region-local, surface-adaptive raster, fully
    parallel to generator.py's generate_route(), never calling into it."""
    finished = Signal(object)
    error    = Signal(str)

    def __init__(
        self,
        mesh_data,
        selected_region_ids: list[str],
        spray_mm: float,
        waypoint_spacing_mm: float = 0.0,
        standoff_mm: float = 0.0,
    ) -> None:
        super().__init__()
        self._mesh_data           = mesh_data
        self._selected_region_ids = selected_region_ids
        self._spray_mm            = spray_mm
        self._waypoint_spacing    = waypoint_spacing_mm
        self._standoff_mm         = standoff_mm
        self._generation_profile = get_active_profile()

    def run(self) -> None:
        try:
            from app.path.generation_service import generate_meshflow
            route, dropped, _ = generate_meshflow(self._mesh_data, self._selected_region_ids,
                self._spray_mm, self._waypoint_spacing, self._standoff_mm,
                profile=self._generation_profile, cancel=self.isInterruptionRequested)
            print("Mesh Flow global diagnostics:", route._meshflow_diagnostics, flush=True)
            self.finished.emit(([route], dropped))
        except Exception as exc:
            self.error.emit(f'{type(exc).__name__}: {exc}\n{traceback.format_exc()}')


class _CollisionWorker(QThread):
    finished = Signal(object)  # collision IDs, suggested standoff, elapsed seconds
    error    = Signal(str)

    def __init__(self, routes, mesh, standoff_mm: float, automatic=False) -> None:
        super().__init__()
        self._routes   = routes
        self._mesh     = mesh
        self._standoff = standoff_mm
        self._automatic = automatic
        self._profile = get_active_profile()

    def run(self) -> None:
        try:
            from app.path.collision import detect_collisions
            _prof = self._profile
            nozzle_r = _prof.nozzle_radius_mm if _prof else 0.0
            from time import perf_counter
            started = perf_counter()
            if self._automatic:
                from app.path.automatic_clearance import detect_automatic_clearance
                conform_details = [] if any(hasattr(r, '_conform_diagnostics') for r in self._routes) else None
                collision_ids, max_depth = detect_automatic_clearance(self._routes,self._mesh,nozzle_r,details=conform_details)
                if conform_details is not None:
                    from collections import Counter
                    summary = Counter((d['kind'], d['flag']) for d in conform_details)
                    print(f"Conform clearance diagnostics: nozzle_radius={nozzle_r:g} mm; flagged segments={dict(summary)}", flush=True)
                    for detail in conform_details:
                        print(f"Conform clearance segment: {detail}", flush=True)
            else:
                collision_ids, max_depth = detect_collisions(
                    self._routes, self._mesh, self._standoff, nozzle_radius_mm=nozzle_r)
            elapsed = perf_counter()-started
            print(f"SmartGrid geometry check: {elapsed:.3f}s; flags={len(collision_ids)}", flush=True)
            suggested = 0.0
            if collision_ids:
                has_hard = max_depth > 0
                raw = (self._standoff + max_depth + 2.0) if has_hard else (self._standoff * 2.0 + 2.0)
                suggested = math.ceil(raw / 5.0) * 5.0
            self.finished.emit((collision_ids, suggested, elapsed))
        except Exception as exc:
            self.error.emit(f'{type(exc).__name__}: {exc}\n{traceback.format_exc()}')


# ---------------------------------------------------------------------------
# Up-axis dialog
# ---------------------------------------------------------------------------

class _UpAxisDialog(QDialog):
    def __init__(self, filename: str, parent=None) -> None:
        super().__init__(parent)
        self.setWindowTitle('Open Mesh')
        layout = QVBoxLayout(self)
        layout.setSpacing(10)
        layout.setContentsMargins(16, 16, 16, 16)
        layout.addWidget(QLabel(f'<b>{os.path.basename(filename)}</b>'))
        layout.addWidget(QLabel('Which axis is UP in this file?'))
        self._group = QButtonGroup(self)
        self._btns: list[QRadioButton] = []
        for i, label in enumerate(['X  (axis 0)', 'Y  (axis 1)', 'Z  (axis 2)  -  default']):
            btn = QRadioButton(label)
            self._group.addButton(btn, i)
            layout.addWidget(btn)
            self._btns.append(btn)
        self._btns[2].setChecked(True)
        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Ok|QDialogButtonBox.StandardButton.Cancel)
        buttons.accepted.connect(self.accept);buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def up_axis(self) -> int:
        return self._group.checkedId()


# ---------------------------------------------------------------------------
# Main window
# ---------------------------------------------------------------------------

class _ViewerImportWorker(QThread):
    """Warm viewer imports only; Qt widget creation stays on the GUI thread."""
    done = Signal()
    error = Signal(str)

    def run(self) -> None:
        started = _startup_clock()
        try:
            import app.ui.viewer
        except Exception as exc:
            _STARTUP_LOG.exception('Viewer import failed')
            self.error.emit(f'{type(exc).__name__}: {exc}')
            return
        _STARTUP_LOG.info('Viewer imports: %.3fs', _startup_clock() - started)
        self.done.emit()


class _NormalsWorker(QThread):
    """Compute on private pass objects; publish complete frames only on the GUI thread."""
    done = Signal()
    error = Signal(str)

    def __init__(self, routes, mesh):
        super().__init__()
        self.original = tuple(routes)
        self._routes = [copy(route) for route in routes]
        for route in self._routes:
            route.passes = [copy(p) for p in route.passes]
        self._mesh = mesh

    def run(self) -> None:
        try:
            from app.path.face_grid_generator import compute_route_normals
            for route in self._routes:
                if self.isInterruptionRequested(): return
                compute_route_normals(route, self._mesh)
            self.done.emit()
        except Exception as exc:
            self.error.emit(f'{type(exc).__name__}: {exc}')


class MainWindow(QMainWindow):

    _MENUBAR_STYLE = (
        'QMenuBar{background:#f0f0f0;color:#1f1f1f;font-size:12px;'
        '  font-family:"Segoe UI",Arial;border-bottom:1px solid #b0b0b0;}'
        'QMenuBar::item{padding:4px 10px;background:transparent;border-radius:0px;}'
        'QMenuBar::item:selected{background:#e5e5e5;border:1px solid #b0b0b0;}'
        'QMenuBar::item:pressed{background:#d0d0d0;}'
        'QMenu{background:#ffffff;color:#1f1f1f;font-size:12px;'
        '  font-family:"Segoe UI",Arial;border:1px solid #b0b0b0;border-radius:0px;}'
        'QMenu::item{padding:5px 24px 5px 12px;border-radius:0px;}'
        'QMenu::item:selected:enabled{background:#0078d4;color:#ffffff;}'
        'QMenu::item:disabled{background:transparent;color:#737373;}'
        'QMenu::separator{height:1px;background:#d0d0d0;margin:2px 0;}'
    )

    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle('SmartGrid V7.4B.0-preview.8.3  -  3D Surface Grid & Pitch Mapper')
        screen=self.screen()
        available=screen.availableGeometry() if screen is not None else None
        self.resize(min(1600,available.width()),min(860,available.height())) if available is not None else self.resize(1600,860)
        self.setAcceptDrops(True)
        self.setStyleSheet(
            'QMainWindow{background:#e8e8e8;}'
            'QStatusBar{background:#f0f0f0;color:#333;font-size:11px;'
            '  font-family:"Segoe UI",Arial;border-top:1px solid #b0b0b0;'
            '  padding:0 4px;}'
            'QStatusBar::item{border:none;}'
        )
        self.menuBar().setStyleSheet(self._MENUBAR_STYLE)

        self._model              = None          # set after heavy imports load
        self._viewer             = None          # set after viewer deferred init
        self._selected_regions:  set[str]        = set()
        self._current_routes:    list[PaintRoute] = []
        self._collision_ids:     dict[int, str]   = {}
        self._last_params:       GenerationParams | None = None
        self._worker:        Optional[QThread] = None
        self._load_worker:   Optional[QThread] = None
        self._coll_worker:   Optional[QThread] = None
        self._norm_worker:   Optional[QThread] = None
        self._import_worker: Optional[QThread] = None
        self._preload_worker: Optional[QThread] = None
        self._zombie_workers: list = []  # coll workers dropped while still running
        self._current_colors: dict[str, str]  = self._load_view_settings()
        self._face_grid_planes_cache: tuple | None = None
        self._adaptive_grid_cache:   tuple | None = None
        self._prog_timer: Optional[QTimer] = None
        self._prog_idx:   int              = 0

        self._coverage_result = None
        self._coverage_context = None
        self._algorithm_comparison_records = {}  # session only, last report per algorithm
        self._closing = False
        self._factory_active = False
        self._factory = None
        self._build_ui()
        self._build_menus()
        from app.animation.controller import open_preview
        animation_menu = self.menuBar().addMenu('Animation')
        animation_action = animation_menu.addAction('Open Animation', lambda: open_preview(self))
        animation_action.setShortcut('Ctrl+Shift+A')
        from app.animation.controller import install_panel_discovery
        install_panel_discovery(self)
        self._state_timer = QTimer(self)
        self._state_timer.timeout.connect(self._sync_standard_lifecycle)
        self._state_timer.start(150)
        # Start maximized while preserving normal window restore geometry.
        self.setWindowState(self.windowState() | Qt.WindowState.WindowMaximized)
        _STARTUP_LOG.info('Window constructed: %.3fs since main_window import began',
                          _startup_clock() - _STARTUP_BEGIN)

    # ------------------------------------------------------------------
    # UI construction
    # ------------------------------------------------------------------

    def _build_ui(self) -> None:
        # Central widget: ribbon on top, viewer below
        central = QWidget()
        self.setCentralWidget(central)
        vl = QVBoxLayout(central)
        vl.setContentsMargins(0, 0, 0, 0)
        vl.setSpacing(0)

        from app.ui.ribbon import RIBBON_H
        self._ribbon = SmartRibbon()
        self._ribbon.source_units.requested.connect(self._change_standard_source_unit)
        self._ribbon.set_standoff_from_profile(get_active_profile())
        ribbon_scroll = QScrollArea()
        self._ribbon_scroll = ribbon_scroll
        ribbon_scroll.setWidget(self._ribbon)
        ribbon_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAsNeeded)
        ribbon_scroll.setVerticalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        ribbon_scroll.setWidgetResizable(True)
        # Keep the existing content height even when a narrow window needs scrolling.
        scrollbar = ribbon_scroll.horizontalScrollBar()
        def adjust_ribbon_height(low, high):
            extra = scrollbar.sizeHint().height() if high > low else 0
            ribbon_scroll.setFixedHeight(RIBBON_H + 4 + extra)
        scrollbar.rangeChanged.connect(adjust_ribbon_height)
        adjust_ribbon_height(scrollbar.minimum(), scrollbar.maximum())
        ribbon_scroll.setFrameShape(QFrame.Shape.NoFrame)
        ribbon_scroll.setStyleSheet('QScrollArea{background:transparent;border:none;}')
        vl.addWidget(ribbon_scroll)

        # Placeholder shown while heavy imports load in the background
        self._viewer_placeholder = QLabel('Loading viewer…')
        self._viewer_placeholder.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._viewer_placeholder.setStyleSheet(
            'color:#666;font-size:13px;font-family:"Segoe UI",Arial;'
            'background:#e8e8e8;')
        self._viewer_vl = vl                  # saved so _init_viewer can splice in
        vl.addWidget(self._viewer_placeholder, stretch=1)

        # Initial state — ribbon enabled after viewer is ready
        self._ribbon.set_model_loaded(False)
        self.statusBar().showMessage('Starting up…')

        # Signals that do not touch the viewer — safe to wire now
        self._ribbon.open_requested.connect(self._open_file)
        self._ribbon.region_toggled.connect(self._on_region_shortcut)
        self._ribbon.select_mode_changed.connect(self._on_select_mode_changed)
        self._ribbon.generate_requested.connect(self._on_generate)
        self._ribbon.clear_requested.connect(self._clear_paths)
        self._ribbon.sweep_changed.connect(self._on_sweep_changed)
        self._ribbon.export_json.connect(self._export_json)
        self._ribbon.export_csv.connect(self._export_csv)
        self._ribbon.export_olp.connect(self._export_olp)
        self._ribbon.export_mesh.connect(self._export_mesh)
        self._ribbon.view_settings_req.connect(self._open_view_settings)
        self._ribbon.path_mode_changed.connect(self._on_path_mode_changed)
        self._ribbon.generation_inputs_changed.connect(self._invalidate_standard_if_changed)
        self._ribbon.connectors_changed.connect(self._on_connectors_changed)

        # Schedule viewer imports after the window is constructed. Mesh readers
        # are preloaded in a worker after viewer readiness.
        QTimer.singleShot(0, self._init_viewer)

    def _init_viewer(self) -> None:
        """Kick off background import worker; main thread stays live throughout."""
        if getattr(self, "_closing", False): return
        self._import_worker = _ViewerImportWorker()
        self._import_worker.done.connect(self._create_viewer)
        self._import_worker.error.connect(self._on_viewer_import_error)
        self._import_worker.start()

    def _on_viewer_import_error(self, message: str) -> None:
        if getattr(self, "_closing", False): return
        self._viewer_placeholder.setText('Viewer initialization failed.')
        self.statusBar().showMessage('Viewer initialization failed.')
        QMessageBox.critical(self, 'Viewer initialization error', message)

    def _on_connectors_changed(self, visible: bool) -> None:
        if self._viewer is not None:
            self._viewer.set_connectors_visible(visible)

    def _create_viewer(self) -> None:
        """Main-thread only: construct the Qt/VTK widget using warmed imports."""
        if getattr(self, "_closing", False): return
        from app.ui.viewer import MeshViewer
        started = _startup_clock()
        # No empty MeshModel is needed. The load worker creates the model.
        try:
            self._viewer = MeshViewer(self.centralWidget())
        except Exception as exc:
            _STARTUP_LOG.exception('Viewer construction failed')
            self._on_viewer_import_error(f'{type(exc).__name__}: {exc}')
            return
        _STARTUP_LOG.info('Viewer construction: %.3fs', _startup_clock() - started)
        self._viewer.set_connectors_visible(self._ribbon.is_show_connectors())

        # Replace placeholder with the real viewer
        idx = self._viewer_vl.indexOf(self._viewer_placeholder)
        self._viewer_vl.insertWidget(idx, self._viewer, stretch=1)
        self._viewer_vl.removeWidget(self._viewer_placeholder)
        self._viewer_placeholder.deleteLater()
        self._viewer_placeholder = None

        self._viewer.installEventFilter(self)
        self._viewer._standard_context_actions = self._populate_standard_context

        # Wire the remaining viewer-dependent signals
        self._ribbon.grid_changed.connect(self._update_grid)
        self._ribbon.arrows_changed.connect(self._refresh_route_display)

        # Apply persisted view colours to the now-ready viewer
        self._on_colors_changed(self._current_colors)

        _STARTUP_LOG.info('Viewer ready: %.3fs since main_window import began',
                          _startup_clock() - _STARTUP_BEGIN)
        if self._load_worker is None and self._model is None:
            self._preload_worker = _MeshPreloadWorker(self)
            self._preload_worker.start()
        if self._model is not None and self._model.data is not None:
            # File was loaded before the viewer finished initialising — apply it now
            self._apply_loaded_model()
        else:
            self.statusBar().showMessage('Ready — open an STL or OBJ file to begin.')

    def _build_menus(self) -> None:
        mb = self.menuBar()

        file_menu = mb.addMenu('File')
        open_act = QAction('Open STL / OBJ / STEP...', self)
        open_act.setShortcut('Ctrl+O')
        open_act.triggered.connect(self._open_file)
        file_menu.addAction(open_act)
        from app.ui.recent_models_menu import RecentModelsMenu
        self._recent_models_menu = RecentModelsMenu(self, self._load)
        file_menu.addMenu(self._recent_models_menu)
        history_action = QAction('Toggle Recent Models', self)
        history_action.setShortcut('Ctrl+H')
        history_action.triggered.connect(self._toggle_recent_models)
        self.addAction(history_action)
        self._recent_models_menu.installEventFilter(self)
        file_menu.addSeparator()
        file_menu.addAction('View Settings...', self._open_view_settings)
        file_menu.addAction('Exit', self.close)

        # Keep the fit shortcut without adding a camera item to View.
        fit_act = QAction('Fit All', self)
        fit_act.setShortcut('Ctrl+Home')
        fit_act.triggered.connect(self._fit_current_workspace)
        self.addAction(fit_act)
        # Viewport focus mode is available from the viewport menu and keyboard,
        # without a separate top-level menu.
        self._maximize_mesh_action = QAction('Maximize Mesh View', self)
        self._maximize_mesh_action.setObjectName('maximizeMeshViewAction')
        self._maximize_mesh_action.setCheckable(True)
        self._maximize_mesh_action.setShortcut('F11')
        self._maximize_mesh_action.setShortcutContext(Qt.ShortcutContext.WindowShortcut)
        self._maximize_mesh_action.toggled.connect(self._set_mesh_view_maximized)
        self.addAction(self._maximize_mesh_action)

        path_menu = mb.addMenu('Path')
        gen_act = QAction('Generate', self)
        gen_act.setShortcuts(['Ctrl+G', 'F5'])
        gen_act.triggered.connect(self._on_generate)
        path_menu.addAction(gen_act)
        path_menu.addAction('Flip Direction',   self._flip_direction)
        path_menu.addSeparator()
        path_menu.addAction('Clear Paths', self._clear_paths)
        path_menu.addSeparator()
        path_menu.addAction('Compare Algorithms...', self._compare_algorithms)
        self._coverage_action = self._ribbon.coverage_check
        self._coverage_action.toggled.connect(self._show_coverage)


        export_menu = mb.addMenu('Export')
        export_menu.addAction('Export JSON...', self._export_json)
        export_menu.addAction('Export CSV...',  self._export_csv)
        export_menu.addAction('Export OLP...',  self._export_olp)
        export_menu.addAction('Export Mesh...', self._export_mesh)
        export_menu.addAction('Export Full Pack (ZIP)...', self._export_full_pack)
        export_menu.addSeparator()
        export_menu.addAction('STL Export Settings...', self._open_stl_export_settings)

        mb.addAction('Robot Settings', self._open_robot_manager)

        self._standard_path_menu = path_menu
        self._standard_export_menu = export_menu
        from PySide6.QtWidgets import QMenu
        # Explicit popup styling avoids inheriting the OS dark palette.
        self._factory_export_menu = QMenu('Export', mb)
        self._factory_export_menu.setStyleSheet(self._MENUBAR_STYLE)
        self._standard_export_menu.setStyleSheet(self._MENUBAR_STYLE)
        self._standard_path_menu.setStyleSheet(self._MENUBAR_STYLE)
        self._factory_path_menu = QMenu('Path', mb)
        self._factory_path_menu.setStyleSheet(self._MENUBAR_STYLE)
        mb.insertMenu(path_menu.menuAction(), self._factory_path_menu)
        self._factory_path_actions = {}
        for key, label in (
            ('regions', 'Paint Regions / Direction...'),
            ('selected', 'Generate Selected'), ('all', 'Generate All'),
            ('cancel', 'Cancel Generation'), ('clear', 'Clear Paths'),
            ('report', 'Coverage Report...'),
        ):
            action = self._factory_path_menu.addAction(label)
            action.triggered.connect(lambda checked=False, key=key: self._factory_path_command(key))
            self._factory_path_actions[key] = action
        self._factory_path_menu.addSeparator()
        self._factory_path_actions['edit'] = self._factory_path_menu.addAction('Edit Selected Path Settings', lambda: self._factory_path_command('edit'))
        self._factory_path_actions['reset'] = self._factory_path_menu.addAction('Reset Selected to Global', lambda: self._factory_path_command('reset'))
        self._factory_path_menu.aboutToShow.connect(self._sync_factory_path_menu)
        self._factory_path_menu.menuAction().setVisible(False)
        mb.insertMenu(export_menu.menuAction(), self._factory_export_menu)
        self._factory_export_actions = {}
        for key, label in (
            ('json', 'Export JSON...'), ('csv', 'Export CSV...'),
            ('olp', 'Export OLP...'), ('stl', 'Export Mesh...'),
            ('full_pack', 'Export Full Pack (ZIP)...'),
        ):
            action = self._factory_export_menu.addAction(label)
            action.triggered.connect(lambda checked=False, key=key: self._export_factory_preview(key))
            self._factory_export_actions[key] = action
        self._factory_export_menu.addSeparator()
        self._factory_export_menu.addAction('STL Export Settings...', self._open_stl_export_settings)
        self._factory_export_menu.menuAction().setVisible(False)
        factory_menu = mb.addMenu('Standard Mode')
        self._workspace_mode_menu = factory_menu
        from PySide6.QtGui import QActionGroup
        self._factory_mode_group = QActionGroup(self)
        self._factory_mode_group.setExclusive(True)
        self._standard_mode_action = factory_menu.addAction('Standard Mode')
        self._factory_mode_action = factory_menu.addAction('Factory Mode')
        for action in (self._standard_mode_action, self._factory_mode_action):
            action.setCheckable(True)
            self._factory_mode_group.addAction(action)
        self._standard_mode_action.setChecked(True)
        self._standard_mode_action.triggered.connect(lambda: self._switch_factory(False))
        self._factory_mode_action.triggered.connect(lambda: self._switch_factory(True))

        switch_action = QAction('Switch Standard / Factory Mode', self)
        switch_action.setShortcut('Ctrl+M')
        switch_action.triggered.connect(lambda: self._switch_factory(not self._factory_active))
        self._workspace_mode_menu.addSeparator()
        self._workspace_mode_menu.addAction(switch_action)
        self._factory_settings_action=self._workspace_mode_menu.addAction('Factory Mode Settings...', self._open_factory_settings)
        self._factory_settings_action.setVisible(False)
        help_menu = mb.addMenu('Help')
        help_menu.addAction('How to Use SmartGrid...', self._show_current_workspace_help)
        help_menu.addAction('Factory Workspace Guide...', self._show_factory_help)
        help_menu.addAction('Animation and MP4 Guide...', lambda: self._show_help_page('Animation and MP4', '<h2>Animation and MP4</h2><p>Generate a current route, then open the bottom chevron or Ctrl+Shift+A. Space plays or pauses active animation.</p><p>Factory: choose All or Selected. Blue checked transfers are gun OFF. See Coverage / Route Report for missing transfers.</p><p>Export Video captures Current View and live painting, including visible mounts and platforms. FFmpeg is required. Higher output resolutions may be upscaled.</p><p>Green paint is an approximate geometric demonstration, not official coverage or robot execution clearance.</p>'))
        help_menu.addAction('Path Modes Guide...', self._show_path_modes_guide)
        help_menu.addAction('Path Generation Formulas...', self._show_formulas)
        help_menu.addAction('Robot Settings Help...', self._show_robot_settings_help)
        help_menu.addAction('View Settings Help...', self._show_view_settings_help)
        self._standard_coverage_report = help_menu.addAction('Coverage Report...', self._coverage_report)
        help_menu.addAction('Compare Algorithms...', self._compare_algorithms)
        help_menu.addSeparator()
        help_menu.addAction('GitHub Repository',
            lambda: QDesktopServices.openUrl(QUrl('https://github.com/sakrish205/SmartGrid')))
        help_menu.addSeparator()
        help_menu.addAction('About SmartGrid...', self._show_about)

    # ------------------------------------------------------------------
    # Robot profile helpers
    # ------------------------------------------------------------------

    def _invalidate_standard_if_changed(self):
        if self._closing or self._factory_active or getattr(self, '_route_generation_key', None) is None: return
        if not standard_state.current_generation(self, get_active_profile()):
            self._route_generation_key = None
            self._clearance_status = standard_state.CheckStatus.STALE
            self._coverage_context = self._coverage_result = None
            if self._viewer is not None: self._viewer.clear_coverage()
            self.statusBar().showMessage('Path settings changed. Regenerate the path first.')

    def _sync_standard_lifecycle(self):
        if self._closing: return
        standard_state.reap(self)
        if self._factory_active: return
        self._invalidate_standard_if_changed()
        self._sync_standard_export_controls()
        if getattr(self, "_norm_pending", False) and not standard_state.busy(self):
            self._norm_pending=False
            self._refresh_route_display()

    def _sync_standard_export_controls(self):
        if self._factory_active or self._closing: return
        allowed = bool(self._current_routes) and not standard_state.export_problem(self, get_active_profile())
        self._ribbon.set_export_available(allowed)
        for action in self._standard_export_menu.actions():
            if action.text().startswith('Export '): action.setEnabled(allowed)

    def _ensure_coverage(self):
        if not standard_state.current_generation(self, get_active_profile()): return None
        if self._coverage_result is not None: return self._coverage_result
        if self._coverage_context is None or not self._current_routes: return None
        mesh, ids, standoff, pitch, label, region_names, up_axis = self._coverage_context
        try:
            from app.path.generation_service import estimate_route_coverage
            r=estimate_route_coverage(mesh,ids,standoff,pitch,label,region_names,up_axis,self._current_routes)
            self._coverage_result=r
            try:
                self._remember_algorithm_coverage(r)
            except (ValueError, TypeError, AttributeError, OverflowError) as capture_exc:
                _STARTUP_LOG.warning('Algorithm comparison snapshot unavailable: %s', capture_exc)
            return r
        except Exception as exc:
            QMessageBox.warning(self,'Coverage unavailable',str(exc)); return None

    def _remember_algorithm_coverage(self, coverage):
        """Record only completed report scalars; no generation or route mutation."""
        if self._factory_active or self._model is None or self._last_params is None:
            return
        from app.path.algorithm_comparison import make_record
        data = self._model.data
        mesh = data.trimesh_mesh
        record = make_record(
            coverage, elapsed=getattr(self, '_generation_elapsed', None),
            source_path=getattr(data, 'source_path', None),
            face_count=len(mesh.faces), bounds=mesh.bounds,
            up_axis=data.up_axis, selected_regions=self._last_params.regions,
            standoff=self._last_params.standoff_mm)
        self._algorithm_comparison_records[record['mode']] = record

    def _compare_algorithms(self):
        if self._factory_active:
            QMessageBox.information(self, 'Algorithm Comparison',
                'Open Standard Mode to compare completed Standard Mode coverage reports.')
            return
        if not self._algorithm_comparison_records:
            QMessageBox.information(self, 'Algorithm Comparison',
                'Generate an Adaptive or Conform path, open Coverage Report, '
                'then generate the other mode and open its Coverage Report. '
                'The comparison will retain both session results.')
            return
        from app.ui.algorithm_compare_dialog import show_comparison_dialog
        show_comparison_dialog(self, self._algorithm_comparison_records)

    def _show_coverage(self, visible):
        if self._viewer is None: return
        self._viewer.clear_coverage()
        if visible:
            r=self._ensure_coverage()
            if r is not None:
                self._viewer.show_coverage(self._coverage_context[0],r['states'])
            else:
                self._coverage_action.blockSignals(True)
                try: self._coverage_action.setChecked(False)
                finally: self._coverage_action.blockSignals(False)

    def _coverage_report(self):
        if getattr(self, "_factory_active", False):
            return
        if self._worker or self._load_worker:
            self.statusBar().showMessage('Coverage report available after processing finishes.', 4000)
            return
        r=self._ensure_coverage()
        if r is None:
            QMessageBox.information(self,'Estimated coverage','Generate an Adaptive, Conform or Mesh Flow route first.'); return
        # The cache can be populated before _generation_elapsed is finalized
        # (when coverage visualization is enabled during route publication).
        # Refresh the saved comparison scalar on the explicit report action.
        try:
            self._remember_algorithm_coverage(r)
        except (ValueError, TypeError, AttributeError, OverflowError) as capture_exc:
            _STARTUP_LOG.warning('Algorithm comparison time refresh unavailable: %s', capture_exc)
        if 'reference_area' in r:
            percent = f"{r['percent']:.2f}%" if r['selected_area'] > 0 else 'N/A (no eligible faces)'
            details = (f"Estimated eligible-area coverage: {percent}\n"
                f"Eligible area: {r['selected_area']:,.1f} mm² ({r['eligible_faces']:,} faces)\n"
                f"Excluded/uncertain area: {r['excluded_area']:,.1f} mm² ({r['excluded_faces']:,} faces)\n"
                f"Common reference area: {r['reference_area']:,.1f} mm²\n"
                f"Eligible coverage credited against full reference: {r['reference_percent']:.2f}%\n"
                "Grey: excluded, uncertain or unselected. "
                "Sampled visibility may omit deep returns.\n")
        elif r['algorithm'] == 'Mesh Flow':
            details = (f"Estimated owned-candidate-area coverage: {r['percent']:.2f}%\n"
                       f"Owned candidate area: {r['selected_area']:,.1f} mm²\n"
                       f"Estimated covered area: {r['covered_area']:,.1f} mm²\n"
                       f"Estimated uncovered candidate area: {max(0.,r['selected_area']-r['covered_area']):,.1f} mm²\n"
                       "Checked sides are excluded. "
                       "Hidden faces may be included.\n")
        else:
            details = (f"Estimated selected-area coverage: {r['percent']:.2f}%\n"
                       "Uses original classification, including hidden faces.\n")
        if r['algorithm']=='Conform':
            from app.path.conform_refinement import conform_generation_summary
            diag=getattr(self._current_routes[0], '_conform_generation_summary', None)
            if diag is None: diag=conform_generation_summary(self._current_routes)
            missed_area=max(0.,r['selected_area']*(1.-r['percent']/100.))
            details += (f"Estimated uncovered eligible area: {missed_area:,.1f} mm²\n"
                        f"Empty selected regions: {', '.join(diag['empty_regions']) or 'None'}\n"
                        f"Candidate chains rejected: {diag['rejected_chains']}; partially recovered: {diag['partial_chains']}\n"
                        f"Unrecovered slice length: {diag['unrecovered_slice_length_mm']:,.3f} mm (including fully rejected: {diag['fully_rejected_slice_length_mm']:,.3f} mm)\n"
                        f"Regionally excluded sampled intervals: {diag['regional_visibility_rejected_length_mm']:,.3f} mm\n"
                        f"Rejected frame TCP length: {diag['rejected_frame_tcp_length_mm']:,.3f} mm\n"
                        "Slice lengths ≠ uncovered area. Check clearance.\n")
        elapsed = getattr(self, '_generation_elapsed', None)
        details += (f'Generation time: {elapsed:.2f} seconds\n' if elapsed is not None else 'Generation time: unavailable\n')
        QMessageBox.information(self,'Estimated coverage',
            f"{r['algorithm']} | effective footprint {r['width']:.2f} mm\n"
            + details +
            f"Missed triangles: {r['missed_faces']:,}; partial: {r['partial_faces']:,}\n"
            f"Spray length: {r['spray_length']:,.1f} mm; connector length: {r['connector_length']:,.1f} mm\n"
            "Green = covered; red = missed; yellow = partial; grey = excluded/unselected.\n"
            "Sampled estimate only; not full occlusion, coating or robot safety validation.")

    def _open_robot_manager(self) -> None:
        if self._closing or standard_state.busy(self) or (self._factory is not None and self._factory.busy): return
        from app.robot.robot_manager_dialog import RobotSettingsDialog
        dlg = RobotSettingsDialog(self)
        if dlg.exec() == QDialog.DialogCode.Accepted:
            self._ribbon.set_standoff_from_profile(get_active_profile())
            self._invalidate_standard_if_changed()
            if self._factory is not None: self._factory.c2_ui.sync()
            self.statusBar().showMessage('Robot settings saved. Regenerate the path to apply changes.')

    # ------------------------------------------------------------------
    # View helpers
    # ------------------------------------------------------------------

    def _on_view_set(self, direction: str) -> None:
        if self._viewer is None:
            return
        self._viewer.set_view(direction)

    # ------------------------------------------------------------------
    # Select mode
    # ------------------------------------------------------------------

    def _on_select_mode_changed(self, active: bool) -> None:
        if self._viewer is None:
            return
        self._viewer.set_select_mode(active)
        if self._coverage_action.isChecked() and self._coverage_result is not None:
            self._show_coverage(True)
        else:
            self._viewer.restore_base_mesh()
        if active:
            self.statusBar().showMessage(
                'Select Faces — click a bounding box face. Camera rotation suspended.')
        else:
            self.statusBar().showMessage('Navigate — drag to rotate, scroll to zoom.')

    def eventFilter(self, obj, event) -> bool:
        if (obj is getattr(self, '_recent_models_menu', None)
                and event.type() == QEvent.Type.KeyPress
                and event.key() == Qt.Key.Key_H
                and event.modifiers() == Qt.KeyboardModifier.ControlModifier):
            obj.hide()
            return True
        return super().eventFilter(obj, event)

    # ------------------------------------------------------------------
    # Settings persistence
    # ------------------------------------------------------------------

    _SETTINGS_FILE = pathlib.Path(__file__).parent.parent / 'settings.json'

    def _load_view_settings(self) -> dict[str, str]:
        colors = dict(_COLOR_DEFAULTS)
        try:
            saved = json.loads(self._SETTINGS_FILE.read_text(encoding='utf-8'))
            for key in colors:
                if key in saved:
                    colors[key] = str(saved[key])
        except Exception:
            pass
        return colors

    def _save_view_settings(self) -> None:
        try:
            self._SETTINGS_FILE.write_text(
                json.dumps(self._current_colors, indent=2), encoding='utf-8')
        except Exception:
            pass

    def closeEvent(self, event) -> None:
        from app.animation.controller import close_preview
        close_preview(self)
        for worker in getattr(self, '_animation_workers', ()):
            worker.requestInterruption()
        if any(w.isRunning() for w in getattr(self, '_animation_workers', ())):
            event.ignore()
            QTimer.singleShot(75, self.close)
            return
        from app.animation.controller import close_preview
        close_preview(self)
        if getattr(self, '_shutdown_complete', False):
            event.accept()
            return
        if not self._closing:
            self._closing = True
            self._state_timer.stop()
            if self._prog_timer is not None: self._prog_timer.stop()
            self._save_view_settings()
            self.centralWidget().setEnabled(False)
            self.menuBar().setEnabled(False)
            self.setAcceptDrops(False)
            if self._factory is not None:
                self._factory.closing = True
                if self._factory.c2_ui.worker is not None: self._factory.c2_ui.stop()
            for worker in standard_state.all_workers(self):
                if worker.isRunning(): worker.requestInterruption()
        if any(worker.isRunning() for worker in standard_state.all_workers(self)):
            event.ignore()
            self.statusBar().showMessage('Closing after active native operations finish…')
            if not hasattr(self, '_shutdown_timer'):
                self._shutdown_timer = QTimer(self)
                self._shutdown_timer.timeout.connect(self.close)
                self._shutdown_timer.start(75)
            return
        if hasattr(self, '_shutdown_timer'): self._shutdown_timer.stop()
        if self._factory is not None: self._factory.shutdown()
        if self._viewer is not None:
            self._viewer.removeEventFilter(self)
            self._viewer.shutdown()
        self._shutdown_complete = True
        super().closeEvent(event)

    # ------------------------------------------------------------------
    # View settings dialog
    # ------------------------------------------------------------------

    def _set_mesh_view_maximized(self, enabled: bool) -> None:
        # Keep the camera and model intact; only hide the ribbon and status bar.
        self._ribbon_scroll.setVisible(not enabled and not self._factory_active)
        if self._factory is not None and hasattr(self, '_factory_scroll'):
            self._factory_scroll.setVisible(not enabled and self._factory_active)
        if self._factory_active and self._factory is not None and getattr(self._factory,"sidebars",None) is not None:
            self._factory.sidebars.set_maximized(enabled)
        self.statusBar().setVisible(not enabled)
        self._maximize_mesh_action.setText(
            'Restore Mesh View' if enabled else 'Maximize Mesh View')

    def _open_view_settings(self) -> None:
        dlg = ViewSettingsDialog(self._current_colors, self)
        dlg.colors_changed.connect(self._on_colors_changed)
        if dlg.exec():
            self._current_colors = dlg.colors
            self._save_view_settings()
        # On cancel the dialog restores the original colours live, without saving.

    def _on_colors_changed(self, colors: dict[str, str]) -> None:
        if self._factory is not None and self._factory.scene is not None:
            self._factory.scene.apply_colors(colors)
        if self._viewer is None:
            return
        # Representation-only changes should not rebuild the existing path actors.
        changed = {k for k, v in colors.items() if self._viewer._colors.get(k) != v}
        self._viewer.apply_colors(colors)
        if self._current_routes and changed - {'mesh_display'}:
            self._viewer.show_route(
                self._current_routes,
                show_arrows=self._ribbon.is_show_arrows(),
                show_waypoints=self._viewer._colors.get('show_waypoint_markers', 'true') == 'true',
                collision_ids=self._collision_ids,
            )

    # ------------------------------------------------------------------
    # Sweep direction
    # ------------------------------------------------------------------

    def _on_sweep_changed(self) -> None:
        if self._is_mesh_flow_mode():
            return
        if self._current_routes:
            self._on_generate()

    def _flip_direction(self) -> None:
        if getattr(self, "_factory_active", False):
            return
        self._ribbon.flip_sweep_direction()


    # ------------------------------------------------------------------
    # File loading
    # ------------------------------------------------------------------

    def _populate_standard_context(self, menu):
        if self._factory_active:
            return
        menu.addAction('Load Model', self._open_file).setEnabled(not self._load_worker and not self._worker)
        menu.addSeparator()
        generate = menu.addAction('Generate Path', self._on_generate)
        generate.setEnabled(bool(self._model and self._model.is_loaded and not self._worker and not self._load_worker))
        menu.addAction('Clear Path', self._clear_paths).setEnabled(bool(self._model and self._model.is_loaded and not self._worker and not self._load_worker))
        menu.addSeparator()
        for title, control in (('Show / Hide Connectors', self._ribbon._connectors_check),
                               ('Show / Hide Arrows', self._ribbon._arrows_check)):
            action = menu.addAction(title)
            action.setCheckable(True)
            action.setChecked(control.isChecked())
            action.setEnabled(control.isEnabled())
            action.toggled.connect(control.setChecked)
        menu.addSeparator()

    def _toggle_recent_models(self):
        menu = self._recent_models_menu
        if menu.isVisible():
            menu.hide()
        else:
            bar = self.menuBar()
            menu.popup(bar.mapToGlobal(bar.actionGeometry(bar.actions()[0]).bottomLeft()))

    def _fit_current_workspace(self):
        if self._factory_active:
            self._factory.fit_all()
        elif self._viewer is not None:
            self._viewer.fit_all()

    def _sync_factory_path_menu(self):
        ui = self._factory.c2_ui if self._factory_active and self._factory is not None else None
        for key, action in self._factory_path_actions.items():
            button = (getattr(self._factory, 'path_button' if key=='edit' else 'reset_path_button', None) if ui is not None and key in ('edit','reset') else getattr(ui, key, None))
            if key=='reset' and ui is not None:
                w=self._factory.workspace
                action.setEnabled(not self._factory.busy and any(m.individual_path for m in w.ordered_models() if m.model_id in w.selected_ids))
                continue
            action.setEnabled(button is not None and button.isEnabled()
                              and (key != 'cancel' or not button.isHidden()))

    def _factory_path_command(self, key):
        # Delegate to the existing buttons: no new generation or validation path.
        if not self._factory_active or self._factory is None:
            return
        if key=='reset':
            self._factory.reset_selected_path(); return
        button = self._factory.path_button if key=='edit' else getattr(self._factory.c2_ui, key, None)
        if button is not None and button.isEnabled() and (key != 'cancel' or not button.isHidden()):
            button.click()

    def _export_factory_preview(self, key):
        from app.animation.controller import close_preview
        close_preview(self)
        if self._factory_active and self._factory is not None:
            from app.factory.d_export_ui import run
            run(self._factory, key)

    def _open_factory_settings(self):
        if self._factory_active and self._factory is not None:
            self._factory.configure_factory_settings()

    def _switch_factory(self, enabled):
        from app.animation.controller import close_preview
        close_preview(self)
        if getattr(self, "_closing", False): return
        if enabled == self._factory_active:
            return
        def reset_actions():
            self._factory_mode_action.setChecked(self._factory_active)
            self._standard_mode_action.setChecked(not self._factory_active)
        workers = (self._worker, self._load_worker, self._coll_worker,
                   self._norm_worker, self._import_worker, self._preload_worker,
                   *self._zombie_workers)
        if (self._viewer is None or standard_state.busy(self) or any(w is not None and w.isRunning() for w in workers)
                or (self._factory is not None and self._factory.busy)
                or (self._prog_timer is not None and self._prog_timer.isActive())):
            reset_actions()
            self.statusBar().showMessage('Finish the current operation before switching workspace.')
            return
        if enabled:
            try:
                if self._factory is None:
                    from app.factory.controller import FactoryController
                    self._factory = FactoryController(self, _mesh_dependencies)
                if self._factory.scene is None:
                    scene = self._factory.create_scene()
                    self._viewer_vl.addWidget(self._factory.container, stretch=1)
                    self._factory_scroll = QScrollArea()
                    self._factory_scroll.setWidget(self._factory.ribbon)
                    self._factory_scroll.setWidgetResizable(True)
                    self._factory_scroll.setVerticalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
                    self._factory_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAsNeeded)
                    from app.ui.ribbon import RIBBON_H
                    factory_scrollbar = self._factory_scroll.horizontalScrollBar()
                    def adjust_factory_height(low, high):
                        extra = factory_scrollbar.sizeHint().height() if high > low else 0
                        self._factory_scroll.setFixedHeight(RIBBON_H + 4 + extra)
                    factory_scrollbar.rangeChanged.connect(adjust_factory_height)
                    adjust_factory_height(factory_scrollbar.minimum(), factory_scrollbar.maximum())
                    self._factory_scroll.setFrameShape(QFrame.Shape.NoFrame)
                    self._viewer_vl.insertWidget(0, self._factory_scroll)
            except Exception as exc:
                reset_actions()
                QMessageBox.critical(self, 'Factory Mode', str(exc))
                return
            self._standard_status = self.statusBar().currentMessage()
        self._factory_active = enabled
        self._workspace_mode_menu.setTitle("Factory Mode" if enabled else "Standard Mode")
        self._factory_settings_action.setVisible(enabled)
        self._viewer.setVisible(not enabled)
        self._factory.container.setVisible(enabled)
        self._factory.set_workspace_visible(enabled)
        maximized = self._maximize_mesh_action.isChecked()
        if enabled and getattr(self._factory,"sidebars",None) is not None:
            self._factory.sidebars.set_maximized(maximized)
            self._factory.sidebars.apply(force=True)
        self._ribbon_scroll.setVisible(not enabled and not maximized)
        self._factory_scroll.setVisible(enabled and not maximized)
        self._standard_path_menu.setEnabled(not enabled)
        self._standard_path_menu.menuAction().setVisible(not enabled)
        self._factory_path_menu.menuAction().setVisible(enabled)
        self._standard_export_menu.setEnabled(not enabled)
        self._standard_export_menu.menuAction().setVisible(not enabled)
        self._factory_export_menu.menuAction().setVisible(enabled)
        for menu in (self._standard_path_menu, self._standard_export_menu):
            for action in menu.actions(): action.setEnabled(not enabled)
        self._standard_coverage_report.setEnabled(not enabled)
        if enabled:
            self._factory.refresh()
        else:
            self.statusBar().showMessage(self._standard_status)
        reset_actions()

    def _open_file(self) -> None:
        if self._factory_active:
            self._factory.open_files()
            return
        path, _ = QFileDialog.getOpenFileName(
            self, 'Open Mesh File', '',
            'Mesh Files (*.stl *.obj *.step *.stp);;All Files (*)')
        if path:
            self._load(path)

    _MESH_EXTS = ('.stl', '.obj', '.step', '.stp')

    def dragEnterEvent(self, event: QDragEnterEvent) -> None:
        if event.mimeData().hasUrls():
            if any(u.toLocalFile().lower().endswith(self._MESH_EXTS)
                   for u in event.mimeData().urls()):
                event.acceptProposedAction()

    def dropEvent(self, event: QDropEvent) -> None:
        if self._factory_active:
            paths = [u.toLocalFile() for u in event.mimeData().urls()
                     if u.toLocalFile().lower().endswith(self._MESH_EXTS)]
            self._factory.request_files(paths)
            return
        for url in event.mimeData().urls():
            path = url.toLocalFile()
            if path.lower().endswith(self._MESH_EXTS):
                self._load(path)
                break

    def _load(self, filepath: str) -> None:
        from app.animation.controller import close_preview
        close_preview(self)
        if self._closing: return
        if self._factory_active:
            self._factory.request_files([filepath])
            return
        if self._closing or standard_state.busy(self):
            return
        dlg = _UpAxisDialog(filepath, self)
        if dlg.exec() != QDialog.DialogCode.Accepted:
            return
        if self._closing or self._factory_active or standard_state.busy(self): return
        up_axis = dlg.up_axis()

        self._ribbon.set_model_loaded(False)
        self.statusBar().showMessage(f'Reading {os.path.basename(filepath)}...')

        worker = _LoadWorker(filepath, up_axis, 'AUTO')
        self._start_load_worker(worker)

    def _start_load_worker(self,worker):
        self._ribbon.source_units.setEnabled(False)
        queued = Qt.ConnectionType.QueuedConnection
        worker.cancelled.connect(self._load_cancelled_slot, queued)
        worker.progress.connect(self._load_progress_slot, queued)
        worker.finished.connect(self._load_ready_slot, queued)
        worker.error.connect(self._load_error_slot, queued)
        self._load_worker = worker
        try: worker.start()
        except Exception as exc: self._on_load_error(str(exc))

    def _load_cancelled_slot(self):
        if self.sender() is self._load_worker and not self._closing:
            self._on_load_cancelled()

    def _load_progress_slot(self, message):
        if self.sender() is self._load_worker and not self._closing:
            self.statusBar().showMessage(message)

    def _load_ready_slot(self, model):
        if self.sender() is self._load_worker and not self._closing:
            self._on_load_ready(model)

    def _load_error_slot(self, message):
        if self.sender() is self._load_worker and not self._closing:
            self._on_load_error(message)

    def _present_standard_source_unit(self):
        model=self._model
        data=model.data if model is not None and model.is_loaded else None
        self._ribbon.source_units.setEnabled(True)
        self._ribbon.source_units.present(getattr(data,'unit_resolution',None),data,
            not (self._load_worker or self._worker),getattr(data,'source_unit',None))

    def _change_standard_source_unit(self,requested):
        if self._factory_active or self._closing or self._model is None or standard_state.busy(self):
            self._present_standard_source_unit();return
        data=self._model.data
        from app.factory.unit_detector import existing_unit_evidence,resolve_import_unit
        try:
            evidence=existing_unit_evidence(getattr(data,'unit_resolution',None),data.source_unit,data.trimesh_mesh.vertices)
            resolution=resolve_import_unit(evidence,requested)
        except ValueError as exc:
            self._present_standard_source_unit();self.statusBar().showMessage(str(exc));return
        previous=getattr(data,'unit_resolution',None)
        if resolution.unit==data.source_unit:
            # Metadata-only source-unit changes do not change geometry or paths.
            if previous!=resolution:
                data.unit_resolution=resolution;data.unit_evidence=evidence
            self._present_standard_source_unit()
            self.statusBar().showMessage(f'Source unit: {resolution.unit} ({resolution.status}); physical scale unchanged.',7000)
            return
        self._ribbon.set_model_loaded(False)
        self._ribbon.source_units.present(previous,data,False,data.source_unit,pending=requested)
        self.statusBar().showMessage(f'Updating source scale: {data.source_unit} → {resolution.unit}…')
        self._start_load_worker(_LoadWorker(data.source_path,data.up_axis,requested,previous_data=data))

    def _on_load_cancelled(self):
        if getattr(self,'_closing',False):return
        if self._load_worker is not None:
            self._load_worker.wait();self._load_worker.deleteLater();self._load_worker=None
        self._ribbon.set_model_loaded(bool(self._model and self._model.is_loaded))
        self._ribbon.set_path_exists(bool(self._current_routes))
        self._present_standard_source_unit()
        self.statusBar().showMessage('Import cancelled; previous geometry retained.')

    def _on_load_ready(self, model) -> None:
        if getattr(self, "_closing", False): return
        if self._load_worker:
            self._load_worker.wait()
            self._load_worker.deleteLater()
            self._load_worker = None
        self._clear_paths()
        self._current_routes=[]
        if not getattr(model.data,'unit_rescale',False):
            self._selected_regions.clear()
            for region in ('TOP','BOTTOM','FRONT','REAR','LEFT','RIGHT'):
                self._ribbon.set_region_checked(region,False)
        self._model = model
        if self._viewer is None:
            return  # viewer still initialising; _create_viewer will call _apply_loaded_model
        self._apply_loaded_model()

    def _apply_loaded_model(self) -> None:
        """Apply self._model to the viewer and ribbon. Both must be ready."""
        model = self._model
        n_faces = len(model.data.trimesh_mesh.faces)
        from time import perf_counter
        started = perf_counter()
        self._viewer.load_mesh(model.data)
        _STARTUP_LOG.info("Mesh viewer upload: %.3fs", perf_counter()-started)
        print(f"SmartGrid initial viewer upload: {perf_counter()-started:.3f}s", flush=True)
        self._viewer.enable_bbox_clicking(self._on_bbox_region_clicked)
        if getattr(model.data,'unit_rescale',False):
            for region in self._selected_regions:
                self._viewer.highlight_bbox_region(region,True,negative=self._is_mesh_flow_mode())
                self._ribbon.set_region_checked(region,True)

        self._ribbon.set_model_loaded(True)
        if not getattr(model.data,'unit_rescale',False):
            self._ribbon.set_standoff_from_profile(get_active_profile())
        self._ribbon.set_path_exists(False)
        self._ribbon.set_select_mode(False)
        self._viewer.set_select_mode(False)
        self._ribbon.update_mesh_stats(n_faces)

        self._ribbon.clear_stats()
        self._viewer.show_stats_text([
            'MESH',
            f'Triangles  {n_faces:,}',
        ])

        source_unit=getattr(model.data,'source_unit','mm')
        if not getattr(model.data,'unit_rescale',False):self._ribbon.set_unit('mm')
        self._present_standard_source_unit()
        resolution=getattr(model.data,'unit_resolution',None)
        verification=resolution.status if resolution is not None else 'Manual'
        self.statusBar().showMessage(
            f'Loaded: {os.path.basename(model.data.source_path)}'
            f'  |  {n_faces:,} triangles  |  Source: {source_unit} → mm ({verification})'
            f'  |  Dimensions: '+ ' × '.join(f'{v:.5g}' for v in model.data.bbox_extents)+' mm'
            f'  —  click a bounding box face to select a region.'
        )
        try:
            self._recent_models_menu.record(model.data.source_path)
        except Exception:
            _STARTUP_LOG.exception('Could not save recent model history')

    def _on_load_error(self, message: str) -> None:
        if getattr(self, "_closing", False): return
        replacing=getattr(self._load_worker,'_previous_data',None) is not None
        if self._load_worker:
            self._load_worker.wait()
            self._load_worker.deleteLater()
            self._load_worker = None
        self._ribbon.set_model_loaded(bool(self._model and self._model.is_loaded))
        self._ribbon.set_path_exists(bool(self._current_routes))
        self._present_standard_source_unit()
        if replacing:self.statusBar().showMessage('Source unit unchanged: '+message.splitlines()[0],10000)
        else:
            QMessageBox.critical(self, 'Load error', message)
            self.statusBar().showMessage('Load failed.')

    # ------------------------------------------------------------------
    # Bbox region selection
    # ------------------------------------------------------------------

    def _on_path_mode_changed(self) -> None:
        if self._closing or self._factory_active:
            return
        target = self._ribbon.get_path_target()
        previous = getattr(self, '_last_params', None)
        names = {'bbox': 'Boundary Box', 'adaptive': 'Adaptive',
                 'conform': 'Conform', 'mesh_flow': 'Mesh Flow'}
        if previous is not None and previous.path_mode != names.get(target):
            if not self._worker and not self._load_worker:
                self._clear_paths()
            else:
                self._invalidate_standard_if_changed()
        if self._viewer is not None:
            self._viewer.restore_base_mesh()
        self._auto_set_direction()
        self._sync_standard_export_controls()

    def _auto_set_direction(self) -> None:
        """Set H/V radio without locking (direction locking was Mesh Surface-only)."""
        self._ribbon.set_direction_enabled(not self._is_mesh_flow_mode())
        if self._viewer is not None:
            for region in self._selected_regions:
                self._viewer.highlight_bbox_region(region, True, negative=self._is_mesh_flow_mode())

    def _is_mesh_flow_mode(self) -> bool:
        return self._ribbon.get_path_target() == 'mesh_flow'

    def _region_selection_status(self) -> str:
        """Mesh Flow's selection is inverted (clicked = excluded), so the status
        bar must say so — everywhere else it's a normal inclusive selection."""
        n = len(self._selected_regions)
        verb, empty_msg = (
            ('excluded', 'No exclusions: Generate all eligible sides, or click a face to exclude it.')
            if self._is_mesh_flow_mode() else
            ('selected', 'Click a bounding box face to select it.')
        )
        if not n:
            return empty_msg
        return f'{n} region(s) {verb}: {", ".join(sorted(self._selected_regions))}'

    def _on_bbox_region_clicked(self, region: str) -> None:
        if self._viewer is None:
            return
        negative = self._is_mesh_flow_mode()
        if region in self._selected_regions:
            self._selected_regions.discard(region)
            self._viewer.highlight_bbox_region(region, False)
            self._ribbon.set_region_checked(region, False)
        else:
            self._selected_regions.add(region)
            self._viewer.highlight_bbox_region(region, True, negative=negative)
            self._ribbon.set_region_checked(region, True)
        self.statusBar().showMessage(self._region_selection_status())
        self._auto_set_direction()
        self._update_grid()
        self._invalidate_standard_if_changed()

    def _on_region_shortcut(self, region_id: str, checked: bool) -> None:
        if self._model is None or self._model.data is None:
            return
        if self._viewer is None:
            return
        if checked:
            self._selected_regions.add(region_id)
        else:
            self._selected_regions.discard(region_id)
        self._viewer.highlight_bbox_region(region_id, checked, negative=self._is_mesh_flow_mode())
        self.statusBar().showMessage(self._region_selection_status())
        self._auto_set_direction()
        self._update_grid()
        self._invalidate_standard_if_changed()

    # ------------------------------------------------------------------
    # Path generation
    # ------------------------------------------------------------------

    def _build_params(self, path_target: str, spray_mm: float) -> GenerationParams:
        """Snapshot all UI settings into a GenerationParams for export metadata."""
        mode = {
            'bbox':      'Boundary Box',
            'adaptive':  'Adaptive',
            'conform':   'Conform',
            'mesh_flow': 'Mesh Flow',
        }[path_target]

        up_labels = {0: 'X', 1: 'Y', 2: 'Z'}
        src = ''
        if self._model.data is not None and self._model.data.source_path:
            src = os.path.basename(self._model.data.source_path)

        return GenerationParams(
            source_file         = src,
            path_mode           = mode,
            regions             = sorted(_ALL_REGIONS - self._selected_regions) if path_target == "mesh_flow" else sorted(self._selected_regions),
            up_axis             = up_labels.get(self._model.data.up_axis, '?'),
            spray_width_mm      = round(spray_mm, 4),
            standoff_mm         = round(self._ribbon.get_standoff_mm(), 4),
            waypoint_spacing_mm = 0.0,
            direction           = 'automatic' if path_target == 'mesh_flow' else self._ribbon.get_direction(),
            sweep               = 'automatic' if path_target == 'mesh_flow' else ('CCW' if self._ribbon.is_direction_flipped() else 'CW'),
            paint_speed_mmpm    = spray_speed_mmpm(get_active_profile()),  # neutral generation metadata
        )

    def _on_generate(self) -> None:
        from time import perf_counter
        clicked_at = perf_counter()
        from app.animation.controller import close_preview
        close_preview(self)
        if getattr(self, "_factory_active", False):
            return
        if self._model is None or not self._model.is_loaded:
            return
        if self._closing or standard_state.busy(self) or self._viewer is None:  # no concurrent model replacement
            return
        if self._prog_timer:
            self._prog_timer.stop()
            self._prog_timer.deleteLater()
            self._prog_timer = None
        spray_mm    = self._ribbon.get_spray_width_mm()
        path_target = self._ribbon.get_path_target()
        if path_target == 'mesh_flow' and self._ribbon.get_standoff_mm() <= 0:
            QMessageBox.warning(self, 'Invalid standoff', 'Set a positive Mesh Flow spray standoff.')
            return
        if path_target == 'mesh_flow':
            if self._selected_regions == _ALL_REGIONS:
                QMessageBox.warning(self, 'Nothing to generate', 'All faces excluded. Clear at least one exclusion.')
                return
        elif not self._selected_regions:
            QMessageBox.warning(self, 'Nothing to generate', 'Select at least one paintable region.')
            return
        self._clear_paths()
        self._generation_started_at = clicked_at
        self._last_params = self._build_params(path_target, spray_mm)
        self._route_generation_key = standard_state.generation_key(self, get_active_profile())
        self._clearance_failed = False
        self._clearance_status = standard_state.CheckStatus.NOT_REQUIRED
        try:
            if path_target == 'bbox':
                self._generate_bbox(spray_mm)
            elif path_target == 'adaptive':
                self._generate_face_grid_flat(spray_mm)
            elif path_target == 'conform':
                self._generate_face_grid_mesh(spray_mm)
            else:
                self._generate_mesh_flow(spray_mm)
        except Exception as exc:
            self._on_route_error(f"{type(exc).__name__}: {exc}")


    def _generate_bbox(self, spray_mm: float) -> None:
        if not self._selected_regions:
            QMessageBox.warning(self, 'No selection',
                'Click a bounding box face to select it, then generate.')
            return
        from app.path import bbox_generator as _bbox_gen
        bounds    = self._model.data.pyvista_mesh.bounds
        up        = self._model.data.up_axis
        direction = self._ribbon.get_direction()
        v_mm      = self._ribbon.get_v_width_mm() or spray_mm
        offset    = 1 if self._ribbon.is_direction_flipped() else 0
        wpt_mm    = 0.0
        routes: list[PaintRoute] = []
        for region in sorted(self._selected_regions):
            try:
                standoff = self._ribbon.get_standoff_mm()
                if direction in ('horizontal', 'both'):
                    routes.append(_bbox_gen.generate_bbox_route(
                        region, bounds, spray_mm, up,
                        direction='horizontal', direction_offset=offset,
                        waypoint_spacing_mm=wpt_mm, standoff_mm=standoff))
                if direction in ('vertical', 'both'):
                    routes.append(_bbox_gen.generate_bbox_route(
                        region, bounds, v_mm, up,
                        direction='vertical', direction_offset=offset,
                        waypoint_spacing_mm=wpt_mm, standoff_mm=standoff))
            except Exception as exc:
                QMessageBox.critical(self, 'Generation error',
                    f'{type(exc).__name__}: {exc}\n{traceback.format_exc()}')
                return
        self._face_grid_planes_cache = None
        self._adaptive_grid_cache    = None
        self._viewer.clear_face_grid_planes()
        self._viewer.show_bbox(True)
        self._on_route_ready(routes)

    def _generate_face_grid_flat(self, spray_mm: float) -> None:
        """Adaptive: H×V intersection-grid passes (background worker)."""
        if not self._selected_regions:
            QMessageBox.warning(self, 'No selection',
                'Select a face region first, then generate.')
            return
        from app.path import face_grid_generator as _fg_gen
        data     = self._model.data
        mesh     = data.trimesh_mesh
        up       = data.up_axis
        offset   = 1 if self._ribbon.is_direction_flipped() else 0
        wpt_mm   = 0.0
        standoff = self._ribbon.get_standoff_mm()
        direction = self._ribbon.get_direction()

        selected_names = tuple(sorted(self._selected_regions))
        pairs = [(r,None) for r in selected_names]
        if not pairs:
            QMessageBox.warning(self, 'No faces', 'Selected regions have no classified faces.')
            return

        class _AdaptiveWorker(QThread):
            finished = Signal(object)   # list of (route, grid_pts, ref_corners)
            error    = Signal(str)
            def __init__(self, pairs, mesh, up, spray_mm, offset, wpt_mm, standoff, direction):
                super().__init__()
                self._pairs, self._mesh = pairs, mesh
                self._up, self._spray = up, spray_mm
                self._offset, self._wpt = offset, wpt_mm
                self._standoff, self._direction = standoff, direction
            def run(self):
                try:
                    from time import perf_counter
                    started=perf_counter()
                    results = []
                    pairs=self._pairs
                    from app.path.generation_service import generate_adaptive
                    results, _ = generate_adaptive(self._mesh,self._up,[r for r,_ in pairs],
                        self._spray,self._offset,self._wpt,self._standoff,self._direction,
                        cancel=self.isInterruptionRequested)
                    print(f"Adaptive generation: {perf_counter()-started:.3f}s", flush=True)
                    self.finished.emit(results)
                except Exception as exc:
                    import traceback as _tb
                    self.error.emit(f'{type(exc).__name__}: {exc}\n{_tb.format_exc()}')

        worker = _AdaptiveWorker(pairs, mesh, up, spray_mm, offset, wpt_mm, standoff, direction)
        worker.finished.connect(self._on_adaptive_done, Qt.ConnectionType.QueuedConnection)
        worker.error.connect(self._generation_error_slot, Qt.ConnectionType.QueuedConnection)
        self._viewer.show_bbox(False)
        self._ribbon.set_generating(True)
        self.statusBar().showMessage('Generating adaptive paths…')
        self._worker = worker
        worker.start()

    def _generate_face_grid_mesh(self, spray_mm: float) -> None:
        """Generate local-normal Conform from mesh slices."""
        if not self._selected_regions:
            QMessageBox.warning(self, 'No selection',
                'Select a face region first, then generate.')
            return
        from app.path import face_grid_generator as _fg_gen
        data     = self._model.data
        mesh     = data.trimesh_mesh
        up       = data.up_axis
        standoff = self._ribbon.get_standoff_mm()
        offset   = 1 if self._ribbon.is_direction_flipped() else 0
        wpt_mm   = 0.0

        from app.path.generation_service import region_pairs
        try:
            pairs, _ = region_pairs(mesh,up,self._selected_regions)
        except ValueError as exc:
            QMessageBox.warning(self, 'No faces', str(exc))
            return

        # Build ref/spray plane corners for each selected region
        plane_pairs = []
        for i, (region, faces) in enumerate(pairs):
            rc = _fg_gen.get_face_grid_plane_corners(
                region, faces, mesh, up,
                standoff_mm=0.0,
            ) if i == 0 else None
            sc = _fg_gen.get_face_grid_plane_corners(
                region, faces, mesh, up,
                standoff_mm=standoff,
            )
            plane_pairs.append((rc, sc))

        self._face_grid_planes_cache = (plane_pairs, spray_mm * 0.85)
        self._adaptive_grid_cache    = None
        show_grid = self._ribbon.is_show_grid()
        for i, (rc, sc) in enumerate(plane_pairs):
            self._viewer.show_face_grid_planes(
                rc, sc,
                step_spacing=spray_mm,
                show_grid=show_grid,
                clear=(i == 0),
                suffix=f'_{i}' if i > 0 else '',
            )
        self._viewer.show_bbox(False)

        self._ribbon.set_generating(True)
        self.statusBar().showMessage('Generating conform paths…')

        profile = get_active_profile()
        max_angle = profile.max_orientation_change_deg if profile else 15.0

        class _ConformWorker(QThread):
            finished = Signal(object)
            error    = Signal(str)
            def __init__(self, pairs, mesh, up, spray_mm, standoff_mm, offset, wpt_mm, direction):
                super().__init__()
                self._pairs, self._mesh = pairs, mesh
                self._up, self._spray = up, spray_mm
                self._standoff, self._offset, self._wpt = standoff_mm, offset, wpt_mm
                self._direction = direction
            def run(self):
                try:
                    from time import perf_counter
                    started = perf_counter()
                    routes = []
                    from app.path.generation_service import generate_conform
                    routes=generate_conform(self._mesh,self._up,self._pairs,self._spray,self._offset,
                        self._wpt,self._standoff,self._direction,max_angle,profile=profile,
                        cancel=self.isInterruptionRequested)
                    print(f"Conform generation: {perf_counter()-started:.3f}s", flush=True)
                    print(f"Conform parameters: up_axis={self._up}; pitch={self._spray:g} mm; standoff={self._standoff:g} mm; direction={self._direction}; sweep_offset={self._offset}; max_orientation_change={max_angle:g} deg", flush=True)
                    for r in routes:
                        print(f"Conform {r.region_id}: {len(r.passes)} passes, {getattr(r, '_conform_rejected_chains', 0)} rejected chains; diagnostics={getattr(r, '_conform_diagnostics', {})}", flush=True)
                    from app.path.generation_service import merge_conform
                    from app.path.collision import detect_overlaps, check_orientation
                    merged,summary=merge_conform(routes)
                    flags=detect_overlaps([merged])
                    if profile: flags.update(check_orientation([merged],profile))
                    print(f"Conform generation and merge: {perf_counter()-started:.3f}s",flush=True)
                    self.finished.emit((merged,summary,flags))
                except Exception as exc:
                    import traceback as _tb
                    self.error.emit(f'{type(exc).__name__}: {exc}\n{_tb.format_exc()}')

        worker = _ConformWorker(pairs, mesh, up, spray_mm, standoff, offset, wpt_mm,
                                self._ribbon.get_direction())
        worker.finished.connect(self._on_conform_done, Qt.ConnectionType.QueuedConnection)
        worker.error.connect(self._generation_error_slot, Qt.ConnectionType.QueuedConnection)
        self._worker = worker
        worker.start()

    def _on_adaptive_done(self, results):
        if getattr(self, "_closing", False): return
        if self.sender() is not self._worker: return
        if not standard_state.current_generation(self, get_active_profile()):
            self._on_route_error('Generation inputs changed; result discarded.')
            return
        spray_mm = self._last_params.spray_width_mm
        self._viewer.show_bbox(False)
        routes   = [r for r, _, _ in results]
        # Keep raw samples for the grid only; waypoint dots must be actual passes.
        adaptive = [(rc, gp, np.vstack([p.points for p in r.passes]) if r.passes else np.empty((0, 3)))
                    for r, gp, rc in results]
        from app.path.generation_service import merge_adaptive
        try: routes=merge_adaptive(routes)
        except (ValueError, TypeError) as exc:
            self._on_route_error(str(exc)); return
        self._on_route_ready(routes)
        if not self._current_routes: return
        self._face_grid_planes_cache = None
        self._adaptive_grid_cache    = (adaptive, spray_mm)
        show_grid = self._ribbon.is_show_grid()
        for i, (rc, gp, route_points) in enumerate(adaptive):
            self._viewer.show_adaptive_grid(
                rc, gp, route_points=route_points,
                show_grid=show_grid,
                clear=(i == 0),
                suffix=f'_{i}' if i > 0 else '',
            )
        self._ribbon.set_generating(False)


    def _on_conform_done(self, routes):
        if getattr(self, "_closing", False): return
        if self.sender() is not self._worker: return
        if not standard_state.current_generation(self, get_active_profile()):
            self._on_route_error('Generation inputs changed; result discarded.')
            return
        from app.path.generation_service import merge_conform
        try:
            if isinstance(routes,tuple) and len(routes)==3:
                merged,summary,flags=routes
            else:
                merged,summary=merge_conform(routes)
                flags=None
        except ValueError as exc:
            self._on_route_error(str(exc)); return
        empty=summary['empty_regions']
        self._on_route_ready([merged], precomputed_flags=flags)
        if not self._current_routes: return
        if summary['review_required']:
            print(f'Conform candidate diagnostics: {summary}. Inspect coverage and clearance before use.', flush=True)
            bar=self.statusBar()
            bar.showMessage(bar.currentMessage()+' | Coverage limitations: see Help > Coverage Report.')
        if empty:
            QMessageBox.warning(self, 'Conform coverage limitations',
                f'No eligible spray passes for: {", ".join(empty)}. Inspect coverage and connector clearance before use.')


    def _generate_mesh_flow(self, spray_mm: float) -> None:
        """Mesh Flow (Phase 3, beta — see convertmdfiles' Mesh Flow implementation
        plan). Selection is INVERTED relative to Boundary Box/Adaptive/Conform: the
        face(s) the user clicks are excluded (e.g. a hanger/mount point), and
        generation runs on the complement — every other region, merged into one
        path by _on_route_ready's existing merge_routes call. Regions the region
        manager rejects, or that produce zero passes, are reported by
        _on_mesh_flow_route_ready rather than silently dropped."""
        if self._ribbon.get_standoff_mm() <= 0:
            QMessageBox.warning(self, 'Invalid standoff', 'Mesh Flow requires a positive spray standoff. Set it before generating.')
            return
        positive_regions = sorted(_ALL_REGIONS - self._selected_regions)
        if not positive_regions:
            QMessageBox.warning(self, 'Nothing to generate',
                'All regions are excluded — nothing remains to generate a path on.')
            return
        wpt_mm = 0.0
        self._ribbon.set_generating(True)
        self.statusBar().showMessage('Generating Mesh Flow paths…')
        worker = _MeshFlowWorker(
            self._model.data, positive_regions, spray_mm,
            waypoint_spacing_mm=wpt_mm,
            standoff_mm=self._ribbon.get_standoff_mm(),
        )
        self._face_grid_planes_cache = None
        self._adaptive_grid_cache    = None
        self._viewer.clear_face_grid_planes()
        self._viewer.show_bbox(True)
        worker.finished.connect(self._accept_mesh_flow_result, Qt.ConnectionType.QueuedConnection)
        worker.error.connect(self._generation_error_slot, Qt.ConnectionType.QueuedConnection)
        self._worker = worker
        worker.start()

    def _accept_mesh_flow_result(self, result):
        if self._closing or self.sender() is not self._worker: return
        if not standard_state.current_generation(self, get_active_profile()):
            self._on_route_error('Generation inputs changed; result discarded.')
            return
        self._on_mesh_flow_route_ready(result)

    def _on_mesh_flow_route_ready(self, result: tuple[list[PaintRoute], list[str]]) -> None:
        """Mesh Flow's own completion slot: reports regions the worker dropped
        (no faces classified, or zero passes generated) — invisible to
        _on_route_ready's own empty_regions check once merge_routes has already
        collapsed multiple regions into one — then defers to the normal shared
        completion path for everything else (merge/stats/collision)."""
        if getattr(self, "_closing", False): return
        routes, dropped = result
        self._on_route_ready(routes)
        if dropped:
            QMessageBox.warning(
                self, 'Some regions were skipped',
                'These regions produced no path and were skipped:\n  '
                + ', '.join(sorted(dropped))
                + '\n\nLikely too little surface area was classified into them on this geometry.',
            )

    @staticmethod
    def _truncate_routes(routes, n: int):
        remaining = n
        out = []
        for r in routes:
            if remaining <= 0:
                break
            sliced = r.passes[:remaining]
            remaining -= len(sliced)
            out.append(_dc_replace(r, passes=sliced, total_passes=len(sliced)))
        return out

    def _prog_tick(self, routes, total: int, is_face_grid: bool = False) -> None:
        if self._closing or self._prog_timer is None or routes is not self._current_routes: return
        if self._prog_idx > total:
            if self._prog_timer:
                self._prog_timer.stop()
                self._prog_timer = None
            self._viewer.show_route(
                routes,
                show_arrows=self._ribbon.is_show_arrows(),
                show_waypoints=self._viewer._colors.get('show_waypoint_markers', 'true') == 'true',
                collision_ids=self._collision_ids,
            )
            total_conns = sum(len(r.connections) for r in routes)
            self.statusBar().showMessage(
                f'Path generation complete  —  {total} passes, {total_conns} connections.'
                + ('' if is_face_grid else '  Checking collisions…'))
            return
        partial = self._truncate_routes(routes, self._prog_idx)
        self._viewer.show_route(partial, show_arrows=False,
                                show_waypoints=False, collision_ids={})
        self.statusBar().showMessage(
            f'Generating… pass {self._prog_idx} / {total}')
        self._prog_idx += 1

    def _on_route_ready(self, routes: list[PaintRoute], *, precomputed_flags=None) -> None:
        if getattr(self, "_closing", False): return
        if not standard_state.current_generation(self, get_active_profile()):
            self._on_route_error('Generation inputs changed; result discarded.')
            return
        if not any(r.passes for r in routes):
            self._on_route_error('No eligible spray passes generated.')
            return
        self._publishing_route = True
        try:
            self._ribbon.set_generating(False)
            if self._worker:
                try:
                    self._worker.finished.disconnect()
                    self._worker.error.disconnect()
                except RuntimeError:
                    pass
                standard_state.retire(self, "_worker")
            if len(routes) > 1:
                from app.path import bbox_generator as _bbox_gen
                routes = [_bbox_gen.merge_routes(routes)]
            self._current_routes  = routes
            if self._last_params is not None and self._last_params.path_mode in ('Adaptive','Conform') and routes:
                params = self._last_params
                arrays=[np.asarray(self._model.get_region_faces(r),dtype=int) for r in params.regions]
                ids=np.unique(np.concatenate(arrays)) if arrays else np.empty(0,dtype=int)
                label=params.path_mode
                self._coverage_context=(self._model.data.trimesh_mesh,ids,params.standoff_mm,params.spray_width_mm,label,tuple(params.regions),self._model.data.up_axis)
                if self._coverage_action.isChecked(): self._show_coverage(True)
            if routes and getattr(routes[0], '_meshflow_selected_faces', None) is not None and self._last_params is not None:
                params=self._last_params
                self._coverage_context=(self._model.data.trimesh_mesh,routes[0]._meshflow_selected_faces,
                    float(routes[0]._meshflow_nominal_standoff),params.spray_width_mm,'Mesh Flow',
                    tuple(params.regions),self._model.data.up_axis)
                if self._coverage_action.isChecked(): self._show_coverage(True)
            from app.path.collision import detect_overlaps, check_orientation
            is_mf = any(getattr(r, "_meshflow_pass_faces", None) is not None for r in routes)
            self._collision_ids = (dict(precomputed_flags) if precomputed_flags is not None else ({} if is_mf else detect_overlaps(routes)))
            profile = get_active_profile()
            if profile and precomputed_flags is None:
                self._collision_ids.update(check_orientation(routes, profile))
            if is_mf:
                self.statusBar().showMessage("Mesh Flow preview: full robot validation pending.")

            # Render complete route once; no repeated empty scene frames.
            if self._prog_timer:
                self._prog_timer.stop()
                self._prog_timer.deleteLater()
                self._prog_timer = None
            from time import perf_counter
            render_start = perf_counter()
            self._viewer.show_route(routes, show_arrows=self._ribbon.is_show_arrows(),
                                    show_waypoints=self._viewer._colors.get('show_waypoint_markers', 'true') == 'true',
                                    collision_ids=self._collision_ids)
            render_seconds = perf_counter()-render_start
            started = getattr(self, "_generation_started_at", None)
            self._generation_elapsed = None if started is None else perf_counter()-started
            self._generation_started_at = None
            print(f"SmartGrid route display: {render_seconds:.3f}s", flush=True)
            self.statusBar().showMessage(f'Path complete: {sum(len(r.passes) for r in routes)} passes; {len(self._collision_ids)} validation flags.')
            self._ribbon.update_route_stats(routes, self._ribbon.current_unit)
            self._ribbon.set_path_exists(bool(routes))
            from app.path.path_model import UNIT_TO_MM
            unit    = self._ribbon.current_unit
            factor  = UNIT_TO_MM.get(unit, 1.0)
            total_passes = sum(r.total_passes for r in routes)
            total_conns  = sum(len(r.connections) for r in routes)
            total_mm     = sum(r.total_length_mm for r in routes)
            spacing_mm   = routes[0].spacing_mm if routes else 0.0
            n_faces = len(self._model.data.trimesh_mesh.faces)
            self._viewer.show_stats_text([
                'MESH',
                f'Triangles  {n_faces:,}',
                '',
                'PATH',
                f'Passes       {total_passes}',
                f'Connections  {total_conns}',
                f'Length       {total_mm / factor:.2f} {unit}',
                f'Spacing      {spacing_mm / factor:.2f} {unit}',
            ])
            is_face_grid = (self._last_params is not None and
                            self._last_params.path_mode in ('Adaptive', 'Conform'))
            # final status message emitted by _prog_tick when animation finishes
            self._update_grid()
            if is_mf:
                diag = getattr(routes[0], '_meshflow_diagnostics', {})
                elapsed = diag.get('total_seconds', 0.0)
                rejected = diag.get('rejected_intervals', 0)
                self.statusBar().showMessage(f"Mesh Flow preview: {elapsed:.2f}s planning, {render_seconds:.2f}s display; {rejected} rejected intervals; geometry check pending.")

            # Sparse surface-following trajectories need segment checks, not just knot checks.
            automatic = (is_face_grid and self._last_params.standoff_mm>0)
            if routes and self._model and self._model.data and (not is_face_grid or automatic):
                if automatic:
                    self.statusBar().showMessage('Path complete; automatic segment clearance check pending.')
                if self._coll_worker:
                    try:
                        self._coll_worker.finished.disconnect()
                        self._coll_worker.error.disconnect()
                    except RuntimeError:
                        pass
                    self._zombie_workers.append(self._coll_worker)  # keep alive until thread finishes
                    self._coll_worker = None
                self._clearance_status = standard_state.CheckStatus.PENDING
                self._coll_worker = _CollisionWorker(
                    routes, self._model.data.trimesh_mesh,
                    float(getattr(routes[0], '_meshflow_nominal_standoff', self._last_params.standoff_mm if self._last_params else self._ribbon.get_standoff_mm())), automatic=automatic)
                self._coll_worker.finished.connect(self._on_collision_ready)
                self._coll_worker.error.connect(self._on_collision_error)
                self._coll_worker.start()
        except Exception as exc:
            self._on_route_error(f'{type(exc).__name__}: {exc}')
        finally:
            self._publishing_route = False
            self._sync_standard_export_controls()


    def _on_collision_ready(self, result) -> None:
        if getattr(self, "_closing", False): return
        if self.sender() is not getattr(self, "_coll_worker", None):
            return
        standard_state.reap(self)
        collision_ids, suggested, collision_seconds = result
        if self._coll_worker:
            standard_state.retire(self, "_coll_worker")
        if not standard_state.current_generation(self, get_active_profile()): return
        # Merge: collision/near_miss take priority; keep existing overlap flags
        self._collision_ids = {**self._collision_ids, **collision_ids}
        if self._current_routes and self._collision_ids:
            self._viewer.show_route(
                self._current_routes,
                show_arrows=self._ribbon.is_show_arrows(),
                show_waypoints=self._viewer._colors.get('show_waypoint_markers', 'true') == 'true',
                collision_ids=self._collision_ids,
            )
        n_coll = sum(1 for v in collision_ids.values() if v == 'collision')
        n_near = sum(1 for v in collision_ids.values() if v == 'near_miss')
        self._clearance_status = standard_state.CheckStatus.FLAGGED if n_coll or n_near else standard_state.CheckStatus.PASSED
        total_passes = sum(r.total_passes for r in self._current_routes)
        total_conns  = sum(len(r.connections) for r in self._current_routes)
        is_mf = any(getattr(r,'_meshflow_diagnostics',None) is not None for r in self._current_routes)
        if n_coll or n_near:
            coll_suffix = f'  ⚠ {n_coll} collision flag(s), {n_near} near-miss flag(s)'
            if not is_mf and not (self._last_params and self._last_params.path_mode in ('Adaptive','Conform')):
                coll_suffix += f' | Suggested standoff: {suggested:.0f} mm'
        else:
            coll_suffix = '  Geometry check found no flags (not robot validation)'
        diag = getattr(self._current_routes[0], '_meshflow_diagnostics', {}) if self._current_routes else {}
        timing = (f" | Plan {diag.get('total_seconds', 0.0):.2f}s; rejected intervals: {diag.get('rejected_intervals', 0)}"
                  if diag else '')
        conform_summary=getattr(self._current_routes[0], '_conform_generation_summary', {}) if self._current_routes else {}
        coverage_note=' | Coverage limitations: see Help > Coverage Report.' if conform_summary.get('review_required') else ''
        self.statusBar().showMessage(
            f'Path generation complete: {total_passes} passes, {total_conns} connections.{coll_suffix}'
            + f' | Check {collision_seconds:.2f}s | Flags: {len(self._collision_ids)}' + timing + coverage_note)

    def _on_collision_error(self, msg: str) -> None:
        if getattr(self, "_closing", False): return
        if self.sender() is not getattr(self, "_coll_worker", None):
            return
        standard_state.reap(self)
        if self._coll_worker:
            standard_state.retire(self, "_coll_worker")
        if not standard_state.current_generation(self, get_active_profile()): return
        total_passes = sum(r.total_passes for r in self._current_routes) if self._current_routes else 0
        total_conns  = sum(len(r.connections) for r in self._current_routes) if self._current_routes else 0
        self.statusBar().showMessage(
            f'Path generation complete  —  {total_passes} passes, {total_conns} connections.'
            '  ⚠ Collision check failed (see details).')
        self._clearance_failed = True
        self._clearance_status = standard_state.CheckStatus.FAILED
        print(f'SmartGrid collision check failed: {msg}', flush=True)
        QMessageBox.warning(self, 'Collision check failed',
            'The collision check could not complete — the path has been generated '
            'but collisions have not been verified.\n\n'
            f'Reason: {msg.splitlines()[0]}')

    def _refresh_route_display(self) -> None:
        if self._closing or self._viewer is None or not self._current_routes:
            return
        needs_normals = (
            self._ribbon.is_show_arrows()
            and self._model is not None
            and any(
                p.normals is None
                for route in self._current_routes
                for p in route.passes
            )
        )
        if needs_normals and self._norm_worker is None and standard_state.current_generation(self, get_active_profile()) and standard_state.busy(self):
            self._norm_pending=True
        if needs_normals and self._norm_worker is None and standard_state.current_generation(self, get_active_profile()) and not standard_state.busy(self):
            self.statusBar().showMessage('Computing orientations…')
            self._norm_worker = _NormalsWorker(
                self._current_routes, self._model.data.trimesh_mesh)
            self._norm_worker.done.connect(self._on_normals_ready, Qt.ConnectionType.QueuedConnection)
            self._norm_worker.error.connect(self._on_normals_error, Qt.ConnectionType.QueuedConnection)
            self._norm_worker.start()
            return   # redraw triggered by _on_normals_ready
        self._viewer.show_route(
            self._current_routes,
            show_arrows=self._ribbon.is_show_arrows(),
            show_waypoints=self._viewer._colors.get('show_waypoint_markers', 'true') == 'true',
            collision_ids=self._collision_ids,
        )

    def _on_normals_ready(self) -> None:
        if self._closing or self.sender() is not self._norm_worker: return
        worker = self._norm_worker
        standard_state.retire(self, '_norm_worker')
        if not standard_state.current_generation(self, get_active_profile()): return
        if len(worker.original) != len(self._current_routes) or any(a is not b for a,b in zip(worker.original,self._current_routes)): return
        for route, result in zip(self._current_routes, worker._routes):
            for p, q in zip(route.passes, result.passes):
                p.normals, p.tangent = q.normals, q.tangent
        self.statusBar().showMessage('Orientations ready.')
        self._refresh_route_display()

    def _on_normals_error(self, message):
        if self._closing or self.sender() is not self._norm_worker: return
        standard_state.retire(self, '_norm_worker')
        self.statusBar().showMessage('Orientation calculation failed: '+message)

    def _generation_error_slot(self, message):
        if self.sender() is self._worker and not self._closing:
            self._on_route_error(message)

    def _on_route_error(self, message: str) -> None:
        self._generation_started_at = None
        self._generation_elapsed = None
        if getattr(self, "_closing", False): return
        self._route_generation_key = None
        self._current_routes = []
        self._coverage_result = self._coverage_context = None
        if self._viewer is not None:
            self._viewer.clear_route()
            self._viewer.clear_coverage()
        self._ribbon.set_generating(False)
        if self._worker:
            try:
                self._worker.finished.disconnect()
                self._worker.error.disconnect()
            except RuntimeError:
                pass
            standard_state.retire(self, "_worker")
        if self._coll_worker:
            try:
                self._coll_worker.finished.disconnect()
                self._coll_worker.error.disconnect()
            except RuntimeError:
                pass
            self._zombie_workers.append(self._coll_worker)
            self._coll_worker = None
        self._ribbon.set_path_exists(bool(self._current_routes))
        _STARTUP_LOG.error('Generation failed: %s', message)
        summary=message.split('\nTraceback',1)[0]
        if 'no certified connector sequence' in summary:
            summary=('Mesh Flow could not find a connector that satisfies exterior and clearance checks. '
                     'No complete route was produced. Review the selected sides, standoff and pitch. '
                     'Full diagnostic details are in smartgrid.log.')
        elif len(summary)>1000:
            summary=summary[:1000]+'… See smartgrid.log for full details.'
        QMessageBox.critical(self, 'Generation error', summary)
        self.statusBar().showMessage('Generation failed.')

    def _clear_paths(self) -> None:
        from app.animation.controller import close_preview
        close_preview(self)
        if getattr(self, "_closing", False) or getattr(self, "_factory_active", False):
            return
        if self._worker or self._load_worker:
            return
        if self._prog_timer:
            self._prog_timer.stop()
            self._prog_timer.deleteLater()
            self._prog_timer = None
        self._face_grid_planes_cache = None
        self._adaptive_grid_cache    = None
        if self._coll_worker:
            try:
                self._coll_worker.finished.disconnect()
                self._coll_worker.error.disconnect()
            except RuntimeError:
                pass
            self._zombie_workers.append(self._coll_worker)
            self._coll_worker = None
        if self._norm_worker:
            try:
                self._norm_worker.done.disconnect()
            except RuntimeError:
                pass
            self._zombie_workers.append(self._norm_worker)
            self._norm_worker = None
        standard_state.reap(self)
        self._coverage_result = None
        self._coverage_context = None
        self._norm_pending = False
        self._generation_elapsed = None
        self._generation_started_at = None
        self._current_routes = []
        self._collision_ids = {}
        self._last_params = None
        self._route_generation_key = None
        self._clearance_failed = False
        self._clearance_status = standard_state.CheckStatus.NOT_REQUIRED
        if self._viewer is None:
            return
        self._viewer.clear_coverage()
        self._viewer.clear_route()
        self._viewer.clear_face_grid_planes()
        self._viewer.clear_bbox_grid()
        self._viewer.show_bbox(True)        # restore bbox cage if hidden by Face Grid
        self._current_routes = []
        self._ribbon.clear_stats()
        self._viewer.clear_stats_text()
        self._ribbon.set_path_exists(False)
        self.statusBar().showMessage('Paths cleared.')

    def _update_grid(self) -> None:
        if self._viewer is None:
            return
        # Adaptive mode: redraw curved intersection grid from cache
        if self._adaptive_grid_cache is not None:
            adaptive_list, _ = self._adaptive_grid_cache
            show_grid = self._ribbon.is_show_grid()
            for i, (rc, gp, route_points) in enumerate(adaptive_list):
                self._viewer.show_adaptive_grid(
                    rc, gp, route_points=route_points,
                    show_grid=show_grid,
                    clear=(i == 0),
                    suffix=f'_{i}' if i > 0 else '',
                )
            return
        # Flat/conform mode: redraw planes/grid from cache
        if self._face_grid_planes_cache is not None:
            plane_pairs, spc = self._face_grid_planes_cache
            show_grid = self._ribbon.is_show_grid()
            for i, (rc, sc) in enumerate(plane_pairs):
                self._viewer.show_face_grid_planes(
                    rc, sc,
                    step_spacing=spc,
                    show_grid=show_grid,
                    clear=(i == 0),
                    suffix=f'_{i}' if i > 0 else '',
                )
            return

        # Bbox / mesh mode: draw grid on the bounding-box face
        self._viewer.clear_bbox_grid()
        if not self._ribbon.is_show_grid():
            return
        if self._model is None or self._model.data is None:
            return
        bounds = tuple(self._model.data.pyvista_mesh.bounds)
        h_mm = self._ribbon.get_spray_width_mm() * 0.85  # match bbox_generator step_spacing
        v_mm = (self._ribbon.get_v_width_mm() or self._ribbon.get_spray_width_mm()) * 0.85
        up   = self._model.data.up_axis
        for region in self._selected_regions:
            self._viewer.show_bbox_grid(region, bounds, up, h_mm, v_mm)

    # ------------------------------------------------------------------
    # Help / About
    # ------------------------------------------------------------------

    def _show_current_workspace_help(self):
        if getattr(self, '_factory_active', False):
            self._show_factory_help()
        else:
            self._show_help()

    def _show_factory_help(self):
        self._show_help_page('Factory Workspace Guide', """
        <h2>Factory Mode</h2><p>Ctrl+M switches independent workspaces without discarding models or paths.</p>
        <h3>1. Import</h3><p>Open STL, OBJ or STEP, choose quantities and up-axis. Units are detected without a unit popup. Select one or more workpieces and use Source Units in the ribbon to check or change the applied source unit. Hover for evidence, scale and physical dimensions. Detected or estimated units are applied automatically. Correct the source unit if the dimensions are wrong; no confirmation is required. STEP uses embedded CAD units and requests mm output. Unlock and remove the stand before changing mounted geometry scale. A corrected size that exceeds the fixed floor remains an editable preview; adjust the floor or arrangement before locking. Failed unit changes retain the previous geometry and report the reason in Source Units and the status bar. Factory Mode Settings enables Automatic Mesh Repair by default for subsequent imports. Exact-coordinate repairs and diagnostic small-hole caps are confined to an auxiliary containment representation; original triangles remain active. Workpieces show topology status.</p>
        <h3>2. Factory Setup</h3><p>The adjustable right panel has Arrange, Mount and Review tabs. Drag the divider or use the arrow to collapse/expand it. Arrangement edits update the viewport immediately; Reset restores default arrangement settings. Mount moves to the Mount tab. Mount Selected builds the chosen stand once; Go to Review navigates without modifying mounts. Automatic arrangement targets a square layout. Custom specifies the initial columns and X/Y gaps, then lets you drag a workpiece surface to floor-grid cell centres and drag its compact highlighted rotation ring or handles in 45° steps. The status bar shows cell movement; scroll side panels if needed. Body and fixture move together; invalid previews revert. Factory Mode Settings also offers a fixed rectangular floor centred at the world origin, with X/Y dimensions and edge clearance. The grid search includes hidden physical components and fixtures in fixed mode and rejects arrangements that do not fit. Mount changes in Custom mode preserve positions where possible and search for minimal local adjustment if needed. Navigating with unchanged Custom settings does not repack workpieces.</p>
        <p>Mount Selected and Mount All directly run the existing mounting worker with the current settings, without opening the editor; already mounted components are skipped. Configure mounting face, stand, height and roll/pitch in Mounting Settings. Planar rotation uses the mouse ring in Custom arrangement. Pick Contact selects an actual source triangle on one visible workpiece. Optional stand dimensions are collapsed. Paint mounting surface is off by default; it never overrides physical obstruction. Invalid tilt or dimensions produce contextual errors.</p>
        <p>Review: Lock &amp; Validate freezes all workpieces, including hidden ones, and checks geometric clearance and fixture contact. Unlock before editing or importing. Show Details displays component topology, repair outcomes, finding codes, impact and suggested corrections; Copy Report copies the complete report. Genuine open shells, inferred closures or unresolved contact remain UNCERTAIN. Small detached fragments outside every fixture bound may be excluded from the local volume query, never from surface checks. Show Stands and Show Floor affect display only. Virtual stands are not structural designs; review does not certify robot safety, reachability or coating.</p>
        <h3>3. Path settings</h3><p>Global mode, pitch and standoff apply to all inheriting instances and new imports. Choose Global or select workpieces and choose Selected in the ribbon. Edit mode, pitch or standoff directly. Mixed indicates differing values; edits change only that field. Reset to Global restores inheritance. Select paint regions or Automatic, then Generate Selected or Generate All. Factory generation runs sequentially in the background. Paths and routed transfers appear as the adjacent workpieces become ready. The overall work estimate uses stage weights; the current stage reports measured units or an indeterminate indicator. Paths and coverage are geometric previews only; executable Factory export remains unavailable.</p><p>Factory Export: use the ribbon or Export menu for JSON, CSV, spray-only STL, CAD DXF and Full Pack. Select active, selected or all workpieces and choose a combined file or separate files. The OLP menu displays blocked formats; native robot and simulation formats are unavailable. This development preview does not yet support project Save/Open, AutoSave or Ctrl+Z.</p>
        <h3>4. Workpieces and view</h3><p>Use Workpieces or the sidebar arrow to collapse/expand the left panel. Drag either divider to resize; widths persist between sessions. F11 temporarily hides both panels. Left-click selects; Ctrl+click toggles selection; Shift+click selects a range. Double-click a workpiece list row to fit selection; double-click empty viewport space to deselect all. Search filters names. Removing the last model unlocks the workspace. Paint paths remain visible for visible workpieces. Use Direction arrows, Connections and Coverage toggles, and Coverage Report for individual and combined estimates. Right-click uses the existing selection and groups Visibility, Geometry Type, Path Settings, Mounting and View. The Factory Path menu provides generation and editing commands; Lock Positions freezes positions and starts geometric review; Unlock Positions restores editing. Use the Geometry Type submenu to declare an open surface or solid; Automatic is the default. Show All stays in the manager; Isolate / Restore preserves visibility; Delete confirms removal. Locked positions never move due to visibility changes.</p>
        <p>Ctrl+O opens models; Ctrl+H opens recent models; Ctrl+Home fits visible models; F11 maximizes/restores the mesh view. Home restores LEFT–TOP–FRONT. Standard Mode retains its four path modes and existing export safety gates.</p>""")

    def _show_help(self) -> None:
        dlg = QDialog(self)
        dlg.setWindowTitle('How to Use SmartGrid')
        dlg.setMinimumSize(560, 480)
        vl = QVBoxLayout(dlg)
        vl.setContentsMargins(16, 16, 16, 12)

        tb = QTextBrowser()
        tb.setOpenExternalLinks(True)
        tb.setStyleSheet('font-family:"Segoe UI",Arial;font-size:12px;')
        tb.setHtml('''
<h2>Quick Start</h2><p><b>Prepare → Generate → Review → Export</b></p><p>Use Help → Path Modes Guide for detailed mode selection and Path Generation Formulas for equations.</p>
<h3>1. Open model</h3><ul><li>Open (Ctrl+O) or drag in STL, OBJ or STEP.</li><li>Choose the up-axis. Source units are detected automatically without a unit popup. Parameters → Unit shows Auto Detect or the selected source unit; hover for physical dimensions, scale and evidence. Change the unit only if the automatically applied scale is incorrect. Changing source units rescales the loaded geometry, while spray width and standoff remain in millimetres. STEP uses embedded CAD units.</li><li>File → Recent Models: reopen, pin or remove history entries.</li></ul>
<h3>2. Choose mode and regions</h3><ul><li><b>Boundary Box:</b> flat bounding-face raster; no standoff.</li><li><b>Adaptive:</b> variable-pitch raster; fixed regional spray axis.</li><li><b>Conform:</b> surface slices with local spray axes.</li><li><b>Mesh Flow:</b> automatic exterior raster; checked sides are excluded.</li><li>Other modes include checked sides. Mesh Flow: no selection paints all eligible sides; checked sides are excluded.</li></ul>
<h3>3. Set parameters</h3><ul><li>Set pitch and standoff; Mesh Flow requires positive standoff.</li><li>Save Robot Settings or use Custom standoff.</li><li>Waypoints are automatic.</li></ul>
<h3>4. Generate and inspect</h3><ul><li>Generate: Ctrl+G or F5.</li><li>Show Coverage: Adaptive, Conform and Mesh Flow.</li><li>Green: covered; yellow: partial; red: missed; grey: excluded/unselected.</li><li>Help › Coverage Report: estimated coverage, not paint deposition.</li><li>Grid OFF hides Conform reference/standoff planes and Adaptive reference/grid overlays. Show Connectors OFF hides connector lines and connector-only waypoint markers; paint waypoints remain subject to the waypoint setting. The compact ViewCube provides camera navigation; Home restores the isometric orientation. Narrow projected face labels may be omitted; hover for identification. Display settings do not alter exports.</li></ul>
<h3>5. Export</h3><ul><li>Full Pack ZIP bundles JSON, CSV, spray-only STL and permitted OLP outputs into folders, with manifest.json listing exported and blocked formats. Existing export gates still apply; global Mesh Flow OLP remains preview-only.</li><li>JSON/CSV: neutral TCP data; lengths in mm, speed in mm/min.</li><li>JSON total length = spray + connectors.</li><li>OLP spray speed: 450 mm/s if no saved settings; custom or saved speed; optional Auto 400–500 mm/s. Neutral exports retain generation speed. Mesh STL: editable path and waypoint diameters (defaults 3 mm and 6 mm); spray only, no connectors or workpiece. Edit diameters in Export → STL Export Settings; Export Mesh opens the save dialog directly.</li><li>Global Mesh Flow OLP is preview-only.</li><li>Resolve validation findings and verify the robot cell before execution.</li></ul>
''')
        vl.addWidget(tb)

        btns = QDialogButtonBox(QDialogButtonBox.StandardButton.Close)
        btns.rejected.connect(dlg.reject)
        btns.accepted.connect(dlg.accept)
        # Close button maps to rejected; wire accepted too for safety
        btns.button(QDialogButtonBox.StandardButton.Close).clicked.connect(dlg.accept)
        vl.addWidget(btns)
        dlg.exec()

    def _show_help_page(self, title: str, html: str) -> None:
        dlg = QDialog(self)
        dlg.setWindowTitle(title)
        dlg.resize(690, 560)
        dlg.setMinimumSize(480, 360)
        layout = QVBoxLayout(dlg)
        browser = QTextBrowser()
        browser.setOpenExternalLinks(True)
        browser.setStyleSheet('font-family:"Segoe UI",Arial;font-size:12px;')
        browser.setHtml(html)
        layout.addWidget(browser)
        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Close)
        buttons.rejected.connect(dlg.reject)
        buttons.button(QDialogButtonBox.StandardButton.Close).clicked.connect(dlg.accept)
        layout.addWidget(buttons)
        dlg.exec()

    def _show_path_modes_guide(self) -> None:
        self._show_help_page('Path Modes Guide', '''
<h2>Choose a path mode</h2><p>All examples are geometric planning aids, not robot safety guarantees.</p><h3>Boundary Box — A quick planar reference</h3><p><b>Selected bounding face → flat raster → endpoints</b></p><p>Axis-aligned passes on a bounding-box face; lane step is 0.85 × nominal pitch.</p><ul><li>Includes checked sides; H/V direction. Ignores standoff.</li><li>Does not follow the mesh; coverage display unavailable.</li></ul><h3>Adaptive — Follow visible depth without changing the regional spray axis</h3><p><b>Visible depth → compensated spacing → depth-critical knots</b></p><p>Samples first-visible surfaces and adjusts cross-pass spacing for inclination, with density capped before rounding.</p><ul><li>Includes checked sides; H/V direction. Regional directional standoff.</li><li>Deep or hidden surfaces can be excluded; spacing and clearance are sampled approximations.</li></ul><h3>Conform — Follow changing surface shape and tool orientation</h3><p><b>Mesh slices → local normals → validated chains</b></p><p>The reference uses eligible mesh-plane slices and local spray axes. The planner may adapt individual lanes, fit validated local TCP chords, remove redundantly supported short strokes and improve fixed-end sequencing. Unaccepted candidates retain the reference; rejected intervals may remain.</p><ul><li>Includes checked sides; H/V direction. Local-normal offset, subject to bounded correction.</li><li>Rejected intervals can leave gaps; local orientation does not establish robot reachability.</li></ul><h3>Mesh Flow — Plan across the exterior</h3><p><b>Exterior ownership → envelope fits → route validation</b></p><p>The directional exterior envelope and uniform raster family remain distinct from Conform. The planner may improve support fits or try a bounded uniform shifted family in eligible fragmented regions. Candidate quality, sampled coverage and existing geometry/export gates remain mandatory; otherwise retain the reference or report failure.</p><ul><li>Excludes checked sides; none selected means all eligible sides. Positive directional standoff required.</li><li>Directional offset is not nearest-surface distance. Failed validation can reject routes; global OLP remains preview-only.</li></ul><h3>Candidate verification</h3><p>Reference patterns are retained when adaptation is unnecessary or rejected. New motion must satisfy applicable geometric checks; sampled coverage and route quality must not regress during candidate verification. This does not establish robot safety.</p><h3>Review before export</h3><p>Inspect spray passes, connectors, orientation and applicable coverage. See Path Generation Formulas for equations and Coverage Report for the current estimate. Validate in the target OLP and robot cell.</p>
''')

    def _show_formulas(self) -> None:
        self._show_help_page('Path Generation Formulas', '''
<h2>Path Generation Formulas</h2>
<p>P = pitch; h = standoff; W = span; q = lane spacing; n = outward unit axis; d = pass direction; s = spacing direction; Q = surface target; k = lane index. Lengths in mm.</p>
<h3>Boundary Box</h3><ul><li>Face: x[a] = bbox<sub>max/min</sub>[a]</li><li>q = 0.85P</li><li>Lane: lo + q/2 + kq; midpoint if W ≤ q</li><li>TCP = Q (h ignored)</li></ul>
<h3>Adaptive</h3><ul><li>n = normalize(mean(face normals))</li><li>d = normalize(n × up); s = normalize(d × n)</li><li>Region score = 0.6 × clipped normal alignment + 0.4 × normalized position</li><li>g = min(2, √(1 + ((m · s)/(m · n))²)) (m = local visible normal)</li><li>g<sub>j</sub> = max sampled g in strip j; default 1</li><li>L(v) = ∫g(v)dv; N = max(1, ceil(L(W)/P))</li><li>v<sub>k</sub> = L<sup>−1</sup>((k + 0.5)L(W)/N) (v measured from lower bound)</li><li>TCP = Q + hn</li><li>TCP knot tolerance = max(10<sup>−8</sup>, min(0.5, 0.05h))</li></ul>
<h3>Conform</h3><ul><li>N = max(1, ceil(W/P − 10<sup>−10</sup>)); q = W/N</li><li>Slice position = lo + (k + 0.5)q</li><li>TCP = Q + hn (local spray axis)</li><li>Axis correction ≤ min(15°, orientation limit)</li><li>TCP knot tolerance = max(10<sup>−8</sup>, min(0.3, 0.05h)) for h &gt; 0; 0.3 at h = 0</li><li>Standoff tolerance = max(0.001, min(1, 0.1h)), h &gt; 0</li></ul>
<h3>Mesh Flow</h3><ul><li>Ownership score = 0.75 × normal-axis component + 0.25 × signed position</li><li>s = normalize(n × d)</li><li>N = max(1, ceil(W/P)); q = W/N</li><li>(x − c) · s = lo + (k + 0.5)q (c = region centre)</li><li>h &gt; 0; fit tolerance e = min(5, 0.1h)</li><li>Directional target = H(u) + h (H = exterior envelope height)</li><li>Clearance threshold = max(10ε, min(0.5, 0.05h)); ε = geometric epsilon</li></ul>
<h3>Optional raster adaptation</h3><ul><li>Reference lane positions c(k); proposed offsets |delta| ≤ 0.25 of original step.</li><li>Ordered lane gaps ≤ P; boundary distances ≤ P/2. Mesh Flow retains uniform gaps.</li><li>Quality gate: no increase in stroke count, backward distance, peak/cumulative direction or aim turning, or transfer length; require improvement in a tracked metric.</li><li>Final sample check: every previously hit sample remains hit; unrounded coverage must not decrease. Global nearest-12 target samples are evaluated; the incremental witness is only a proxy.</li></ul><h3>Tool orientation</h3><ul><li>Z = −n; X = normalize(t − (t · Z)Z); Y = Z × X (t = tangent)</li><li>θ = acos(clamp((trace(R<sub>i</sub><sup>T</sup>R<sub>j</sub>) − 1)/2, −1, 1)) × 180/π</li></ul>
<h3>Estimated coverage</h3><ul><li>Footprint width = P; radius = P/2</li><li>Target track = TCP − hn</li><li>f<sub>i</sub> = covered samples / 7</li><li>Covered area = Σ A<sub>i</sub>f<sub>i</sub></li><li>Coverage (%) = 100 × Σ A<sub>i</sub>f<sub>i</sub> / Σ A<sub>i</sub> (A = eligible or owned face area)</li></ul>
''')

    def _show_robot_settings_help(self) -> None:
        self._show_help_page('Robot Settings Help', '''
<h2>Robot Settings</h2><h3>Motion</h3><ul><li>Spray speed: nominal 450 mm/s for new settings; saved values retained. Neutral generation speed and OLP profile option (mm/s × 60 = mm/min).</li><li>Max orientation change: geometric warning threshold.</li><li>Approach speed: saved only; not exported.</li><li>Waypoints: automatic.</li></ul><h3>Standoff</h3><ul><li>Optimal: default distance.</li><li>Minimum / maximum: saved control range.</li><li>Minimum ≤ optimal ≤ maximum.</li><li>Custom: override saved distance.</li><li>Boundary Box ignores standoff.</li></ul><h3>Clearance</h3><ul><li>Nozzle radius: geometric clearance approximation. Changing it can change accepted paths and transfer length; do not lower it simply to obtain shorter paths.</li><li>Save to apply settings; regenerate paths.</li><li>Verify TCP calibration, reachability, joint limits and cell clearance separately.</li></ul>
''')

    def _show_view_settings_help(self) -> None:
        self._show_help_page('View Settings Help', '''
<h2>View Settings</h2><p>File › View Settings. Expand a category to edit.</p><ul><li>Model &amp; Environment: background, mesh, box and grid colours.</li><li>Path &amp; Connectors: line colours and thickness.</li><li>Direction &amp; Orientation: independent marker colours and thickness.</li><li>Waypoints: colour, size and visibility.</li><li>Face Selection: selected and excluded colours.</li><li>Mesh Display: Solid, Solid + Edges or Wireframe.</li></ul><p>OK saves; Cancel restores; Reset previews defaults.</p><p>F11: maximize or restore mesh view.</p><p>Grid OFF hides Conform reference/standoff planes and Adaptive reference/grid overlays. Show Connectors OFF hides connector lines and connector-only waypoint markers; paint waypoints remain subject to the waypoint setting. The compact ViewCube provides camera navigation; Home restores the isometric orientation. Narrow projected face labels may be omitted; hover for identification.</p><p>Display changes do not affect paths, validation or exports.</p>
''')

    def _show_about(self) -> None:
        dlg = QDialog(self)
        dlg.setWindowTitle('About SmartGrid')
        dlg.setFixedWidth(400)
        vl = QVBoxLayout(dlg)
        vl.setContentsMargins(20, 20, 20, 16)
        vl.setSpacing(8)

        tb = QTextBrowser()
        tb.setOpenExternalLinks(True)
        tb.setFrameShape(QFrame.Shape.NoFrame)
        tb.setStyleSheet('font-family:"Segoe UI",Arial;font-size:12px;background:transparent;')
        tb.setHtml('''
<h2 style="margin:0 0 4px 0">SmartGrid</h2>
<p style="margin:0 0 12px 0;color:#555">3D Surface Grid &amp; Pitch Mapper</p>
<p>Robotic spray path planner for STL, OBJ and STEP.<br>Boundary Box, Adaptive, Conform and Mesh Flow.<br>JSON / CSV / OLP / STL / Full Pack ZIP export.<br>Geometric planning and review; not a certified robot controller.</p>
<p><a href="https://github.com/sakrish205/SmartGrid">github.com/sakrish205/SmartGrid</a></p>
''')
        tb.setMinimumHeight(200)
        tb.setMaximumHeight(260)
        vl.addWidget(tb)

        btns = QDialogButtonBox(QDialogButtonBox.StandardButton.Close)
        btns.button(QDialogButtonBox.StandardButton.Close).clicked.connect(dlg.accept)
        vl.addWidget(btns)
        dlg.exec()

    # ------------------------------------------------------------------
    # Export
    # ------------------------------------------------------------------

    def _export_full_pack(self) -> None:
        from app.animation.controller import close_preview
        close_preview(self)
        problem = standard_state.export_problem(self, get_active_profile(), motion=True)
        if problem:
            QMessageBox.warning(self, "Export unavailable", problem)
            return
        token = standard_state.export_token(self, get_active_profile())
        if getattr(self, "_factory_active", False):
            return
        if self._worker or self._load_worker or self._coll_worker:
            QMessageBox.warning(self, 'Export unavailable', 'Wait until processing finishes.')
            return
        if not self._current_routes:
            QMessageBox.warning(self, 'Nothing to export', 'Generate a path first.')
            return
        meshflow = any(getattr(r, '_meshflow_diagnostics', None) is not None for r in self._current_routes)
        params = self._last_params
        olp_params, speeds_map = params, None
        if not meshflow:
            profile = get_active_profile()
            if profile:
                report = _build_orientation_report(self._current_routes, profile)
                if report['total_exceeded'] > 0:
                    if OrientationReportDialog(report, self).exec() != QDialog.DialogCode.Accepted:
                        return
            profile_speed = spray_speed_mmpm(profile) if profile is not None else None
            dlg = _OlpExportDialog({'All supported OLP formats': None}, profile_speed_mmpm=profile_speed, parent=self)
            dlg.setWindowTitle('Full Pack — OLP Spray Speed')
            if dlg.exec() != QDialog.DialogCode.Accepted:
                return
            problem = standard_state.export_problem(self, get_active_profile(), token, motion=True)
            if problem:
                QMessageBox.warning(self, "Export unavailable", problem)
                return
            _, speed_mode, custom_speed = dlg.values()
            if speed_mode == 'auto':
                speeds_map = {(id(route), p.id): _compute_dynamic_speeds(p.points)
                              for route in self._current_routes for p in route.passes}
            if params is not None:
                fixed = (custom_speed if speed_mode == 'custom' else profile_speed
                         if speed_mode == 'profile' and profile_speed else AUTO_MAX_SPRAY_SPEED_MMPS * 60.0)
                olp_params = _dc_replace(params, paint_speed_mmpm=fixed)
        path, _ = QFileDialog.getSaveFileName(self, 'Export Full Pack', 'SmartGrid_FullPack.zip', 'ZIP (*.zip)')
        if not path:
            return
        problem = standard_state.export_problem(self, get_active_profile(), token, motion=True)
        if problem:
            QMessageBox.warning(self, "Export unavailable", problem)
            return
        if not path.lower().endswith('.zip'):
            path += '.zip'
        self.statusBar().showMessage('Exporting full pack...')
        try:
            from app.export.full_pack import export_full_pack
            from app.ui.stl_export_dialog import load_stl_export_options
            mesh = self._model.data.trimesh_mesh if meshflow else None
            result = export_full_pack(self._current_routes, path, params=params,
                                      olp_params=olp_params, speeds_map=speeds_map,
                                      mesh=mesh, stl_options=load_stl_export_options())
            self.statusBar().showMessage(f'Exported: {path}')
            skipped = result['blocked']
            message = f'Exported {len(result["exported"])} format folders to:\n{path}'
            if skipped:
                message += '\n\nBlocked formats (not written):\n' + '\n'.join(f'{k}: {v}' for k, v in skipped.items())
                message += '\n\nSee manifest.json for details.'
            QMessageBox.information(self, 'Full Pack exported', message)
        except Exception as exc:
            QMessageBox.critical(self, 'Export error', str(exc))
            self.statusBar().showMessage('Export failed.')

    def _export_json(self) -> None:
        from app.animation.controller import close_preview
        close_preview(self)
        problem = standard_state.export_problem(self, get_active_profile(), motion=False)
        if problem:
            QMessageBox.warning(self, "Export unavailable", problem)
            return
        token = standard_state.export_token(self, get_active_profile())
        if getattr(self, "_factory_active", False):
            return
        if not self._current_routes:
            QMessageBox.warning(self, 'Nothing to export', 'Generate a path first.')
            return
        path, _ = QFileDialog.getSaveFileName(self, 'Export JSON', '', 'JSON (*.json)')
        if not path:
            return
        problem = standard_state.export_problem(self, get_active_profile(), token, motion=False)
        if problem:
            QMessageBox.warning(self, "Export unavailable", problem)
            return
        if not path.lower().endswith('.json'):
            path += '.json'
        self.statusBar().showMessage('Exporting toolpath...')
        try:
            from app.export.json_export import export_route_json
            export_route_json(
                self._current_routes, path,
                params=self._last_params,
            )
            self.statusBar().showMessage(f'Exported: {path}')
        except Exception as exc:
                QMessageBox.critical(self, 'Export error', str(exc))
                self.statusBar().showMessage('Export failed.')

    def _export_csv(self) -> None:
        from app.animation.controller import close_preview
        close_preview(self)
        problem = standard_state.export_problem(self, get_active_profile(), motion=False)
        if problem:
            QMessageBox.warning(self, "Export unavailable", problem)
            return
        token = standard_state.export_token(self, get_active_profile())
        if getattr(self, "_factory_active", False):
            return
        if not self._current_routes:
            QMessageBox.warning(self, 'Nothing to export', 'Generate a path first.')
            return
        path, _ = QFileDialog.getSaveFileName(self, 'Export CSV', '', 'CSV (*.csv)')
        if not path:
            return
        problem = standard_state.export_problem(self, get_active_profile(), token, motion=False)
        if problem:
            QMessageBox.warning(self, "Export unavailable", problem)
            return
        if not path.lower().endswith('.csv'):
            path += '.csv'
        self.statusBar().showMessage('Exporting toolpath...')
        try:
            from app.export.csv_export import export_route_csv
            export_route_csv(
                self._current_routes, path,
                params=self._last_params,
            )
            self.statusBar().showMessage(f'Exported: {path}')
        except Exception as exc:
            QMessageBox.critical(self, 'Export error', str(exc))
            self.statusBar().showMessage('Export failed.')

    def _open_stl_export_settings(self) -> None:
        from app.ui.stl_export_dialog import StlExportDialog
        dlg = StlExportDialog(self)
        if dlg.exec() == QDialog.DialogCode.Accepted:
            dlg.save_settings()

    def _export_mesh(self) -> None:
        from app.animation.controller import close_preview
        close_preview(self)
        problem = standard_state.export_problem(self, get_active_profile(), motion=False)
        if problem:
            QMessageBox.warning(self, "Export unavailable", problem)
            return
        token = standard_state.export_token(self, get_active_profile())
        if getattr(self, "_factory_active", False):
            return
        if not self._current_routes:
            QMessageBox.warning(self, 'Nothing to export', 'Generate a path first.')
            return
        path, _ = QFileDialog.getSaveFileName(self, 'Export Mesh', '', 'STL (*.stl)')
        if not path:
            return
        problem = standard_state.export_problem(self, get_active_profile(), token, motion=False)
        if problem:
            QMessageBox.warning(self, "Export unavailable", problem)
            return
        if not path.lower().endswith('.stl'):
            path += '.stl'
        self.statusBar().showMessage('Exporting toolpath...')
        try:
            from app.export.mesh_export import export_route_mesh
            from app.ui.stl_export_dialog import load_stl_export_options
            export_route_mesh(self._current_routes, path, **load_stl_export_options())
            self.statusBar().showMessage(f'Exported: {path}')
        except Exception as exc:
            QMessageBox.critical(self, 'Export error', str(exc))
            self.statusBar().showMessage('Export failed.')

    _OLP_FORMATS = {
        'ABB RAPID (.mod)':          ('abb_rapid', 'ABB RAPID (*.mod)',      '.mod'),
        'FANUC ASCII (.LS)':    ('fanuc_ls',  'Fanuc LS (*.ls)',        '.ls'),
        'Dürr EcoScreen (.tid/.tip)': ('durr',      'Dürr EcoScreen (*.tid)', '.tid'),
        'CAD 3D Curve (.dxf)':        ('cad_dxf',   'AutoCAD DXF (*.dxf)',    '.dxf'),
        'RoboDK (6-col curve CSV)':  ('robodk',    'CSV (*.csv)',            '.csv'),
        'Visual Components (CSV)':   ('vc',        'CSV (*.csv)',            '.csv'),
        'DELMIA (APT text)':         ('delmia',    'APT (*.apt)',            '.apt'),
        'G-code (CNC / Robot)':      ('gcode',     'G-code (*.nc)',          '.nc'),
    }

    def _export_olp(self) -> None:
        from app.animation.controller import close_preview
        close_preview(self)
        problem = standard_state.export_problem(self, get_active_profile(), motion=False)
        if problem:
            QMessageBox.warning(self, "Export unavailable", problem)
            return
        token = standard_state.export_token(self, get_active_profile())
        if getattr(self, "_factory_active", False):
            return
        if self._worker or self._load_worker or self._coll_worker:
            QMessageBox.warning(self, 'Export unavailable', 'Wait until processing finishes.')
            return
        if any(getattr(r, '_meshflow_diagnostics', None) is not None for r in self._current_routes):
            return self._export_olp_mesh_flow()
        if not self._current_routes:
            QMessageBox.warning(self, 'Nothing to export', 'Generate a path first.')
            return

        profile = get_active_profile()
        if profile:
            report = _build_orientation_report(self._current_routes, profile)
            if report['total_exceeded'] > 0:
                rdlg = OrientationReportDialog(report, self)
                if rdlg.exec() != QDialog.DialogCode.Accepted:
                    return
                if standard_state.export_problem(self, get_active_profile(), token): return

        profile_speed = spray_speed_mmpm(profile) if profile is not None else None
        dlg = _OlpExportDialog(self._OLP_FORMATS, profile_speed_mmpm=profile_speed, parent=self)
        if dlg.exec() != QDialog.DialogCode.Accepted:
            return

        problem = standard_state.export_problem(self, get_active_profile(), token, motion=False)
        if problem:
            QMessageBox.warning(self, "Export unavailable", problem)
            return
        fmt_label, speed_mode, custom_speed = dlg.values()
        fmt_key, file_filter, ext = self._OLP_FORMATS[fmt_label]

        path, _ = QFileDialog.getSaveFileName(self, f'Export {fmt_label}', '', file_filter)
        if not path:
            return
        problem = standard_state.export_problem(self, get_active_profile(), token, motion=fmt_key != 'cad_dxf')
        if problem:
            QMessageBox.warning(self, "Export unavailable", problem)
            return
        if not path.lower().endswith(ext):
            path += ext

        # Build per-pass speeds map (auto) or None (custom → fixed)
        if speed_mode == 'auto':
            speeds_map: dict[tuple[int, int], np.ndarray] = {
                (id(route), p.id): _compute_dynamic_speeds(p.points)
                for route in self._current_routes
                for p in route.passes
            }
        else:
            speeds_map = None   # fixed speed — resolved per-pass in exporters via params

        # Params with correct fixed speed for metadata / custom mode
        params = self._last_params
        if params is not None:
            if speed_mode == 'custom':
                fixed = custom_speed
            elif speed_mode == 'profile' and profile_speed:
                fixed = profile_speed
            else:
                fixed = AUTO_MAX_SPRAY_SPEED_MMPS * 60.0
            params = _dc_replace(params, paint_speed_mmpm=fixed)

        self.statusBar().showMessage('Exporting OLP...')
        try:
            fn = _olp_exporter(fmt_key)
            fn(self._current_routes, path, params=params,
               speeds_map=None if fmt_key == 'robodk' else speeds_map)
            self.statusBar().showMessage(f'Exported: {path}')
        except Exception as exc:
            QMessageBox.critical(self, 'Export error', str(exc))
            self.statusBar().showMessage('Export failed.')

    def _export_olp_mesh_flow(self) -> None:
        """Mesh Flow export — a sibling to _export_olp; Mesh Surface's
        export path above is untouched. Every Mesh Flow route must pass
        app.meshflow.export_gate.enforce_export_gate before any exporter
        function is called — there is no code path from a mesh_flow route to
        a written robot-executable file that skips this gate."""
        problem = standard_state.export_problem(self, get_active_profile(), motion=False)
        if problem:
            QMessageBox.warning(self, "Export unavailable", problem)
            return
        token = standard_state.export_token(self, get_active_profile())
        if not self._current_routes:
            QMessageBox.warning(self, 'Nothing to export', 'Generate a Mesh Flow path first.')
            return

        from app.meshflow.export_gate import ExportBlocked, _FORMAT_EXPORT_KIND, enforce_export_gate
        from app.meshflow.open_decisions import (
            AcceptanceTolerances, OpenDecisionBlocked, ToolAxisConvention, tool_axis_convention_for,
        )

        dlg = _OlpExportDialog(self._OLP_FORMATS, profile_speed_mmpm=None, parent=self)
        if dlg.exec() != QDialog.DialogCode.Accepted:
            return
        problem = standard_state.export_problem(self, get_active_profile(), token, motion=False)
        if problem:
            QMessageBox.warning(self, "Export unavailable", problem)
            return
        fmt_label, speed_mode, custom_speed = dlg.values()
        fmt_key, file_filter, ext = self._OLP_FORMATS[fmt_label]
        export_kind = _FORMAT_EXPORT_KIND[fmt_key]
        if any(getattr(r, '_meshflow_pass_faces', None) is not None for r in self._current_routes) and fmt_key != 'cad_dxf':
            QMessageBox.warning(self, 'Export blocked', 'Global Mesh Flow is preview-only until mixed-region tool and robot validation are certified.')
            return

        controller_by_format = {'abb_rapid': 'ABB', 'fanuc_ls': 'FANUC', 'durr': 'DURR'}
        if fmt_key in controller_by_format:
            try:
                convention = tool_axis_convention_for(controller_by_format[fmt_key])
            except OpenDecisionBlocked as exc:
                QMessageBox.warning(self, 'Export blocked', str(exc))
                return
        else:
            # No defined controller for this format (generic/CAD) — unverified
            # by construction; only matters for ROBOT_EXECUTABLE formats.
            convention = ToolAxisConvention(controller=fmt_key.upper(), verified=False)

        mesh = self._model.data.trimesh_mesh
        tolerances = AcceptanceTolerances()   # decisions #4/#5 not yet configurable in the UI
        try:
            for route in self._current_routes:
                enforce_export_gate(route, mesh, tolerances, convention, export_kind)
        except ExportBlocked as exc:
            findings_text = '\n'.join(
                f'[{f.severity}] {f.rule_or_formula}: {f.message}' for f in exc.report.findings
            )
            QMessageBox.warning(
                self, 'Export blocked',
                f'This Mesh Flow route is not yet validated for robot-executable export:\n\n{findings_text}',
            )
            return

        path, _ = QFileDialog.getSaveFileName(self, f'Export {fmt_label}', '', file_filter)
        if not path:
            return
        problem = standard_state.export_problem(self, get_active_profile(), token, motion=fmt_key != 'cad_dxf')
        if problem:
            QMessageBox.warning(self, "Export unavailable", problem)
            return
        if not path.lower().endswith(ext):
            path += ext

        params = self._last_params
        try:
            fn = _olp_exporter(fmt_key)
            fn(self._current_routes, path, params=params, speeds_map=None)
            self.statusBar().showMessage(f'Exported: {path}')
        except Exception as exc:
            QMessageBox.critical(self, 'Export error', str(exc))
            self.statusBar().showMessage('Export failed.')

