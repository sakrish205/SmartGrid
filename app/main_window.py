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


def _detect_unit(max_extent: float) -> str:
    if max_extent > 100:
        return 'mm'
    if max_extent > 1:
        return 'cm'
    return 'm'


# ---------------------------------------------------------------------------
# Dynamic speed — one place to tune all auto-speed behaviour
# ---------------------------------------------------------------------------

_SPEED_CURVE = {
    'max_mmpm':        2000.0,   # speed on perfectly straight segments
    'min_mmpm':         300.0,   # floor at maximum curvature
    'angle_threshold':   30.0,   # degrees — at or above this angle → min speed
}


def _compute_dynamic_speeds(points: np.ndarray) -> np.ndarray:
    """Per-waypoint speed derived from local turning angle. Straight=fast, curved=slow."""
    n = len(points)
    max_s = _SPEED_CURVE['max_mmpm']
    min_s = _SPEED_CURVE['min_mmpm']
    if n < 3:
        return np.full(n, max_s)

    threshold_rad = np.radians(_SPEED_CURVE['angle_threshold'])

    v1 = points[1:-1] - points[:-2]     # (n-2, 3) — incoming vectors
    v2 = points[2:]   - points[1:-1]    # (n-2, 3) — outgoing vectors

    n1 = np.linalg.norm(v1, axis=1, keepdims=True)
    n2 = np.linalg.norm(v2, axis=1, keepdims=True)

    valid = (n1.ravel() > 1e-9) & (n2.ravel() > 1e-9)
    cos_a = np.ones(n - 2)
    cos_a[valid] = np.clip(
        np.sum((v1[valid] / n1[valid]) * (v2[valid] / n2[valid]), axis=1),
        -1.0, 1.0,
    )
    angles = np.arccos(cos_a)
    t = np.minimum(angles / threshold_rad, 1.0)
    mid_speeds = max_s - t * (max_s - min_s)

    speeds = np.empty(n)
    speeds[0]    = max_s
    speeds[-1]   = max_s
    speeds[1:-1] = mid_speeds
    return speeds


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

        vl.addWidget(QLabel('Spray Speed:'))

        max_s = int(_SPEED_CURVE['max_mmpm'])
        min_s = int(_SPEED_CURVE['min_mmpm'])
        self._auto_radio    = QRadioButton(
            f'Auto  ({min_s}–{max_s} mm/min)  — varies with path curvature')
        self._profile_radio = QRadioButton(
            f'From Robot Settings  ({int(profile_speed_mmpm)} mm/min)'
            if profile_speed_mmpm else 'From Robot Settings  (not saved)')
        self._custom_radio  = QRadioButton('Custom')

        self._profile_radio.setEnabled(profile_speed_mmpm is not None)
        self._profile_speed = profile_speed_mmpm or 0.0

        # default: profile speed when available, else auto
        if profile_speed_mmpm:
            self._profile_radio.setChecked(True)
        else:
            self._auto_radio.setChecked(True)

        self._speed_spin = QDoubleSpinBox()
        self._speed_spin.setRange(1.0, 100_000.0)
        self._speed_spin.setDecimals(0)
        self._speed_spin.setSingleStep(100.0)
        self._speed_spin.setValue(profile_speed_mmpm or 1000.0)
        self._speed_spin.setSuffix('  mm/min')
        self._speed_spin.setMinimumWidth(120)
        self._speed_spin.setEnabled(False)

        custom_row = QHBoxLayout()
        custom_row.addWidget(self._custom_radio)
        custom_row.addWidget(self._speed_spin)
        custom_row.addStretch()

        self._custom_radio.toggled.connect(self._speed_spin.setEnabled)

        vl.addWidget(self._auto_radio)
        vl.addWidget(self._profile_radio)
        vl.addLayout(custom_row)

        btns = QDialogButtonBox(
            QDialogButtonBox.StandardButton.Ok |
            QDialogButtonBox.StandardButton.Cancel)
        btns.accepted.connect(self.accept)
        btns.rejected.connect(self.reject)
        vl.addSpacing(4)
        vl.addWidget(btns)

    def values(self):
        """Returns (fmt_label: str, speed_mode: str, custom_speed: float | None)."""
        if self._profile_radio.isChecked():
            mode = 'profile'
        elif self._custom_radio.isChecked():
            mode = 'custom'
        else:
            mode = 'auto'
        return (
            self._fmt_combo.currentText(),
            mode,
            self._speed_spin.value() if mode == 'custom' else None,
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

    def __init__(self, filepath: str, up_axis: int) -> None:
        super().__init__()
        self._filepath = filepath
        self._up_axis  = up_axis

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
            mesh = load_mesh(self._filepath)
            read_seconds = perf_counter() - started
            self.progress.emit(f'Preprocessing {len(mesh.faces):,} faces…')
            started = perf_counter()
            data = preprocess(mesh, self._filepath, up_axis=self._up_axis)
            preprocess_seconds = perf_counter() - started
            self.progress.emit('Classifying regions…')
            model = _MM()
            model._data    = data
            started = perf_counter()
            model._regions = classify_regions(data)
            _STARTUP_LOG.info("Mesh stages: read=%.3fs preprocess=%.3fs classify=%.3fs", read_seconds, preprocess_seconds, perf_counter()-started)
            print(f"SmartGrid load: {len(mesh.faces):,} triangles; read={read_seconds:.3f}s; preprocess={preprocess_seconds:.3f}s; classify={perf_counter()-started:.3f}s", flush=True)
            self.finished.emit(model)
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

    def run(self) -> None:
        try:
            from app.meshflow.region_manager import build_regions
            from app.meshflow.global_route_planner import generate_global_route
            from app.meshflow.open_decisions import LanePitchStrategy
            from app.path.path_model import RegionConfidence

            regions = build_regions(self._mesh_data, self._selected_region_ids)
            dropped = [r.region_id for r in regions if r.confidence is RegionConfidence.REJECTED]
            regions = [r for r in regions if r.confidence is not RegionConfidence.REJECTED]
            if not regions:
                raise ValueError('Mesh Flow: no eligible exterior regions')
            route = generate_global_route(
                self._mesh_data, regions, LanePitchStrategy.EXPLICIT_SETTING,
                self._spray_mm, self._waypoint_spacing, None, self._standoff_mm)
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

    def run(self) -> None:
        try:
            from app.path.collision import detect_collisions
            from app.robot.robot_profile import get_active_profile as _gap
            _prof = _gap()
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
        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Ok)
        buttons.accepted.connect(self.accept)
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
    """Compute per-waypoint normals off the main thread."""
    done = Signal()

    def __init__(self, routes, mesh):
        super().__init__()
        self._routes = routes
        self._mesh   = mesh

    def run(self) -> None:
        from app.path.face_grid_generator import compute_route_normals
        for route in self._routes:
            compute_route_normals(route, self._mesh)
        self.done.emit()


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
        'QMenu::item:selected{background:#0078d4;color:#ffffff;}'
        'QMenu::separator{height:1px;background:#d0d0d0;margin:2px 0;}'
    )

    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle('SmartGrid  -  3D Surface Grid & Pitch Mapper')
        self.resize(1600, 860)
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
        self._build_ui()
        self._build_menus()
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
        self._ribbon.path_mode_changed.connect(self._auto_set_direction)
        self._ribbon.connectors_changed.connect(self._on_connectors_changed)

        # Schedule viewer imports after the window is constructed. Mesh readers
        # are preloaded in a worker after viewer readiness.
        QTimer.singleShot(0, self._init_viewer)

    def _init_viewer(self) -> None:
        """Kick off background import worker; main thread stays live throughout."""
        self._import_worker = _ViewerImportWorker()
        self._import_worker.done.connect(self._create_viewer)
        self._import_worker.error.connect(self._on_viewer_import_error)
        self._import_worker.start()

    def _on_viewer_import_error(self, message: str) -> None:
        self._viewer_placeholder.setText('Viewer initialization failed.')
        self.statusBar().showMessage('Viewer initialization failed.')
        QMessageBox.critical(self, 'Viewer initialization error', message)

    def _on_connectors_changed(self, visible: bool) -> None:
        if self._viewer is not None:
            self._viewer.set_connectors_visible(visible)

    def _create_viewer(self) -> None:
        """Main-thread only: construct the Qt/VTK widget using warmed imports."""
        from app.ui.viewer import MeshViewer
        started = _startup_clock()
        # No empty MeshModel is needed. The load worker creates the model.
        try:
            self._viewer = MeshViewer()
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
        file_menu.addSeparator()
        file_menu.addAction('View Settings...', self._open_view_settings)
        file_menu.addAction('Exit', self.close)

        # Keep the fit shortcut without adding a camera item to View.
        fit_act = QAction('Fit All', self)
        fit_act.setShortcut('Ctrl+Home')
        fit_act.triggered.connect(lambda: self._viewer and self._viewer.fit_all())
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
        self._coverage_action = self._ribbon.coverage_check
        self._coverage_action.toggled.connect(self._show_coverage)


        export_menu = mb.addMenu('Export')
        export_menu.addAction('Export JSON...', self._export_json)
        export_menu.addAction('Export CSV...',  self._export_csv)
        export_menu.addAction('Export OLP...',  self._export_olp)
        export_menu.addAction('Export Mesh...', self._export_mesh)

        mb.addAction('Robot Settings', self._open_robot_manager)

        help_menu = mb.addMenu('Help')
        help_menu.addAction('How to Use SmartGrid...', self._show_help)
        help_menu.addAction('Path Generation Formulas...', self._show_formulas)
        help_menu.addAction('Robot Settings Help...', self._show_robot_settings_help)
        help_menu.addAction('View Settings Help...', self._show_view_settings_help)
        help_menu.addAction('Coverage Report...', self._coverage_report)
        help_menu.addSeparator()
        help_menu.addAction('GitHub Repository',
            lambda: QDesktopServices.openUrl(QUrl('https://github.com/sakrish205/SmartGrid')))
        help_menu.addSeparator()
        help_menu.addAction('About SmartGrid...', self._show_about)

    # ------------------------------------------------------------------
    # Robot profile helpers
    # ------------------------------------------------------------------

    def _ensure_coverage(self):
        if self._coverage_result is not None: return self._coverage_result
        if self._coverage_context is None or not self._current_routes: return None
        mesh, ids, standoff, pitch, label, region_names, up_axis = self._coverage_context
        try:
            from app.path.face_grid_coverage import estimate_coverage, estimate_visible_adaptive_coverage
            if label in ('Adaptive', 'Conform'):
                r=estimate_visible_adaptive_coverage(mesh,ids,region_names,up_axis,self._current_routes,
                        pitch,standoff,use_stored_normals=True)
            else:
                r=estimate_coverage(mesh,ids,self._current_routes,pitch,standoff,
                                    use_stored_normals=False)
            r['spray_length']=sum(float(np.linalg.norm(np.diff(p.points,axis=0),axis=1).sum())
                                  for route in self._current_routes for p in route.passes)
            r['connector_length']=sum(float(np.linalg.norm(np.diff(c.points,axis=0),axis=1).sum())
                                      for route in self._current_routes for c in route.connections)
            r['algorithm']=label; self._coverage_result=r
            return r
        except Exception as exc:
            QMessageBox.warning(self,'Coverage unavailable',str(exc)); return None

    def _show_coverage(self, visible):
        if self._viewer is None: return
        self._viewer.clear_coverage()
        if visible:
            r=self._ensure_coverage()
            if r is not None: self._viewer.show_coverage(self._coverage_context[0],r['states'])

    def _coverage_report(self):
        if self._worker or self._load_worker:
            self.statusBar().showMessage('Coverage report available after processing finishes.', 4000)
            return
        r=self._ensure_coverage()
        if r is None:
            QMessageBox.information(self,'Estimated coverage','Generate an Adaptive or Conform route first.'); return
        if 'reference_area' in r:
            percent = f"{r['percent']:.2f}%" if r['selected_area'] > 0 else 'N/A (no eligible faces)'
            details = (f"Estimated eligible-area coverage: {percent}\n"
                f"Eligible area: {r['selected_area']:,.1f} mm² ({r['eligible_faces']:,} faces)\n"
                f"Excluded/uncertain area: {r['excluded_area']:,.1f} mm² ({r['excluded_faces']:,} faces)\n"
                f"Common reference area: {r['reference_area']:,.1f} mm²\n"
                f"Eligible coverage credited against full reference: {r['reference_percent']:.2f}%\n"
                "Grey includes excluded/uncertain and unselected faces. Visibility is centroid-sampled; "
                "the open-shell side filter can exclude legitimate deep returns.\n")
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
                        "Slice lengths are diagnostics, not uncovered area. Inspect excluded surfaces and final clearance.\n")
        QMessageBox.information(self,'Estimated coverage',
            f"{r['algorithm']} | effective footprint {r['width']:.2f} mm\n"
            + details +
            f"Missed triangles: {r['missed_faces']:,}; partial: {r['partial_faces']:,}\n"
            f"Spray length: {r['spray_length']:,.1f} mm; connector length: {r['connector_length']:,.1f} mm\n"
            "Green = covered; red = missed; yellow = partial; grey = excluded/unselected.\n"
            "Sampled geometric estimate, not paint deposition, full occlusion or robot clearance certification.")

    def _open_robot_manager(self) -> None:
        from app.robot.robot_manager_dialog import RobotSettingsDialog
        dlg = RobotSettingsDialog(self)
        if dlg.exec() == QDialog.DialogCode.Accepted:
            self._ribbon.set_standoff_from_profile(get_active_profile())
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
        if active:
            self.statusBar().showMessage(
                'Select Faces — click a bounding box face. Camera rotation suspended.')
        else:
            self.statusBar().showMessage('Navigate — drag to rotate, scroll to zoom.')

    def eventFilter(self, obj, event) -> bool:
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
        self._save_view_settings()
        # Wait for any in-flight background QThread so Qt doesn't destroy it while
        # its run() is still executing (causes "QThread: Destroyed while thread is
        # still running" and can crash if the thread touches a since-freed widget).
        workers = [self._worker, self._load_worker, self._coll_worker,
                   self._norm_worker, self._import_worker, self._preload_worker, *self._zombie_workers]
        for worker in workers:
            if worker is not None and worker.isRunning():
                worker.wait()
        super().closeEvent(event)

    # ------------------------------------------------------------------
    # View settings dialog
    # ------------------------------------------------------------------

    def _set_mesh_view_maximized(self, enabled: bool) -> None:
        # Keep the camera and model intact; only hide the ribbon and status bar.
        self._ribbon_scroll.setVisible(not enabled)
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
        self._ribbon.flip_sweep_direction()


    # ------------------------------------------------------------------
    # File loading
    # ------------------------------------------------------------------

    def _open_file(self) -> None:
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
        for url in event.mimeData().urls():
            path = url.toLocalFile()
            if path.lower().endswith(self._MESH_EXTS):
                self._load(path)
                break

    def _load(self, filepath: str) -> None:
        if self._load_worker or self._worker:
            return
        dlg = _UpAxisDialog(filepath, self)
        if dlg.exec() != QDialog.DialogCode.Accepted:
            return
        up_axis = dlg.up_axis()

        self._clear_paths()
        self._selected_regions.clear()
        self._current_routes = []
        # Reset region buttons
        for region in ('TOP', 'BOTTOM', 'FRONT', 'REAR', 'LEFT', 'RIGHT'):
            self._ribbon.set_region_checked(region, False)
        self._ribbon.set_model_loaded(False)
        self.statusBar().showMessage(f'Reading {os.path.basename(filepath)}...')

        worker = _LoadWorker(filepath, up_axis)
        worker.progress.connect(self.statusBar().showMessage)
        worker.finished.connect(self._on_load_ready)
        worker.error.connect(self._on_load_error)
        self._load_worker = worker
        worker.start()

    def _on_load_ready(self, model) -> None:
        if self._load_worker:
            self._load_worker.deleteLater()
            self._load_worker = None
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

        self._ribbon.set_model_loaded(True)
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

        b = model.data.pyvista_mesh.bounds
        max_extent = max(b[1]-b[0], b[3]-b[2], b[5]-b[4])
        detected = _detect_unit(max_extent)
        self._ribbon.set_unit(detected)

        self.statusBar().showMessage(
            f'Loaded: {os.path.basename(model.data.source_path)}'
            f'  |  {n_faces:,} triangles  |  Unit: {detected} (auto-detected)'
            f'  —  click a bounding box face to select a region.'
        )

    def _on_load_error(self, message: str) -> None:
        if self._load_worker:
            self._load_worker.deleteLater()
            self._load_worker = None
        self._ribbon.set_model_loaded(bool(self._model and self._model.is_loaded))
        QMessageBox.critical(self, 'Load error', message)
        self.statusBar().showMessage('Load failed.')

    # ------------------------------------------------------------------
    # Bbox region selection
    # ------------------------------------------------------------------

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
            ('excluded', 'Click a bounding box face to exclude it (e.g. a hanger/mount point).')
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
            paint_speed_mmpm    = _SPEED_CURVE['max_mmpm'],   # overridden at OLP export time
        )

    def _on_generate(self) -> None:
        if self._model is None or not self._model.is_loaded:
            return
        if self._worker or self._load_worker or self._viewer is None:  # no concurrent model replacement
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
        if (path_target == 'mesh_flow' and self._selected_regions == _ALL_REGIONS) or (path_target != 'mesh_flow' and not self._selected_regions):
            QMessageBox.warning(self, 'Nothing to generate', 'Select at least one paintable region.')
            return
        self._clear_paths()
        self._last_params = self._build_params(path_target, spray_mm)
        if path_target == 'bbox':
            self._generate_bbox(spray_mm)
        elif path_target == 'adaptive':
            self._generate_face_grid_flat(spray_mm)
        elif path_target == 'conform':
            self._generate_face_grid_mesh(spray_mm)
        else:
            self._generate_mesh_flow(spray_mm)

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
                    from app.path.adaptive_refinement import FirstSurface, generate_improved_adaptive_route, classify_adaptive_regions
                    regions=classify_adaptive_regions(self._mesh,self._up)
                    pairs=[(r,regions[r]) for r,_ in pairs]
                    if any(not len(f) for _,f in pairs):
                        raise ValueError('At least one selected side has no forward-facing classified faces.')
                    locator=FirstSurface(self._mesh)
                    generator=generate_improved_adaptive_route
                    for region, faces in pairs:
                        route, grid_pts = generator(
                            region, faces, self._mesh, self._up,
                            spray_width_mm=self._spray,
                            direction_offset=self._offset,
                            waypoint_spacing_mm=self._wpt,
                            standoff_mm=self._standoff,
                            direction=self._direction,
                            _locator=locator,
                        )
                        rc = _fg_gen.get_face_grid_plane_corners(
                            region, faces, self._mesh, self._up, standoff_mm=0.0,
                        )
                        from app.ui.mesh_display_helpers import grid_sample_counts
                        counts = grid_sample_counts(grid_pts, self._direction)
                        print(f'Adaptive {region} pitch={self._spray:g} mm: '
                              f"valid={counts['valid']}, rejected={counts['invalid']}, "
                              f"isolated={counts['isolated']}, passes={len(route.passes)}, "
                              f"reasons={route._adaptive_sample_rejections}, recovery={route._adaptive_recovery}, "
                              f"refinement={route._adaptive_refinement}", flush=True)
                        results.append((route, grid_pts, rc))
                    print(f"Adaptive generation: {perf_counter()-started:.3f}s", flush=True)
                    self.finished.emit(results)
                except Exception as exc:
                    import traceback as _tb
                    self.error.emit(f'{type(exc).__name__}: {exc}\n{_tb.format_exc()}')

        def _on_adaptive_done(results):
            self._viewer.show_bbox(False)
            routes   = [r for r, _, _ in results]
            # Keep raw samples for the grid only; waypoint dots must be actual passes.
            adaptive = [(rc, gp, np.vstack([p.points for p in r.passes]))
                        for r, gp, rc in results]
            if len(routes)>1:
                from app.path.bbox_generator import merge_routes
                frames={r.region_id:(r.spray_normal, r.passes[0].tangent[0]) for r in routes}
                merged=merge_routes(routes)
                for p in merged.passes:
                    n,t=frames[p.region_id]
                    p.normals=np.tile(n,(len(p.points),1)); p.tangent=np.tile(t,(len(p.points),1))
                routes=[merged]
            self._on_route_ready(routes)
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

        worker = _AdaptiveWorker(pairs, mesh, up, spray_mm, offset, wpt_mm, standoff, direction)
        worker.finished.connect(_on_adaptive_done)
        worker.error.connect(self._on_route_error)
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

        from app.path.adaptive_refinement import classify_adaptive_regions
        classified = classify_adaptive_regions(mesh, up)
        pairs = [(r, classified[r]) for r in sorted(self._selected_regions)]
        if any(not len(faces) for _, faces in pairs):
            QMessageBox.warning(self, 'No faces', 'At least one selected side has no forward-facing classified faces.')
            return
        if not pairs:
            QMessageBox.warning(self, 'No faces', 'Selected regions have no classified faces.')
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
                    from app.path.adaptive_refinement import FirstSurface
                    from app.path.conform_refinement import generate_improved_conform_route
                    locator = FirstSurface(self._mesh)
                    generate = generate_improved_conform_route
                    for region, faces in self._pairs:
                        r = generate(
                            region, faces, self._mesh, self._up,
                            spray_width_mm=self._spray,
                            direction_offset=self._offset,
                            waypoint_spacing_mm=self._wpt,
                            standoff_mm=self._standoff,
                            direction=self._direction,
                            locator=locator, max_orientation_change_deg=max_angle,
                        )
                        routes.append(r)
                    print(f"Conform generation: {perf_counter()-started:.3f}s", flush=True)
                    print(f"Conform parameters: up_axis={self._up}; pitch={self._spray:g} mm; standoff={self._standoff:g} mm; direction={self._direction}; sweep_offset={self._offset}; max_orientation_change={max_angle:g} deg", flush=True)
                    for r in routes:
                        print(f"Conform {r.region_id}: {len(r.passes)} passes, {getattr(r, '_conform_rejected_chains', 0)} rejected chains; diagnostics={getattr(r, '_conform_diagnostics', {})}", flush=True)
                    self.finished.emit(routes)
                except Exception as exc:
                    import traceback as _tb
                    self.error.emit(f'{type(exc).__name__}: {exc}\n{_tb.format_exc()}')

        worker = _ConformWorker(pairs, mesh, up, spray_mm, standoff, offset, wpt_mm,
                                self._ribbon.get_direction())
        def _on_conform_done(routes):
            from app.path.conform_refinement import merge_improved_conform_routes, conform_generation_summary
            summary=conform_generation_summary(routes)
            empty=summary['empty_regions']
            if len(empty) == len(routes):
                self._on_route_error('No eligible Conform passes survived sampled clearance checks. Inspect the selected regions and standoff.')
                return
            merged=merge_improved_conform_routes(routes)
            merged._conform_generation_summary=summary
            self._on_route_ready([merged])
            if summary['review_required']:
                print(f'Conform candidate diagnostics: {summary}. Inspect coverage and clearance before use.', flush=True)
                bar=self.statusBar()
                bar.showMessage(bar.currentMessage()+' | Coverage limitations: see Help > Coverage Report.')
            if empty:
                QMessageBox.warning(self, 'Conform coverage limitations',
                    f'No eligible spray passes for: {", ".join(empty)}. Inspect coverage and connector clearance before use.')

        worker.finished.connect(_on_conform_done)
        worker.error.connect(self._on_route_error)
        self._worker = worker
        worker.start()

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
        worker.finished.connect(self._on_mesh_flow_route_ready)
        worker.error.connect(self._on_route_error)
        self._worker = worker
        worker.start()

    def _on_mesh_flow_route_ready(self, result: tuple[list[PaintRoute], list[str]]) -> None:
        """Mesh Flow's own completion slot: reports regions the worker dropped
        (no faces classified, or zero passes generated) — invisible to
        _on_route_ready's own empty_regions check once merge_routes has already
        collapsed multiple regions into one — then defers to the normal shared
        completion path for everything else (merge/stats/collision)."""
        routes, dropped = result
        if dropped:
            QMessageBox.warning(
                self, 'Some regions were skipped',
                'These regions produced no path and were skipped:\n  '
                + ', '.join(sorted(dropped))
                + '\n\nLikely too little surface area was classified into them on this geometry.',
            )
        self._on_route_ready(routes)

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

    def _on_route_ready(self, routes: list[PaintRoute]) -> None:
        self._ribbon.set_generating(False)
        if self._worker:
            try:
                self._worker.finished.disconnect()
                self._worker.error.disconnect()
            except RuntimeError:
                pass
            self._worker.deleteLater()
            self._worker = None
        if len(routes) > 1:
            from app.path import bbox_generator as _bbox_gen
            routes = [_bbox_gen.merge_routes(routes)]
        self._current_routes  = routes
        if self._ribbon.get_path_target() in ('adaptive','conform') and routes:
            arrays=[np.asarray(self._model.get_region_faces(r),dtype=int) for r in sorted(self._selected_regions)]
            ids=np.unique(np.concatenate(arrays)) if arrays else np.empty(0,dtype=int)
            label='Adaptive' if self._ribbon.get_path_target()=='adaptive' else 'Conform'
            self._coverage_context=(self._model.data.trimesh_mesh,ids,self._ribbon.get_standoff_mm(),self._ribbon.get_spray_width_mm(),label,tuple(sorted(self._selected_regions)),self._model.data.up_axis)
            if self._coverage_action.isChecked(): self._show_coverage(True)
        from app.path.collision import detect_overlaps, check_orientation
        is_mf = any(getattr(r, "_meshflow_pass_faces", None) is not None for r in routes)
        self._collision_ids = {} if is_mf else detect_overlaps(routes)
        profile = get_active_profile()
        if profile:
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
        empty_regions = [r.region_id for r in routes if r.total_passes == 0]
        if empty_regions:
            QMessageBox.warning(
                self, 'No passes generated',
                f"The following regions produced 0 passes:\n  {', '.join(empty_regions)}\n\n"
                "Try reducing the spray width or check that the correct up-axis was selected.",
            )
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
        if self._model and self._model.data and (not is_face_grid or automatic):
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
            self._coll_worker = _CollisionWorker(
                routes, self._model.data.trimesh_mesh,
                float(getattr(routes[0], '_meshflow_nominal_standoff', self._ribbon.get_standoff_mm())), automatic=automatic)
            self._coll_worker.finished.connect(self._on_collision_ready)
            self._coll_worker.error.connect(self._on_collision_error)
            self._coll_worker.start()

    def _on_collision_ready(self, result) -> None:
        if self.sender() is not getattr(self, "_coll_worker", None):
            return
        self._zombie_workers = [w for w in self._zombie_workers if w.isRunning()]
        collision_ids, suggested, collision_seconds = result
        if self._coll_worker:
            self._coll_worker.deleteLater()
            self._coll_worker = None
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
        if self.sender() is not getattr(self, "_coll_worker", None):
            return
        self._zombie_workers = [w for w in self._zombie_workers if w.isRunning()]
        if self._coll_worker:
            self._coll_worker.deleteLater()
            self._coll_worker = None
        total_passes = sum(r.total_passes for r in self._current_routes) if self._current_routes else 0
        total_conns  = sum(len(r.connections) for r in self._current_routes) if self._current_routes else 0
        self.statusBar().showMessage(
            f'Path generation complete  —  {total_passes} passes, {total_conns} connections.'
            '  ⚠ Collision check failed (see details).')
        print(f'SmartGrid collision check failed: {msg}', flush=True)
        QMessageBox.warning(self, 'Collision check failed',
            'The collision check could not complete — the path has been generated '
            'but collisions have not been verified.\n\n'
            f'Reason: {msg.splitlines()[0]}')

    def _refresh_route_display(self) -> None:
        if self._viewer is None or not self._current_routes:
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
        if needs_normals and self._norm_worker is None:
            self.statusBar().showMessage('Computing orientations…')
            self._norm_worker = _NormalsWorker(
                self._current_routes, self._model.data.trimesh_mesh)
            self._norm_worker.done.connect(self._on_normals_ready)
            self._norm_worker.start()
            return   # redraw triggered by _on_normals_ready
        self._viewer.show_route(
            self._current_routes,
            show_arrows=self._ribbon.is_show_arrows(),
            show_waypoints=self._viewer._colors.get('show_waypoint_markers', 'true') == 'true',
            collision_ids=self._collision_ids,
        )

    def _on_normals_ready(self) -> None:
        if self.sender() is not getattr(self, "_norm_worker", None):
            return
        if self._norm_worker:
            self._norm_worker.deleteLater()
            self._norm_worker = None
        self.statusBar().showMessage('Orientations ready.')
        self._refresh_route_display()

    def _on_route_error(self, message: str) -> None:
        self._ribbon.set_generating(False)
        if self._worker:
            try:
                self._worker.finished.disconnect()
                self._worker.error.disconnect()
            except RuntimeError:
                pass
            self._worker.deleteLater()
            self._worker = None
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
        self._zombie_workers = [w for w in self._zombie_workers if w.isRunning()]
        self._coverage_result = None
        self._coverage_context = None
        self._current_routes = []
        self._collision_ids = {}
        self._last_params = None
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
<h2 style="margin-top:0">SmartGrid — Quick Start</h2>

<h3>1 · Open a mesh</h3>
<p>Drag an <b>STL / OBJ / STEP</b> file onto the window, or use
<b>File › Open STL / OBJ / STEP…</b> (Ctrl+O).<br>
When prompted, pick the axis that points <em>up</em> in your file (Z is the
most common default).</p>

<h3>2 · Select mode and regions</h3>
<p>Click the bounding-box faces or ribbon region controls. Boundary Box, Adaptive and Conform include selected sides. Mesh Flow excludes checked sides: None requests all eligible sides; All excludes all sides.</p>
<ul><li>Boundary Box: axis-aligned raster.</li><li>Adaptive: visible-surface depth-grid raster.</li><li>Conform: actual mesh-plane slices with visible selected chains and local-normal offsets.</li><li>Mesh Flow: automatic regional raster direction, exterior envelope and validated linear strokes, combined into one global sequence.</li></ul>
<h3>3 · Robot settings and parameters</h3>
<p>Open Robot Settings directly from the menu bar. Save one configuration with spray speed, maximum orientation change, approach speed, optimal/minimum/maximum standoff and nozzle radius. Approach speed is stored only; application to controller export is deferred. Saved settings supply optimal standoff unless Custom is checked. Before settings are saved, standoff is editable. Regenerate after changing settings. Confirm model units, pitch (lane centre spacing), and positive Mesh Flow standoff. Pitch is a nominal spacing input; actual spacing depends on the mode. It is not a calibrated spray footprint. Boundary Box ignores standoff. Mesh Flow selects direction automatically and uses fitted knots rather than uniform waypoint resampling. Waypoint placement is automatic. Boundary Box uses essential endpoints; Adaptive and Conform retain geometry-critical knots; Mesh Flow uses fitted knots. Use File › View Settings › Waypoints to show or hide markers; this changes display only. Standoff remains available. Display › Show Coverage (below Show Connectors) shows the estimated coverage for Adaptive and Conform. Open Help › Coverage Report for details. The generated route pitch is used as an assumed footprint width, not a calibrated spray footprint. Grey surfaces are excluded or unselected.</p>
<h3>4 · Generate and inspect</h3>
<p>Generate the path. In Mesh Flow, the configured forward/reverse colours indicate painting direction, with separate colours for air travel and waypoints. Other modes retain their existing colours. Review validation flags separately. Arrows shows travel arrowheads along the ordered painting path and the existing outward orientation ticks. File &gt; View Settings groups controls in expandable categories. Direction &amp; Orientation changes the two marker colours independently without changing paint lines, connectors or waypoints. OK saves; Cancel restores the previous colours. Display &gt; Show Connectors hides only travel lines; waypoints, trajectory, collision checks and exports are unchanged.</p>
<h3>5 · Export and validate</h3>
<p>Use Export for JSON, CSV, path STL and available OLP formats. Global Mesh Flow OLP export remains preview-only. Resolve hard validation findings and review orientation warnings. TCP rotation checks are geometric, within each painting pass; they do not establish robot reachability, connector orientation, physical calibration or swept-volume safety. Validate in the target cell before execution.</p>
<h3>6 · Startup</h3>
<p>Mesh libraries preload after viewer readiness. Opening a file immediately may still wait for initialization. Optional exporters load on demand. See smartgrid.log for startup and mesh stage timings.</p>
<hr>
<p style="color:#555;font-size:11px">
For updates and full documentation visit the
<a href="https://github.com/sakrish205/SmartGrid">GitHub repository</a>.
</p>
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

    def _show_formulas(self) -> None:
        self._show_help_page('Path Generation Formulas', '<h2>Path generation — formulas and logic</h2><p>Conform retains conservative regional visibility filtering and tests additional bounded local spray directions for rejected standoff intervals. Rejected candidate chains and omitted slice lengths are recorded in the console and coverage report; empty selected regions still warn. Inspect estimated coverage and clearance independently. Candidate counts do not measure uncovered area.</p>\n<p>Lengths below use millimetres; confirm the model coordinate units before generating. P = nominal pitch input; h = standoff; n = outward unit direction; d = pass direction; s = spacing direction. Pitch is not a calibrated spray footprint. Actual spacing and offset semantics differ by mode.</p>\n<h3>1. Boundary Box</h3>\n<p>The selected face fixes coordinate x[a] = bbox_max[a] for a positive side, or bbox_min[a] for a negative side. The other two coordinates follow the pass and step axes; vertical swaps those axes. Actual step q = 0.85 P. For a span W ≤ q, use the midpoint; otherwise step positions are lo + q/2 + kq while below hi. Each pass runs between the two pass-axis bounds, with alternating direction. <b>Standoff is ignored in this generator</b>; the plane stays on the bounding-box face. This is not a surface offset or clearance guarantee.</p>\n<h3>2. Adaptive</h3>\n<p>From the selected basis faces, compute n = normalize(mean(face normals)); d = normalize(n × up), with an alternate axis when parallel; s = normalize(d × n). Use forward-facing vertices to define extents of d and s. Named sides use the signed canonical face-normal component &gt; 0; other selections use normal · n ≥ 0.</p>\n<p><b>Adaptive:</b> retains the regional grid and straight connector construction. The region score is 0.6 normal alignment + 0.4 normalized signed position, with forward-facing eligibility. Whole-mesh first-hit ray checks select the visible target q; open shells also restrict targets to the selected signed half. TCP = q + h n. Additional lane samples recover continuous visible intervals; gaps remain separate passes. Projected lane count is max(1, ceil(W/P)); actual projected pitch is W/N. For each accepted continuous interval start with endpoints; insert original sampled knots wherever directional depth error exceeds e = max(1e-8 mm, min(0.5 mm, 0.05h)). Nonmonotonic intervals retain their source knots. No fixed user waypoint interval is used. No gaps are merged. Sampling error is bounded only relative to the recovered samples, not the entire mesh. The half-model filter can exclude valid deep returns; exact curved-surface pitch and full coverage are not guaranteed.</p><p>Coverage is an area-weighted sampled footprint estimate on a common centroid-visible eligible region. Green is covered, yellow partial, red missed, grey excluded or unselected. It is not paint deposition or collision certification.</p>\n<h3>3. Conform</h3>\n\n<p><b>Conform:</b> slice the actual mesh with N = max(1, ceil(W/P)) centred planes in each selected named region. Keep eligible forward-facing triangles, apply the open-shell half restriction, and test subsegments against whole-mesh first-hit visibility. Stitch visible pieces without joining gaps. At each sample q use the outward normal from its slice faces (average coincident eligible faces), and form TCP = q + hn. If the nominal local-normal offset fails nearest-mesh standoff, try a bounded outward spray-axis correction away from the closest obstruction (at most 15 degrees, also capped by the configured orientation-change limit). The target stays on its selected slice. Re-run all existing sampled standoff and target-ray checks; adopt the corrected chain only when it preserves every previously validated slice interval and recovers additional interval length. Stored normals describe the actual outward spray axis, which may differ from the underlying face normal in recovered sections. Start each continuous chain with endpoints. Retain knots when interpolated TCP error exceeds min(0.3 mm, 0.05h) for positive h (0.3 mm at h=0), sampled normal interpolation error exceeds about 3 degrees, or endpoint normal change exceeds the configured orientation limit where additional source knots are available. Store local normals and orthogonal travel tangents. Recursively refine a chain if sampled nearest-surface deviation exceeds max(0.001 mm, min(1 mm, 0.1h)) for positive h, the target ray is blocked, or sampled interpolated spray-axis distance fails the same tolerance. Keep validated subchains. A failing raw slice interval is subdivided up to four additional levels (subject to a minimum interval size and a conservative distance bound) to recover usable portions without relaxing the checks. Compact only continuous recovered runs when the same checks pass again. Exclude remaining invalid intervals; do not bridge a rejected interval. Duplicate slice edges are removed. Multi-region endpoint ordering minimizes inter-region travel from the first region; identical TCP/normal passes are suppressed. Straight connector construction is unchanged. Deep legitimate surfaces can still be excluded. Sampled standoff and visibility are not continuous robot certification.</p>\n<h3>4. Mesh Flow</h3>\n<p>Checked named sides are exclusions. Eligible named-region overlaps are assigned using 0.75 times the normal component on the selected coordinate axis (without multiplying by side sign in the current code) + 0.25 times normalized signed side position, clipped to [-1,1]. Explicit triangle masks are preserved. Area-weighted geometry estimates a raster direction; d lies in the outward scan plane, s = normalize(n × d). Compare orthogonal candidate frames using up to five pilot lanes, preferring nonempty lanes, useful projected area and lower fragmentation.</p>\n<p>For projected span W, N = max(1, ceil(W/P)), q = W/N. With region centre c, lane k satisfies (x − c) · s = lo + (k + 0.5)q. Intersect triangles and retain selected intervals of the outermost envelope in n. Require h &gt; 0. Fit piecewise-linear support segments with tolerance e = min(5 mm, 0.1h). For envelope height H(u), fit a slope and shift its line outward by max(H − line); accept only if height error is within e and exterior clearance checks pass. Otherwise subdivide using directional target H + h + e/2, retaining only feasible joins. Clearance threshold = max(10 geometric epsilon, min(0.5 mm, 0.05h)).</p>\n<p>Directional standoff is measured along the spray axis, not nearest Euclidean distance. Waypoint positions are fitted knots, not uniformly spaced samples. Alternate passes; test bounded connector ordering and exterior recovery, then global continuity and stroke conflicts. Connectors are spray-off travel in Mesh Flow. Failed validation rejects the route; rejected intervals may leave coverage gaps. This is geometry preview, not coating or robot certification.</p>\n<h3>Automatic waypoints and orientation</h3><p>Boundary Box uses straight pass endpoints. Adaptive and Conform use geometry-dependent knots; Mesh Flow uses fitted knots. Internal probe resolution is independent of the number of final robot targets. Endpoints, required bends, local normals and spray/transfer boundaries remain represented. An adjacent source interval may still exceed an orientation limit, which is flagged rather than silently changed.</p><p>Geometric orientation uses tool Z = −n, X = normalized projected tangent, Y = Z × X, where frame construction is supported. Mesh Flow uses a regional outward direction and common raster tangent even on reverse passes. Travel arrows show path order, not tool orientation. Within-pass full frame rotation angle in degrees is acos(clamp((trace(RiᵀRj)−1)/2, −1, 1)) × 180/π; normal-change checks also apply. These checks are not robot joint or connector orientation validation.</p>\n<h3>Collision and export</h3><p>Positive-standoff Adaptive and Conform check full centreline segments for mesh intersection and nozzle-radius clearance in a background worker. Mesh Flow retains its own continuous geometric checks. Boundary Box and zero-standoff preview behavior remains historical. Geometry flags are not full robot certification. The nozzle approximation does not model the entire gun or robot. Non-watertight meshes can make inside/outside tests indeterminate. Review all findings and independently validate the physical cell and controller before execution. Mesh Flow global OLP output remains preview-only.</p>')

    def _show_robot_settings_help(self) -> None:
        self._show_help_page('Robot Settings Help', '<h2>Robot Settings</h2><p>Open <b>Robot Settings</b> directly from the menu bar. There is one saved configuration, not a profile manager.</p><p>Waypoint placement is automatic; no fixed waypoint interval is configured. Old fixed waypoint settings are ignored when loaded.</p><h3>Motion</h3><ul><li><b>Spray speed (mm/s):</b> used by the OLP “From Robot Settings” speed option, converted to mm/min by multiplying by 60. Does not change geometric waypoints.</li><li><b>Max orientation change (degrees):</b> threshold for geometric within-pass orientation warnings. Also guides Conform normal-knot retention where source knots permit. Does not automatically correct all orientation violations and is not a joint limit.</li><li><b>Approach speed (mm/s):</b> stored for future integration; current exporters do not use it.</li></ul><h3>Standoff</h3><ul><li><b>Optimal standoff (mm):</b> supplies the default ribbon distance when Custom is unchecked. Adaptive and Original Conform use a regional normal; Conform uses local surface normals; Mesh Flow uses directional offset; Boundary Box ignores it.</li><li><b>Minimum standoff (mm):</b> lower range limit for the saved-setting ribbon control.</li><li><b>Maximum standoff (mm):</b> upper range limit for that control. Save requires minimum ≤ optimal ≤ maximum. Custom overrides the saved range; it is not a safety authorization.</li></ul><h3>Collision</h3><p><b>Nozzle radius (mm):</b> enters geometric near-miss/clearance checks. It is not a complete gun-body or swept-volume model.</p><h3>Save and use</h3><p>Save persists the single configuration and migrates an active legacy profile while retaining hidden values. Cancel leaves stored settings untouched. With no saved configuration, manual standoff remains editable when a mesh is loaded. Regenerate after changing geometric settings. Use calibrated process values, not example defaults. Robot reachability, joint limits, physical TCP and fixture clearance require separate validation.</p>')

    def _show_view_settings_help(self) -> None:
        self._show_help_page('View Settings Help', '<h2>View Settings</h2><p>Open File › View Settings. Click a category header to expand or collapse it. Scroll if needed; the buttons remain below the categories. The dialog can be resized or maximized. For a larger mesh viewport, press F11 or choose Maximize Mesh View in the viewport context menu; repeat to restore the ribbon and status bar.</p><ul><li><b>Model &amp; Environment:</b> background, mesh surface, bounding box and grid line colours.</li><li><b>Path &amp; Connectors:</b> forward/reverse pass colours, connector colour and pass thickness.</li><li><b>Direction &amp; Orientation:</b> independent travel arrow and tool orientation marker colours, and arrow thickness. Changing marker colours does not recolour the passes or connectors.</li><li><b>Waypoints:</b> colour, size and Show waypoint markers (display only).</li><li><b>Face Selection:</b> selected and excluded face colours.</li><li><b>Mesh Display:</b> Solid, Solid + Edges or Wireframe.</li></ul><p>Click colour swatches to choose colours. Changes preview live. OK saves the current preferences; Cancel or Escape restores the original preview. Reset to defaults restores the default values in the preview; OK commits them. Colour and mesh-style controls are display-only. Marker visibility does not alter geometry, validation or exports. Show Connectors hides connector lines only.</p>')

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
<p>Robotic spray-paint toolpath planner for STL, OBJ and STEP meshes.<br>
Supports Boundary Box, Adaptive, Conform and Mesh Flow path modes
with JSON / CSV / OLP export.</p>
<p><a href="https://github.com/sakrish205/SmartGrid">github.com/sakrish205/SmartGrid</a></p>
''')
        tb.setMaximumHeight(160)
        vl.addWidget(tb)

        btns = QDialogButtonBox(QDialogButtonBox.StandardButton.Close)
        btns.button(QDialogButtonBox.StandardButton.Close).clicked.connect(dlg.accept)
        vl.addWidget(btns)
        dlg.exec()

    # ------------------------------------------------------------------
    # Export
    # ------------------------------------------------------------------

    def _export_json(self) -> None:
        if not self._current_routes:
            QMessageBox.warning(self, 'Nothing to export', 'Generate a path first.')
            return
        path, _ = QFileDialog.getSaveFileName(self, 'Export JSON', '', 'JSON (*.json)')
        if not path:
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
        if not self._current_routes:
            QMessageBox.warning(self, 'Nothing to export', 'Generate a path first.')
            return
        path, _ = QFileDialog.getSaveFileName(self, 'Export CSV', '', 'CSV (*.csv)')
        if not path:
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

    def _export_mesh(self) -> None:
        if not self._current_routes:
            QMessageBox.warning(self, 'Nothing to export', 'Generate a path first.')
            return
        path, _ = QFileDialog.getSaveFileName(self, 'Export Mesh', '', 'STL (*.stl)')
        if not path:
            return
        if not path.lower().endswith('.stl'):
            path += '.stl'
        self.statusBar().showMessage('Exporting toolpath...')
        try:
            from app.export.mesh_export import export_route_mesh
            export_route_mesh(self._current_routes, path)
            self.statusBar().showMessage(f'Exported: {path}')
        except Exception as exc:
            QMessageBox.critical(self, 'Export error', str(exc))
            self.statusBar().showMessage('Export failed.')

    _OLP_FORMATS = {
        'ABB RAPID (.mod)':          ('abb_rapid', 'ABB RAPID (*.mod)',      '.mod'),
        'Fanuc TP / Karel (.LS)':    ('fanuc_ls',  'Fanuc LS (*.ls)',        '.ls'),
        'Dürr EcoScreen (.tid/.tip)': ('durr',      'Dürr EcoScreen (*.tid)', '.tid'),
        'CAD 3D Curve (.dxf)':        ('cad_dxf',   'AutoCAD DXF (*.dxf)',    '.dxf'),
        'RoboDK (6-col curve CSV)':  ('robodk',    'CSV (*.csv)',            '.csv'),
        'Visual Components (CSV)':   ('vc',        'CSV (*.csv)',            '.csv'),
        'DELMIA (APT text)':         ('delmia',    'APT (*.apt)',            '.apt'),
        'G-code (CNC / Robot)':      ('gcode',     'G-code (*.nc)',          '.nc'),
    }

    def _export_olp(self) -> None:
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

        profile_speed = (profile.tcp_spray_speed_mmps * 60.0) if profile else None
        dlg = _OlpExportDialog(self._OLP_FORMATS, profile_speed_mmpm=profile_speed, parent=self)
        if dlg.exec() != QDialog.DialogCode.Accepted:
            return

        fmt_label, speed_mode, custom_speed = dlg.values()
        fmt_key, file_filter, ext = self._OLP_FORMATS[fmt_label]

        path, _ = QFileDialog.getSaveFileName(self, f'Export {fmt_label}', '', file_filter)
        if not path:
            return
        if not path.lower().endswith(ext):
            path += ext

        # Build per-pass speeds map (auto) or None (custom → fixed)
        if speed_mode == 'auto':
            speeds_map: dict[int, np.ndarray] = {
                p.id: _compute_dynamic_speeds(p.points)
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
                fixed = _SPEED_CURVE['max_mmpm']
            params = _dc_replace(params, paint_speed_mmpm=fixed)

        self.statusBar().showMessage('Exporting OLP...')
        try:
            fn = _olp_exporter(fmt_key)
            fn(self._current_routes, path, params=params, speeds_map=speeds_map)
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

