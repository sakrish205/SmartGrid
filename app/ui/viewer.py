"""PyVista QtInteractor wrapper. Owns ALL VTK actors — never let them go out of scope."""
from __future__ import annotations
from typing import Callable, Optional, TYPE_CHECKING

import numpy as np
import pyvista as pv
from pyvistaqt import QtInteractor
from PySide6.QtWidgets import QWidget, QVBoxLayout, QHBoxLayout, QMenu
from PySide6.QtGui import QAction
from PySide6.QtCore import Qt
from shiboken6 import isValid

try:
    from vtkmodules.vtkRenderingCore import vtkCellPicker
except ImportError:
    from vtk import vtkCellPicker   # older installs

if TYPE_CHECKING:
    from app.mesh.preprocessor import MeshData
    from app.path.path_model import PaintRoute
from app.ui.view_settings_dialog import DEFAULTS as _COLOR_DEFAULTS
from app.ui.mesh_display_helpers import apply_mesh_style, adaptive_marker_points


def make_viewport_menu(parent):
    menu = QMenu(parent)
    menu.setStyleSheet(
        'QMenu{background:#ffffff;border:1px solid #c0c0c0;font-size:11px;'
        'font-family:"Segoe UI",Arial;color:#1f1f1f;}'
        'QMenu::item{padding:4px 20px 4px 10px;}'
        'QMenu::item:selected:enabled{background:#0078d4;color:#fff;}'
        'QMenu::item:disabled{background:transparent;color:#737373;}'
        'QMenu::separator{height:1px;background:#d0d0d0;margin:2px 0;}'
    )
    return menu


def _hex_to_rgb(hex_color: str) -> tuple:
    c = hex_color.lstrip('#')
    return tuple(int(c[i:i+2], 16) / 255.0 for i in (0, 2, 4))


def _render_plane_quad(plotter, corners, color, fill_opacity, line_width):
    """Add a filled quad + its boundary edges to plotter. Returns (fill_actor, edge_actor) or None."""
    if corners is None or len(corners) != 4:
        return None
    faces = np.array([[4, 0, 1, 2, 3]], dtype=np.int_)
    quad  = pv.PolyData(corners.astype(float), faces)
    act_fill = plotter.add_mesh(
        quad, color=color, opacity=fill_opacity,
        show_edges=False, lighting=False, reset_camera=False,
    )
    edges = quad.extract_feature_edges(
        boundary_edges=True, non_manifold_edges=False,
        feature_edges=False, manifold_edges=False,
    )
    act_edge = plotter.add_mesh(
        edges, color=color, line_width=line_width,
        lighting=False, reset_camera=False,
    )
    return act_fill, act_edge


class MeshViewer(QWidget):
    """3D viewer: bbox clicking, manual face picking, route display."""

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)

        self._colors: dict[str, str] = dict(_COLOR_DEFAULTS)

        self._closing = False
        self.plotter = QtInteractor(self)
        self.plotter.set_background(self._colors['background'])
        viewport_row = QHBoxLayout()
        viewport_row.setContentsMargins(0, 0, 0, 0)
        viewport_row.setSpacing(0)
        layout.addLayout(viewport_row)
        viewport_row.addWidget(self.plotter, 1)

        self._actors: dict[str, object] = {}
        self._show_connectors = True
        self._mesh_data: Optional[MeshData] = None
        self._bbox_solid_mesh: Optional[pv.PolyData] = None
        self._picking_mode: str = 'none'
        self._select_mode: bool = False
        self._saved_interactor_style = None
        from app.ui.view_cube import ViewCube
        self._cube_regions = {}
        self._view_cube = ViewCube(self)
        # The cube is a compact sibling overlay, never a layout column.
        self._view_cube.attach_to_viewport(self.plotter)

        # VTK observer handles (two per mode: press + release)
        self._obs_press:   Optional[int] = None
        self._obs_release: Optional[int] = None
        self._press_pos:   Optional[tuple] = None

        self.setContextMenuPolicy(Qt.ContextMenuPolicy.CustomContextMenu)
        self.customContextMenuRequested.connect(self._show_view_menu)

    def shutdown(self) -> None:
        """Close the native renderer once, on the GUI thread, before Qt teardown."""
        if self._closing:
            return
        panel = getattr(self, '_v74_panel', None)
        if panel is not None:
            panel.invalidate()
            panel.guard.stop()
        self._closing = True
        if isValid(self._view_cube):
            self._view_cube.shutdown()
        if isValid(self.plotter):
            self.plotter.removeEventFilter(self)
            self._remove_vtk_observers()
            # QtInteractor owns its interactor, timers and render-window finalization.
            self.plotter.close()

    # ------------------------------------------------------------------
    # View context menu
    # ------------------------------------------------------------------

    def _show_view_menu(self, pos) -> None:
        menu = make_viewport_menu(self)
        populate = getattr(self, '_standard_context_actions', None)
        if populate is not None:
            populate(menu)
        menu.addAction('Fit All', self.fit_all)
        maximize_action = self.window().findChild(QAction, 'maximizeMeshViewAction')
        if maximize_action is not None:
            menu.addSeparator()
            menu.addAction(maximize_action)
        menu.exec(self.mapToGlobal(pos))

    # ------------------------------------------------------------------
    # Mesh loading
    # ------------------------------------------------------------------

    def clear_coverage(self):
        actor = self._actors.pop('coverage_preview', None)
        if actor is not None:
            self.plotter.remove_actor(actor, render=False)
        self.restore_base_mesh()

    def restore_base_mesh(self):
        """Restore the existing source actor without resetting camera or selection."""
        base = self._actors.get('base_mesh')
        if base is not None and 'coverage_preview' not in self._actors:
            # A removed overlay must not leave the source hidden. Reattach the
            # existing actor if a renderer operation detached it.
            if not any(a is base for a in self.plotter.renderer.actors.values()):
                self.plotter.add_actor(base, name='smartgrid_base_mesh', reset_camera=False, render=False, pickable=bool(base.GetPickable()))
            base.SetVisibility(True)
        self.plotter.render()

    def show_coverage(self, mesh, states):
        self.clear_coverage()
        from app.ui.coverage_display import coverage_surface
        surface=coverage_surface(mesh,states)
        actor = self.plotter.add_mesh(surface, name='smartgrid_coverage_preview', scalars='coverage_rgb', rgb=True,
                                     preference='cell', reset_camera=False, render=False)
        actor.SetPickable(False)
        apply_mesh_style(actor, self._colors.get('mesh_display', 'solid'))
        self._actors['coverage_preview'] = actor
        base = self._actors.get('base_mesh')
        if base is not None:
            self._coverage_base_visibility = base.GetVisibility()
            base.SetVisibility(False)
        self.plotter.render()

    def load_mesh(self, mesh_data: MeshData) -> None:
        """Display mesh + tight green wireframe box + invisible picking box + axes."""
        self._remove_vtk_observers()
        panel = getattr(self, '_v74_panel', None)
        if panel is not None: panel.invalidate()
        self.plotter.clear()
        self._actors.clear()
        self._cube_regions.clear()
        self._mesh_data = mesh_data
        self._bbox_solid_mesh = None
        self._picking_mode = 'none'

        # Solid mesh — fully opaque so hardware depth-buffer picks work
        actor_mesh = self.plotter.add_mesh(
            mesh_data.pyvista_mesh,
            name='smartgrid_base_mesh',
            color=self._colors['mesh'],
            opacity=1.0,
            show_edges=False,
            lighting=True,
            reset_camera=False, render=False,
        )
        self._actors['base_mesh'] = actor_mesh
        actor_mesh.SetPickable(False)
        apply_mesh_style(actor_mesh, self._colors.get('mesh_display', 'solid'))

        # Wireframe bbox cage — proper rectangular box, not mesh outline
        bounds = mesh_data.pyvista_mesh.bounds
        pad = max(bounds[1]-bounds[0], bounds[3]-bounds[2], bounds[5]-bounds[4]) * 0.001
        padded = (
            bounds[0]-pad, bounds[1]+pad,
            bounds[2]-pad, bounds[3]+pad,
            bounds[4]-pad, bounds[5]+pad,
        )
        bbox_box = pv.Box(bounds=bounds)
        actor_wire = self.plotter.add_mesh(
            bbox_box.extract_feature_edges(),
            color=self._colors['bbox_wire'],
            line_width=2.5,
            reset_camera=False, render=False,
        )
        self._actors['bbox_wire'] = actor_wire
        actor_wire.SetPickable(False)

        # Near-invisible solid box — click target for bbox mode
        self._bbox_solid_mesh = pv.Box(bounds=padded)
        actor_box = self.plotter.add_mesh(
            self._bbox_solid_mesh,
            opacity=0.05,          # tiny but in depth buffer — needed for picking
            show_edges=False,
            reset_camera=False, render=False,
        )
        self._actors['bbox_solid'] = actor_box
        actor_box.SetPickable(True)

        self.plotter.reset_camera(render=False)
        self.plotter.render()
        self._view_cube.activate()
        self._view_cube._home()
        self.fit_all()
        self._view_cube._sync()

    # ------------------------------------------------------------------
    # VTK observer helpers (reliable single-click with drag detection)
    # ------------------------------------------------------------------

    def _get_vtk_iren(self):
        """Return the raw VTK interactor regardless of pyvistaqt version."""
        iren = getattr(self.plotter, 'iren', None)
        if iren is None:
            return None
        # pyvistaqt >= 0.11 wraps VTK interactor; the raw one is at .interactor
        raw = getattr(iren, 'interactor', None)
        if raw is not None and hasattr(raw, 'AddObserver'):
            return raw
        # Fallback: iren itself might already be the raw VTK interactor
        if hasattr(iren, 'AddObserver'):
            return iren
        return None

    def _remove_vtk_observers(self) -> None:
        raw = self._get_vtk_iren()
        if raw is None:
            return
        for oid in (self._obs_press, self._obs_release):
            if oid is not None:
                try:
                    raw.RemoveObserver(oid)
                except Exception:
                    import logging
                    logging.getLogger(__name__).debug("VTK observer removal failed", exc_info=True)
        self._obs_press = None
        self._obs_release = None

    def _install_vtk_observers(
        self,
        on_click: Callable[[tuple], None],
    ) -> None:
        """Install press+release observers for face picking."""
        self._remove_vtk_observers()
        raw = self._get_vtk_iren()
        if raw is None:
            return

        def _press(obj, event):
            self._press_pos = raw.GetEventPosition()

        def _release(obj, event):
            if self._press_pos is None:
                return
            pos = raw.GetEventPosition()
            press = self._press_pos
            self._press_pos = None
            if self._select_mode:
                # Treat as click only if mouse moved less than 5 px (not a drag)
                if max(abs(pos[0] - press[0]), abs(pos[1] - press[1])) < 5:
                    on_click(pos)

        self._obs_press   = raw.AddObserver('LeftButtonPressEvent',   _press,   1.0)
        self._obs_release = raw.AddObserver('LeftButtonReleaseEvent', _release, 1.0)

    def set_select_mode(self, active: bool) -> None:
        """Toggle select mode. Swaps the interactor style so camera does not
        rotate while Select Faces is active."""
        self._select_mode = active
        cube = getattr(self, '_view_cube', None)
        if cube is not None:
            cube.setEnabled(not active)
            if self._mesh_data is not None:
                cube.activate()
        raw = self._get_vtk_iren()
        if raw is None:
            self.plotter.render()
            return
        if active:
            # Save current style and replace with a passive one (no camera moves)
            if self._saved_interactor_style is None:
                self._saved_interactor_style = raw.GetInteractorStyle()
            from vtkmodules.vtkInteractionStyle import vtkInteractorStyleUser
            raw.SetInteractorStyle(vtkInteractorStyleUser())
        else:
            if self._saved_interactor_style is not None:
                raw.SetInteractorStyle(self._saved_interactor_style)
                self._saved_interactor_style = None
        self.plotter.render()

    def show_bbox(self, visible: bool) -> None:
        """Show or hide the bounding box wire cage and solid click target."""
        for key in ('bbox_wire', 'bbox_solid'):
            actor = self._actors.get(key)
            if actor is not None:
                actor.SetVisibility(visible)
        self.plotter.render()

    # Plane colours — match legend entries
    _FACE_PLANE_COLOR  = '#1976D2'   # blue  — Face Plane  (bbox face, zero standoff)
    _SPRAY_PLANE_COLOR = '#ff3300'   # red   — Spray Plane (robot path at standoff)

    def show_face_grid_planes(
        self,
        ref_corners: np.ndarray | None,
        standoff_corners: np.ndarray | None,
        step_spacing: float = 0.0,
        show_grid: bool = False,
        clear: bool = True,
        suffix: str = '',
    ) -> None:
        """Show optional nominal reference overlays only when Grid is enabled.

        clear=False + unique suffix lets callers stack planes (one per region).
        """
        if clear:
            for key in list(k for k in self._actors if k.startswith('face_grid_')):
                old = self._actors.pop(key, None)
                if old is not None:
                    self.plotter.remove_actor(old)

        pair_ref = _render_plane_quad(self.plotter, ref_corners,      self._FACE_PLANE_COLOR,  0.12, 2.5) if show_grid else None
        pair_std = _render_plane_quad(self.plotter, standoff_corners, self._SPRAY_PLANE_COLOR, 0.22, 2.5) if show_grid else None

        if pair_ref:
            self._actors[f'face_grid_ref_fill{suffix}'] = pair_ref[0]
            self._actors[f'face_grid_ref_edge{suffix}'] = pair_ref[1]
        if pair_std:
            self._actors[f'face_grid_fill{suffix}'] = pair_std[0]
            self._actors[f'face_grid_edge{suffix}'] = pair_std[1]

        if show_grid and step_spacing > 0:
            for corners, color, base_key in (
                (ref_corners,      self._FACE_PLANE_COLOR,  'face_grid_ref_grid'),
                (standoff_corners, self._SPRAY_PLANE_COLOR, 'face_grid_spray_grid'),
            ):
                if corners is None:
                    continue
                gm = _make_plane_grid(corners, step_spacing)
                if gm is not None and gm.n_points > 0:
                    act = self.plotter.add_mesh(
                        gm, color=color, opacity=0.85, line_width=1.5,
                        lighting=False, reset_camera=False,
                    )
                    self._actors[f'{base_key}{suffix}'] = act

        self.plotter.render()

    def show_adaptive_grid(
        self,
        ref_corners: np.ndarray | None,
        grid_pts: np.ndarray,
        show_grid: bool = False,
        clear: bool = True,
        suffix: str = '',
        route_points: np.ndarray | None = None,
    ) -> None:
        """Adaptive mode: optional blue ref plane + curved red intersection-grid lines.

        grid_pts shape (n_h, n_v, 3) — H×V intersection samples.
        Improved Adaptive supplies route_points so rejected samples are not
        represented as actual spray waypoints; Original retains its display.
        Red flat plane is replaced by H-direction + V-direction polylines
        through their sampled 3D depths (visible only when show_grid=True).
        """
        if clear:
            for key in list(k for k in self._actors if k.startswith('face_grid_')):
                old = self._actors.pop(key, None)
                if old is not None:
                    self.plotter.remove_actor(old)

        pair_ref = _render_plane_quad(self.plotter, ref_corners, self._FACE_PLANE_COLOR, 0.12, 2.5) if show_grid else None
        if pair_ref:
            self._actors[f'face_grid_ref_fill{suffix}'] = pair_ref[0]
            self._actors[f'face_grid_ref_edge{suffix}'] = pair_ref[1]

        if grid_pts is not None and grid_pts.size > 0:
            valid = adaptive_marker_points(grid_pts, route_points)
            if route_points is None and len(valid):
                self._actors[f'face_grid_adaptive_wpts{suffix}'] = self.plotter.add_mesh(
                    pv.PolyData(valid), color=self._colors.get('waypoint','#FFD700'),
                    point_size=float(self._colors.get('waypoint_size','8.0')),
                    render_points_as_spheres=True, lighting=False, reset_camera=False)
                self._actors[f'face_grid_adaptive_wpts{suffix}'].SetVisibility(self._colors.get('show_waypoint_markers', 'true') == 'true')
            if show_grid:
                lines=[]
                for lane in list(grid_pts) + list(grid_pts.transpose(1,0,2)):
                    good=np.isfinite(lane).all(axis=1)
                    lines.extend(run for run in np.split(lane,np.flatnonzero(good[1:]!=good[:-1])+1)
                                 if len(run)>=2 and np.isfinite(run).all())
                if lines:
                    self._actors[f'face_grid_adaptive_grid{suffix}'] = self.plotter.add_mesh(
                        _make_multiline(lines), color=self._SPRAY_PLANE_COLOR,
                        opacity=.85,line_width=1.5,lighting=False,reset_camera=False)

        self.plotter.render()

    def show_face_grid_plane(self, corners: np.ndarray | None) -> None:
        """Show only the Spray Plane (red) — convenience wrapper."""
        self.show_face_grid_planes(ref_corners=None, standoff_corners=corners, show_grid=True)

    # ------------------------------------------------------------------
    # Bbox clicking (default mode)
    # ------------------------------------------------------------------

    def enable_bbox_clicking(self, callback: Callable[[str], None]) -> None:
        """Click a bbox face → callback(region_name).  Mesh is not pickable."""
        if self._mesh_data is None:
            return

        if 'base_mesh' in self._actors:
            self._actors['base_mesh'].SetPickable(False)
        if 'bbox_solid' in self._actors:
            self._actors['bbox_solid'].SetPickable(True)

        bbox_bounds = self._mesh_data.pyvista_mesh.bounds
        up_axis     = self._mesh_data.up_axis
        box_actor   = self._actors.get('bbox_solid')

        picker = vtkCellPicker()
        picker.SetTolerance(0.005)
        if box_actor is not None:
            picker.AddPickList(box_actor)
            picker.PickFromListOn()
        self._cell_picker = picker

        def on_click(pos):
            picker.Pick(pos[0], pos[1], 0, self.plotter.renderer)
            if picker.GetCellId() >= 0:
                pt = picker.GetPickPosition()
                region = _centroid_to_region(pt, bbox_bounds, up_axis)
                if region:
                    callback(region)

        self._install_vtk_observers(on_click)
        self._picking_mode = 'bbox'
        self.plotter.render()

    # ------------------------------------------------------------------
    # Face picking (Pick Faces button)
    # ------------------------------------------------------------------

    def enable_face_picking(self, callback: Callable[[int], None]) -> None:
        """Click a mesh triangle → callback(face_id).  Bbox is not pickable."""
        if 'base_mesh' in self._actors:
            self._actors['base_mesh'].SetPickable(True)
        if 'bbox_solid' in self._actors:
            self._actors['bbox_solid'].SetPickable(False)

        picker = vtkCellPicker()
        picker.SetTolerance(0.005)
        self._cell_picker = picker

        def on_click(pos):
            picker.Pick(pos[0], pos[1], 0, self.plotter.renderer)
            cid = picker.GetCellId()
            if cid >= 0:
                # Only accept picks that land on the base mesh (not grids, etc.)
                if picker.GetActor() is self._actors.get('base_mesh'):
                    callback(int(cid))

        self._install_vtk_observers(on_click)
        self._picking_mode = 'face'
        self.plotter.render()

    def disable_picking(self) -> None:
        self._remove_vtk_observers()
        self._picking_mode = 'none'

    # ------------------------------------------------------------------
    # Bbox face highlights (yellow) — mesh is never touched
    # ------------------------------------------------------------------

    def highlight_bbox_region(self, region: str, selected: bool, negative: bool = False) -> None:
        """negative=True paints the Mesh Flow exclusion color instead of the
        normal inclusive-selection color (self._colors['face_highlight'])."""
        if selected and self._mesh_data is not None:
            self._cube_regions[region] = bool(negative)
        else:
            self._cube_regions.pop(region, None)
        self._view_cube.update()
        key = f'bbox_face_{region}'
        if key in self._actors:
            self.plotter.remove_actor(self._actors.pop(key))

        if selected and self._mesh_data is not None:
            face_mesh = _make_bbox_face(
                region,
                self._mesh_data.pyvista_mesh.bounds,
                self._mesh_data.up_axis,
            )
            if face_mesh is not None:
                color_key = 'face_highlight_negative' if negative else 'face_highlight'
                actor = self.plotter.add_mesh(
                    face_mesh,
                    color=self._colors[color_key],
                    opacity=0.45,
                    show_edges=True,
                    edge_color='#FFC107',
                    line_width=2.0,
                    lighting=False,
                    backface_culling=False,
                    reset_camera=False,
                )
                # Polygon offset: render the quad in front of coincident mesh
                # triangles without physically moving it (no visible gap).
                m = actor.GetMapper()
                m.SetResolveCoincidentTopologyToPolygonOffset()
                m.SetRelativeCoincidentTopologyPolygonOffsetParameters(-2.0, -2.0)
                self._actors[key] = actor

        self.plotter.render()

    def clear_bbox_selection(self) -> None:
        self._cube_regions.clear()
        self._view_cube.update()
        keys = [k for k in list(self._actors.keys()) if k.startswith('bbox_face_')]
        for k in keys:
            self.plotter.remove_actor(self._actors.pop(k))
        self.plotter.render()

    # ------------------------------------------------------------------
    # Grid / net overlay on bbox faces
    # ------------------------------------------------------------------

    def show_bbox_grid(
        self,
        region: str,
        bounds,
        up_axis: int,
        h_mm: float,
        v_mm: float,
    ) -> None:
        """Draw a white grid net on the bbox face at h_mm × v_mm cell size."""
        key = f'bbox_grid_{region}'
        if key in self._actors:
            self.plotter.remove_actor(self._actors.pop(key))

        lines = _make_grid_lines(region, bounds, up_axis, h_mm, v_mm)
        if lines is None or lines.n_points == 0:
            return

        actor = self.plotter.add_mesh(
            lines,
            color=self._colors['grid'],
            opacity=0.75,
            line_width=1.2,
            reset_camera=False,
        )
        self._actors[key] = actor
        self.plotter.render()

    def clear_bbox_grid(self, region: Optional[str] = None) -> None:
        """Remove grid for one region (or all if region is None)."""
        if region is not None:
            key = f'bbox_grid_{region}'
            if key in self._actors:
                self.plotter.remove_actor(self._actors.pop(key))
        else:
            keys = [k for k in list(self._actors.keys()) if k.startswith('bbox_grid_')]
            for k in keys:
                self.plotter.remove_actor(self._actors.pop(k))
        self.plotter.render()

    # ------------------------------------------------------------------
    # Mesh face highlight (blue — only for manual Pick Faces mode)
    # ------------------------------------------------------------------

    def highlight_mesh_faces(self, selected_face_ids: np.ndarray) -> None:
        """Overlay selected faces in blue; base mesh actor is NEVER replaced (picker stays valid)."""
        if self._mesh_data is None:
            return

        # Remove only the selection overlay — never remove base_mesh
        if 'sel_mesh' in self._actors:
            self.plotter.remove_actor(self._actors.pop('sel_mesh'))

        base_actor = self._actors.get('base_mesh')
        if base_actor is None:
            self.plotter.render()
            return

        if len(selected_face_ids) == 0:
            # Restore full opacity and user-configured mesh color
            base_actor.GetProperty().SetOpacity(1.0)
            base_actor.GetProperty().SetColor(*_hex_to_rgb(self._colors.get('mesh', '#78909c')))
        else:
            # Dim the base so selected faces stand out
            base_actor.GetProperty().SetOpacity(0.35)

            sel = self._mesh_data.pyvista_mesh.extract_cells(selected_face_ids)
            actor_sel = self.plotter.add_mesh(
                sel, color='#42A5F5', opacity=1.0,
                show_edges=False, lighting=True,
                backface_culling=False, reset_camera=False,
            )
            self._actors['sel_mesh'] = actor_sel
            actor_sel.SetPickable(False)
            apply_mesh_style(actor_sel, self._colors.get('mesh_display', 'solid'))

        self.plotter.render()

    def clear_mesh_highlight(self) -> None:
        self.highlight_mesh_faces(np.array([], dtype=np.int64))

    def highlight_selection(self, ids: np.ndarray) -> None:
        self.highlight_mesh_faces(ids)

    def clear_highlight(self) -> None:
        self.clear_mesh_highlight()

    # ------------------------------------------------------------------
    # Route visualisation
    # ------------------------------------------------------------------

    def show_route(
        self,
        routes: list[PaintRoute],
        show_arrows: bool = False,
        show_waypoints: bool = False,
        collision_ids: dict[int, str] | None = None,
    ) -> None:
        self.clear_route(render=False)

        # Arrow size — 2% of the longest bbox extent, clamped to a sensible range
        if self._mesh_data is not None:
            b = self._mesh_data.pyvista_mesh.bounds
            extents = [b[1]-b[0], b[3]-b[2], b[5]-b[4]]
            arrow_len = max(extents) * 0.025
            arrow_len = max(10.0, min(arrow_len, 300.0))
        else:
            arrow_len = 50.0

        is_mf = any(getattr(r, '_meshflow_diagnostics', None) is not None for r in routes)
        self._meshflow_colors = is_mf
        wpt_color = '#FFD700' if is_mf else self._colors.get('waypoint', '#FFD700')
        wpt_size  = float(self._colors.get('waypoint_size', '8.0'))
        lw        = float(self._colors.get('pass_line_width', '5.0'))
        coll_ids  = collision_ids or {}

        for ri, route in enumerate(routes):
            # ── batch pass lines by colour (one GPU upload per colour) ──────
            fwd_color  = self._colors['pass_forward']
            rev_color  = self._colors['pass_reverse']
            buckets: dict[str, list[np.ndarray]] = {}
            direction_buckets: dict[str, list[np.ndarray]] = {}
            end_pts_list: list[np.ndarray] = []
            mid_pts_list: list[np.ndarray] = []

            for paint_pass in route.passes:
                if len(paint_pass.points) < 2:
                    continue
                _cid = coll_ids.get(paint_pass.id)
                if is_mf:
                    color = '#2196F3' if paint_pass.is_forward else '#FF3030'
                elif _cid == 'collision':
                    color = '#FF1744'
                elif _cid == 'near_miss':
                    color = '#FF9100'
                elif _cid == 'orientation_exceeded':
                    color = '#FF6D00'
                else:
                    color = fwd_color if paint_pass.is_forward else rev_color
                buckets.setdefault(color, []).append(paint_pass.points)
                if show_waypoints:
                    end_pts_list.append(paint_pass.points[[0, -1]])
                if show_waypoints and len(paint_pass.points) > 2:
                    mid_pts_list.append(paint_pass.points[1:-1])

                if show_arrows:
                    direction_buckets.setdefault(self._colors.get('travel_marker', '#F97316'), []).extend(_travel_arrow_segments(
                        paint_pass.points, paint_pass.normals, route.spray_normal, arrow_len))
                    _chev_idx = (np.arange(len(paint_pass.points))
                                 if show_waypoints else None)
                    _add_pass_chevrons(
                        self.plotter, self._actors,
                        paint_pass.points, self._colors.get('orientation_marker', '#3B82F6'), arrow_len,
                        f'arr_{ri}_{paint_pass.id}_{paint_pass.sub_index}',
                        line_width=float(self._colors.get('arrow_line_width', '4.0')),
                        face_normal=route.spray_normal,
                        dot_color=None,
                        dot_size=wpt_size,
                        indices=_chev_idx,
                        normals=paint_pass.normals,
                        spacing_mm=route.spacing_mm,
                    )

            for color, heads in direction_buckets.items():
                if not heads:continue
                actor = self.plotter.add_mesh(
                    _make_multiline(heads), color=color,
                    line_width=max(2.,float(self._colors.get('arrow_line_width','4.0'))),
                    lighting=False, reset_camera=False, render=False,
                )
                actor.GetMapper().SetResolveCoincidentTopologyToPolygonOffset()
                actor.GetMapper().SetRelativeCoincidentTopologyLineOffsetParameters(-2,-2)
                self._actors[f'arr_direction_{ri}_{color}']=actor

            for color, pt_list in buckets.items():
                actor = self.plotter.add_mesh(
                    _make_multiline(pt_list), color=color,
                    line_width=lw, render_lines_as_tubes=False, reset_camera=False, render=False,
                )
                # Push lines in front of the mesh surface to prevent z-fighting
                actor.GetMapper().SetResolveCoincidentTopologyToPolygonOffset()
                actor.GetMapper().SetRelativeCoincidentTopologyLineOffsetParameters(-1, -1)
                self._actors[f'pass_{ri}_{color}'] = actor

            if end_pts_list:
                actor = self.plotter.add_mesh(
                    pv.PolyData(np.vstack(end_pts_list)),
                    color=wpt_color, point_size=wpt_size,
                    render_points_as_spheres=True, reset_camera=False, render=False,
                )
                self._actors[f'wpt_ends_{ri}'] = actor

            if mid_pts_list:
                actor = self.plotter.add_mesh(
                    pv.PolyData(np.vstack(mid_pts_list)),
                    color=wpt_color, point_size=wpt_size,
                    render_points_as_spheres=True, reset_camera=False, render=False,
                )
                self._actors[f'wpt_{ri}'] = actor

            # ── batch connections ────────────────────────────────────────────
            conn_segs = [c.points for c in route.connections if len(c.points) >= 2]
            if conn_segs:
                actor = self.plotter.add_mesh(
                    _make_multiline(conn_segs),
                    color='#FF69B4' if is_mf else self._colors['connector'],
                    line_width=3, render_lines_as_tubes=False, reset_camera=False, render=False,
                )
                actor.GetMapper().SetResolveCoincidentTopologyToPolygonOffset()
                actor.GetMapper().SetRelativeCoincidentTopologyLineOffsetParameters(-1, -1)
                self._actors[f'conn_{ri}'] = actor
                actor.SetVisibility(self._show_connectors)

            conn_wpt_segs = [c.points for c in route.connections
                             if show_waypoints and len(c.points) > 2]
            if conn_wpt_segs:
                actor = self.plotter.add_mesh(
                    pv.PolyData(np.vstack([p[1:-1] for p in conn_wpt_segs])),
                    color=wpt_color, point_size=wpt_size,
                    render_points_as_spheres=True, reset_camera=False, render=False,
                )
                self._actors[f'wpt_conn_{ri}'] = actor
                actor.SetVisibility(self._show_connectors)

        self.plotter.render()

    def set_connectors_visible(self, visible: bool) -> None:
        """Toggle travel lines and their interior markers, not painting markers or route data."""
        self._show_connectors = bool(visible)
        changed = False
        for key, actor in self._actors.items():
            if key.startswith(('conn_', 'wpt_conn_')) and bool(actor.GetVisibility()) != self._show_connectors:
                actor.SetVisibility(self._show_connectors)
                changed = True
        if changed:
            self.plotter.render()

    def apply_colors(self, colors: dict[str, str]) -> None:
        """Apply a colour dict live — updates all existing actors immediately."""
        self._colors = {**_COLOR_DEFAULTS, **colors}
        colors = self._colors

        self.plotter.set_background(colors['background'])

        if 'base_mesh' in self._actors:
            prop = self._actors['base_mesh'].GetProperty()
            prop.SetColor(*_hex_to_rgb(colors['mesh']))
        for key in ('base_mesh', 'coverage_preview', 'sel_mesh'):
            if key in self._actors:
                apply_mesh_style(self._actors[key], colors.get('mesh_display', 'solid'))

        if 'bbox_wire' in self._actors:
            self._actors['bbox_wire'].GetProperty().SetColor(
                *_hex_to_rgb(colors['bbox_wire']))

        fwd_rgb = _hex_to_rgb(colors['pass_forward'])
        rev_rgb = _hex_to_rgb(colors['pass_reverse'])
        con_rgb = _hex_to_rgb(colors['connector'])
        wpt_rgb = _hex_to_rgb(colors.get('waypoint', '#FFD700'))
        wpt_size = float(colors.get('waypoint_size', '8.0'))
        for key, actor in self._actors.items():
            if key.startswith('pass_'):
                pass  # rerun show_route to change pass colors
            elif key.startswith('arr_direction_'):
                actor.GetProperty().SetColor(*_hex_to_rgb(colors['travel_marker']))
            elif key.startswith('arr_') and key.endswith('_chev'):
                actor.GetProperty().SetColor(*_hex_to_rgb(colors['orientation_marker']))
            elif key.startswith('conn_'):
                actor.GetProperty().SetColor(*(_hex_to_rgb("#FF69B4") if getattr(self,"_meshflow_colors",False) else con_rgb))
            elif key.startswith('face_grid_adaptive_wpts'):
                actor.SetVisibility(colors.get('show_waypoint_markers', 'true') == 'true')
                actor.GetProperty().SetColor(*wpt_rgb)
                actor.GetProperty().SetPointSize(wpt_size)
            elif key.startswith('wpt_'):
                actor.GetProperty().SetColor(*(_hex_to_rgb("#FFD700") if getattr(self,"_meshflow_colors",False) else wpt_rgb))
                actor.GetProperty().SetPointSize(wpt_size)
            elif key.startswith('bbox_grid_'):
                actor.GetProperty().SetColor(*_hex_to_rgb(colors['grid']))
            elif key.startswith('bbox_face_'):
                actor.GetProperty().SetColor(*_hex_to_rgb(colors['face_highlight']))

        self.plotter.render()

    def roll_view(self, degrees: float) -> None:
        self.plotter.camera.roll += degrees
        self.plotter.render()

    def clear_route(self, render: bool = True) -> None:
        keys = [k for k in self._actors
                if k.startswith(('pass_', 'conn_', 'arr_', 'wpt_'))]
        for k in keys:
            self.plotter.remove_actor(self._actors.pop(k), render=False)
        if render:
            self.plotter.render()

    def clear_face_grid_planes(self) -> None:
        """Remove the Face Plane + Spray Plane reference rectangles."""
        keys = [k for k in self._actors if k.startswith('face_grid_')]
        for k in keys:
            self.plotter.remove_actor(self._actors.pop(k))
        self.plotter.render()

    # ------------------------------------------------------------------
    # Stats text (rendered in VTK viewport — bypasses Qt stylesheet issues)
    # ------------------------------------------------------------------

    def show_stats_text(self, lines: list[str]) -> None:
        if 'stats_text' in self._actors:
            self.plotter.remove_actor(self._actors.pop('stats_text'))
        actor = self.plotter.add_text(
            '\n'.join(lines),
            position='lower_right',
            font_size=7,
            color='black',
            font='courier',
            shadow=False,
            render=False,
        )
        self._actors['stats_text'] = actor
        self.plotter.render()

    def clear_stats_text(self) -> None:
        if 'stats_text' in self._actors:
            self.plotter.remove_actor(self._actors.pop('stats_text'))
            self.plotter.render()

    # ------------------------------------------------------------------
    # Camera helpers
    # ------------------------------------------------------------------

    def fit_all(self) -> None:
        self.plotter.reset_camera()
        self.plotter.render()

    def set_view(self, direction: str) -> None:
        from app.ui.view_cube_geometry import region_target
        name = 'RIGHT' if direction == 'side' else direction.upper()
        if name not in ('TOP','BOTTOM','FRONT','REAR','LEFT','RIGHT'):
            return
        up_axis = self._mesh_data.up_axis if self._mesh_data is not None else 2
        self._view_cube._align(region_target(name, up_axis))


# ------------------------------------------------------------------
# Module-level geometry helpers
# ------------------------------------------------------------------

def _centroid_to_region(pt, bounds, up_axis: int) -> Optional[str]:
    xmin, xmax, ymin, ymax, zmin, zmax = bounds
    mins = [xmin, ymin, zmin]
    maxs = [xmax, ymax, zmax]
    fwd_axis   = (up_axis + 1) % 3
    right_axis = (up_axis + 2) % 3
    scores = {
        'TOP':    abs(pt[up_axis]    - maxs[up_axis]),
        'BOTTOM': abs(pt[up_axis]    - mins[up_axis]),
        'FRONT':  abs(pt[fwd_axis]   - maxs[fwd_axis]),
        'REAR':   abs(pt[fwd_axis]   - mins[fwd_axis]),
        'RIGHT':  abs(pt[right_axis] - maxs[right_axis]),
        'LEFT':   abs(pt[right_axis] - mins[right_axis]),
    }
    return min(scores, key=scores.get)


def _make_grid_lines(
    region: str, bounds, up_axis: int, h_mm: float, v_mm: float
) -> Optional[pv.PolyData]:
    """Return a PolyData of grid lines on the bbox face at h_mm × v_mm spacing."""
    xmin, xmax, ymin, ymax, zmin, zmax = bounds
    mins = [xmin, ymin, zmin]
    maxs = [xmax, ymax, zmax]
    fwd_axis   = (up_axis + 1) % 3
    right_axis = (up_axis + 2) % 3

    face_map = {
        'TOP':    (up_axis,    +1), 'BOTTOM': (up_axis,    -1),
        'FRONT':  (fwd_axis,   +1), 'REAR':   (fwd_axis,   -1),
        'RIGHT':  (right_axis, +1), 'LEFT':   (right_axis, -1),
    }
    if region not in face_map:
        return None

    face_axis, face_sign = face_map[region]
    face_pos = maxs[face_axis] if face_sign > 0 else mins[face_axis]

    if region in ('TOP', 'BOTTOM'):
        step_axis, pass_axis = fwd_axis, right_axis
        step_spacing, pass_spacing = h_mm, v_mm
    elif region in ('FRONT', 'REAR'):
        step_axis, pass_axis = up_axis, right_axis
        step_spacing, pass_spacing = v_mm, h_mm
    else:  # LEFT / RIGHT
        step_axis, pass_axis = up_axis, fwd_axis
        step_spacing, pass_spacing = v_mm, h_mm

    s_min, s_max = mins[step_axis], maxs[step_axis]
    p_min, p_max = mins[pass_axis], maxs[pass_axis]

    # Tiny offset so grid sits just above the face (avoids z-fighting)
    offset = (maxs[face_axis] - mins[face_axis]) * 0.002
    fp = face_pos + (offset if face_sign > 0 else -offset)

    all_pts: list[np.ndarray] = []
    cells: list[int] = []
    idx = 0

    def _add_line(a_val, b_val, fixed_axis, fixed_val, other_axis):
        nonlocal idx
        pa = np.zeros(3); pb = np.zeros(3)
        pa[face_axis] = pb[face_axis] = fp
        pa[fixed_axis] = pb[fixed_axis] = fixed_val
        pa[other_axis] = a_val; pb[other_axis] = b_val
        all_pts.extend([pa, pb])
        cells.extend([2, idx, idx + 1])
        idx += 2

    # Lines at pass centerlines: first at s_min + step_spacing/2, then every step_spacing
    # This matches bbox_generator._make_passes which starts at step_min + spacing/2
    for s in np.arange(s_min + step_spacing / 2, s_max, step_spacing):
        _add_line(p_min, p_max, step_axis, float(s), pass_axis)

    # Lines parallel to step_axis — one every pass_spacing
    for p in np.arange(p_min, p_max + pass_spacing * 0.01, pass_spacing):
        _add_line(s_min, s_max, pass_axis, float(p), step_axis)

    if not all_pts:
        return None

    mesh = pv.PolyData()
    mesh.points = np.array(all_pts, dtype=float)
    mesh.lines  = np.array(cells, dtype=np.int_)
    return mesh


def _make_plane_grid(
    corners: np.ndarray,
    spacing: float,
) -> Optional[pv.PolyData]:
    """Grid lines that denote actual spray pass positions on a face plane.

    Pass centerlines run along edge_a (pass direction) at spacing/2,
    spacing*3/2, spacing*5/2 … — exactly where generate_face_grid_route
    places each pass (first = step_min + spacing/2, then every spacing).
    Pass boundary lines run along edge_b at 0, spacing, 2*spacing … to
    show the full spray band width.  Together they form a square grid
    aligned to the real toolpath, not an arbitrary offset from the corner.

    corners — (4,3): [BL, BR, TR, TL] from get_face_grid_plane_corners.
    """
    c = np.asarray(corners, dtype=float)
    edge_a = c[1] - c[0]   # pass direction  BL→BR
    edge_b = c[3] - c[0]   # step direction  BL→TL
    len_a  = float(np.linalg.norm(edge_a))
    len_b  = float(np.linalg.norm(edge_b))
    if len_a < 1e-9 or len_b < 1e-9 or spacing <= 0:
        return None

    ua = edge_a / len_a
    ub = edge_b / len_b

    # Tiny normal offset to avoid z-fighting with the plane fill
    normal = np.cross(ua, ub)
    n_len  = float(np.linalg.norm(normal))
    offs   = normal / n_len * min(len_a, len_b) * 0.002 if n_len > 1e-9 else np.zeros(3)

    all_pts: list[np.ndarray] = []
    cells:   list[int]        = []
    idx = 0

    def _seg(p0, p1):
        nonlocal idx
        all_pts.extend([p0 + offs, p1 + offs])
        cells.extend([2, idx, idx + 1])
        idx += 2

    # Pass CENTERLINES along edge_a — start at spacing/2, step by spacing
    # (matches compute_mesh_shaped_passes: first = step_min + spacing/2)
    t = spacing / 2.0
    while t < len_b - 1e-6:
        p0 = c[0] + ub * t
        _seg(p0, p0 + edge_a)
        t += spacing

    # Pass BOUNDARIES along edge_b — at 0, spacing, 2*spacing …
    for t in np.arange(0.0, len_a + spacing * 0.01, spacing):
        p0 = c[0] + ua * min(float(t), len_a)
        _seg(p0, p0 + edge_b)

    if not all_pts:
        return None

    mesh = pv.PolyData()
    mesh.points = np.array(all_pts, dtype=float)
    mesh.lines  = np.array(cells,   dtype=np.int_)
    return mesh


def _make_multiline(pt_arrays: list[np.ndarray]) -> pv.PolyData:
    """Pack multiple disconnected polylines into one PolyData (one GPU upload)."""
    if not pt_arrays:
        return pv.PolyData()
    all_pts = np.vstack(pt_arrays)
    cells: list[int] = []
    offset = 0
    for pts in pt_arrays:
        n = len(pts)
        cells.append(n)
        cells.extend(range(offset, offset + n))
        offset += n
    pd = pv.PolyData()
    pd.points = all_pts
    pd.lines = np.array(cells, dtype=np.int_)
    return pd


def _region_face_normal(region_id: str, up_axis: int) -> np.ndarray:
    """Return the outward unit normal of the named bbox face."""
    fwd   = (up_axis + 1) % 3
    right = (up_axis + 2) % 3
    sign_map = {
        'TOP':    (up_axis, +1), 'BOTTOM': (up_axis, -1),
        'FRONT':  (fwd,     +1), 'REAR':   (fwd,     -1),
        'RIGHT':  (right,   +1), 'LEFT':   (right,   -1),
    }
    axis, sign = sign_map.get(region_id, (up_axis, +1))
    n = np.zeros(3)
    n[axis] = float(sign)
    return n


def _travel_arrow_segments(points, normals, face_normal, arrow_len):
    """Surface-plane arrowheads follow actual ordered points, never TCP X.
    Mid-segment arc samples avoid ambiguous tangent at a vertex. Pure geometry
    for display only; no changes to path or orientation arrays.
    """
    pts=np.asarray(points,float)
    if len(pts)<2:return []
    delta=np.diff(pts,axis=0); lengths=np.linalg.norm(delta,axis=1)
    total=float(lengths.sum())
    if not np.isfinite(total) or total<=1e-9:return []
    cumulative=np.r_[0.,np.cumsum(lengths)]
    count=max(1,min(100,int(np.ceil(total/max(150.,arrow_len*2)))))
    result=[]
    for distance in (np.arange(count)+.5)*total/count:
        i=min(len(lengths)-1,int(np.searchsorted(cumulative,distance,side='right')-1))
        if lengths[i]<=1e-9:continue
        t=delta[i]/lengths[i]; f=(distance-cumulative[i])/lengths[i]
        center=pts[i]+f*delta[i]
        n=np.asarray(face_normal if face_normal is not None else [0.,0.,1.],float)
        if normals is not None and len(normals)==len(pts):
            n=(1-f)*normals[i]+f*normals[i+1]
        side=np.cross(n,t); norm=np.linalg.norm(side)
        if not np.isfinite(norm) or norm<1e-9:
            axis=np.eye(3)[int(np.argmin(np.abs(t)))];side=np.cross(axis,t);norm=np.linalg.norm(side)
        side=side/norm
        # Limit to the path/sample spacing, not tessellation knot spacing.
        size=min(arrow_len*.40,total/count*.35)
        tip=center+t*size*.5; base=center-t*size*.5
        result.append(np.array([base+side*size*.45,tip,base-side*size*.45]))
    return result


def _add_pass_chevrons(
    plotter,
    actors: dict,
    points: np.ndarray,
    color: str,
    arrow_len: float,
    key_prefix: str,
    line_width: float = 4.0,
    face_normal: np.ndarray | None = None,
    dot_color: str | None = None,
    dot_size: float = 8.0,
    indices: np.ndarray | None = None,
    normals: np.ndarray | None = None,   # per-waypoint normals (N,3); overrides face_normal
    spacing_mm: float = 0.0,             # used for stride when normals provided
) -> None:
    """Draw orientation tick marks along a pass line.

    indices: place marks at pts[indices] (custom/waypoint mode).
    normals: per-waypoint surface normals — used as arm direction + stride spacing.
    When both None: arc-interpolate at ~150 mm intervals using face_normal.
    """
    pts = np.asarray(points, dtype=float)
    if len(pts) < 2:
        return

    tick_len = arrow_len * 0.4

    # positions: list of (center, out_arm_or_None)
    # out_arm_or_None: pre-resolved arm direction when normals available, else None
    positions: list[tuple] = []

    if indices is not None:
        # Waypoint-anchored: mark at each pts[i].
        for i in indices:
            i = int(i)
            n_dir = normals[i] if (normals is not None and i < len(normals)) else None
            if i < len(pts):
                positions.append((pts[i], n_dir))
    elif normals is not None and spacing_mm > 0 and len(pts) >= 2:
        # Stride-based using per-waypoint normals (same interval logic as surface normal needles).
        avg_gap = float(np.linalg.norm(np.diff(pts, axis=0), axis=1).mean())
        stride = max(1, round(spacing_mm / max(avg_gap, 0.1)))
        for i in range(0, len(pts), stride):
            n_dir = normals[i] if i < len(normals) else None
            positions.append((pts[i], n_dir))
    else:
        # Arc-interpolated: one mark per ~150 mm of path length.
        seg_lens = np.linalg.norm(np.diff(pts, axis=0), axis=1)
        total_len = seg_lens.sum()
        if total_len < 1e-9:
            return
        interval = max(150.0, total_len / max(1, int(total_len / 150)))
        cum = 0.0
        next_pos = interval / 2.0
        for i in range(len(pts) - 1):
            seg_d = pts[i + 1] - pts[i]
            sl = seg_lens[i]
            if sl < 1e-9:
                continue
            seg_dir = seg_d / sl
            while cum + sl >= next_pos:
                t = next_pos - cum
                positions.append((pts[i] + seg_dir * t, None))
                next_pos += interval
            cum += sl

    if not positions:
        positions = [(pts[len(pts) // 2], None)]

    # Build all orientation mark line pairs into one PolyData (fast — single actor)
    all_pts: list[np.ndarray] = []
    cells: list[int] = []
    idx = 0

    # Fallback surface normal unit vector when no per-waypoint normal available.
    _fn = np.asarray(face_normal, dtype=float) if face_normal is not None else None
    _fn_norm = float(np.linalg.norm(_fn)) if _fn is not None else 0.0
    _fn_unit = _fn / _fn_norm if _fn_norm > 1e-9 else None

    for center, n_dir in positions:
        if n_dir is not None:
            nv = np.asarray(n_dir, dtype=float)
            nv_n = float(np.linalg.norm(nv))
            out_arm = nv / nv_n if nv_n > 1e-9 else (_fn_unit if _fn_unit is not None else np.array([0., 0., 1.]))
        elif _fn_unit is not None:
            out_arm = _fn_unit
        else:
            out_arm = np.array([0., 0., 1.])

        p1 = center + tick_len * out_arm        # points out of mesh — spray direction
        all_pts += [center.copy(), p1]
        cells += [2, idx, idx + 1]
        idx += 2

    mesh = pv.PolyData()
    mesh.points = np.array(all_pts, dtype=float)
    mesh.lines  = np.array(cells, dtype=np.int_)

    actor = plotter.add_mesh(
        mesh, color=color, line_width=line_width,
        render_lines_as_tubes=False, reset_camera=False, render=False,
    )
    actors[f'{key_prefix}_chev'] = actor

    if dot_color is not None and positions:
        centers = np.array([c for c, _ in positions], dtype=float)
        dot_actor = plotter.add_mesh(
            pv.PolyData(centers), color=dot_color, point_size=dot_size,
            render_points_as_spheres=True, reset_camera=False, render=False,
        )
        actors[f'{key_prefix}_chev_dots'] = dot_actor


def _make_bbox_face(region: str, bounds, up_axis: int) -> Optional[pv.PolyData]:
    xmin, xmax, ymin, ymax, zmin, zmax = bounds
    mins = [xmin, ymin, zmin]
    maxs = [xmax, ymax, zmax]
    fwd_axis   = (up_axis + 1) % 3
    right_axis = (up_axis + 2) % 3

    face_map = {
        'TOP':    (up_axis,    +1),
        'BOTTOM': (up_axis,    -1),
        'FRONT':  (fwd_axis,   +1),
        'REAR':   (fwd_axis,   -1),
        'RIGHT':  (right_axis, +1),
        'LEFT':   (right_axis, -1),
    }
    if region not in face_map:
        return None

    face_axis, face_sign = face_map[region]
    face_pos = maxs[face_axis] if face_sign > 0 else mins[face_axis]
    a, b = [i for i in range(3) if i != face_axis]

    pts = np.zeros((4, 3), dtype=float)
    pts[:, face_axis] = face_pos
    pts[0, a] = mins[a]; pts[0, b] = mins[b]
    pts[1, a] = maxs[a]; pts[1, b] = mins[b]
    pts[2, a] = maxs[a]; pts[2, b] = maxs[b]
    pts[3, a] = mins[a]; pts[3, b] = maxs[b]

    return pv.PolyData(pts, np.array([4, 0, 1, 2, 3]))
