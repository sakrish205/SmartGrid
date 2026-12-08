"""Separate lazy Factory viewport, reusing the native ViewCube and camera UI."""
import numpy as np
from PySide6.QtCore import QEvent, Qt
from .workspace import parallel_fit
from vtkmodules.vtkRenderingCore import vtkCellPicker
from PySide6.QtWidgets import QMenu
from PySide6.QtGui import QAction
from app.ui.viewer import MeshViewer, make_viewport_menu
from app.ui.mesh_display_helpers import apply_mesh_style

class FactoryScene(MeshViewer):
    def __init__(self, select, menu_actions, parent=None):
        super().__init__(parent)
        self._factory_actors = {}
        self._factory_models = {}
        self._selection = None
        self._select_callback = select
        self._menu_actions = menu_actions
        self._view_cube.activate()
        self._view_cube._home_button.clicked.connect(self.fit_all)
        self._factory_press = None
        self.plotter.installEventFilter(self)

    def eventFilter(self, obj, event):
        if obj is self.plotter:
            if event.type() == QEvent.Type.MouseButtonPress and event.button() == Qt.MouseButton.LeftButton:
                self._factory_press = event.position()
            elif event.type() == QEvent.Type.ContextMenu:
                self._show_factory_menu(event.globalPos())
                return True
            elif event.type() == QEvent.Type.MouseButtonRelease and event.button() == Qt.MouseButton.LeftButton:
                start, self._factory_press = self._factory_press, None
                pos = event.position()
                if start is not None and (pos-start).manhattanLength() < 5:
                    rw = self.plotter.render_window
                    width, height = rw.GetSize()
                    x = pos.x() * width / max(1, self.plotter.width())
                    y = height - 1 - pos.y() * height / max(1, self.plotter.height())
                    self._pick((x, y), bool(event.modifiers() & Qt.KeyboardModifier.ControlModifier))
        return super().eventFilter(obj, event)

    def _show_view_menu(self, pos):
        global_pos = self.mapToGlobal(pos)
        self._show_factory_menu(global_pos)

    def _show_factory_menu(self, global_pos):
        menu = make_viewport_menu(self)
        self._menu_actions(menu)
        menu.addAction('Fit All', self.fit_all)
        action=self.window().findChild(QAction, 'maximizeMeshViewAction')
        if action is not None: menu.addAction(action)
        menu.exec(global_pos)

    def _pick(self, pos, extend=False):
        picker = vtkCellPicker()
        picker.SetTolerance(0.005)
        picker.PickFromListOn()
        for mid, actor in self._factory_actors.items():
            if self._factory_models[mid].visible:
                picker.AddPickList(actor)
        picker.Pick(pos[0], pos[1], 0, self.plotter.renderer)
        if picker.GetCellId() < 0:
            return
        picked = picker.GetActor()
        for mid, actor in self._factory_actors.items():
            if picked is not None and picked.GetAddressAsString('') == actor.GetAddressAsString('') and self._factory_models[mid].visible:
                self._select_callback(mid,extend)
                return

    def add_workpiece(self, model):
        mid = model.model_id
        if mid in self._factory_actors:
            raise ValueError('Duplicate actor')
        actor = self.plotter.add_mesh(model.geometry.pyvista_mesh,
            name=f'factory:{mid}:mesh', color=self._colors['mesh'],
            reset_camera=False, render=False)
        try:
            actor.user_matrix = model.transform
            actor.SetVisibility(model.visible)
            actor.SetPickable(model.visible)
            apply_mesh_style(actor, self._colors.get('mesh_display','solid'))
        except Exception:
            self.plotter.remove_actor(actor, render=False)
            raise
        self._factory_actors[mid] = actor
        self._factory_models[mid] = model

    def remove_workpiece(self, mid):
        actor = self._factory_actors[mid]
        self.plotter.remove_actor(actor, render=False)
        del self._factory_actors[mid]
        del self._factory_models[mid]

    def refresh(self, active_id):
        from app.ui.viewer import _hex_to_rgb
        for mid, actor in self._factory_actors.items():
            model = self._factory_models[mid]
            actor.SetVisibility(model.visible)
            actor.SetPickable(model.visible)
            actor.user_matrix = model.transform
            actor.GetProperty().SetColor(*_hex_to_rgb('#0078d4' if mid in (active_id or set()) else self._colors['mesh']))
        self.plotter.render()

    def apply_colors(self, colors):
        super().apply_colors(colors)
        for actor in self._factory_actors.values():
            apply_mesh_style(actor, self._colors.get('mesh_display','solid'))
        self.refresh(self._selection)

    def set_active(self, mid):
        self._selection = mid
        self.refresh(mid)

    def _fit_bounds(self, bounds):
        camera = self.plotter.camera
        width, height = self.plotter.render_window.GetSize()
        direction = np.array(camera.GetDirectionOfProjection())
        center, scale = parallel_fit(bounds, direction, camera.GetViewUp(), max(1,width)/max(1,height))
        extent = np.linalg.norm(np.diff(np.asarray(bounds).reshape(3,2), axis=1))
        camera.SetFocalPoint(*center)
        camera.SetPosition(*(center-direction*max(extent*2,1.0)))
        camera.ParallelProjectionOn()
        camera.SetParallelScale(scale)
        self.plotter.renderer.ResetCameraClippingRange()
        self.plotter.render()

    def fit_all(self):
        bounds = [np.asarray(a.GetBounds()).reshape(3,2) for a in self._factory_actors.values() if a.GetVisibility()]
        if bounds:
            b=np.array(bounds)
            self._fit_bounds(np.column_stack((b[:,:,0].min(axis=0),b[:,:,1].max(axis=0))).ravel())

    def home_and_fit(self):
        self._view_cube._home()
        self.fit_all()
        self._view_cube._sync()

    def fit_models(self, ids):
        bounds=[np.asarray(a.GetBounds()).reshape(3,2) for mid,a in self._factory_actors.items() if mid in ids and a.GetVisibility()]
        if bounds:
            b=np.array(bounds); self._fit_bounds(np.column_stack((b[:,:,0].min(axis=0),b[:,:,1].max(axis=0))).ravel())

    def fit_model(self, mid):
        actor = self._factory_actors[mid]
        if actor.GetVisibility():
            self._fit_bounds(actor.GetBounds())

    def shutdown(self):
        self.plotter.removeEventFilter(self)
        self._remove_vtk_observers()
        self.plotter.close()
