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
    def __init__(self, select, menu_actions, parent=None, mount_pick=None):
        super().__init__(parent)
        self._factory_actors = {}
        self._factory_models = {}
        self._repair_actors = {}
        self._fixture_actors = {}
        self._fixture_keys = {}
        self._source_locators = {}
        self._floor_actor = None
        self._floor_key = None
        self.stands_visible = True
        self.floor_visible = True
        self.mount_target = None
        self._mount_pick_callback = mount_pick
        self._selection = None
        self._select_callback = select
        self._menu_actions = menu_actions
        self._view_cube.activate()
        self._view_cube._home_button.clicked.connect(self.fit_all)
        self._factory_press = None
        self.plotter.installEventFilter(self)

    def eventFilter(self, obj, event):
        if self._closing:
            return False
        if obj is self.plotter:
            manual=getattr(self,"manual_interaction",None)
            if manual is not None and manual.event(event): return True
            if event.type() == QEvent.Type.MouseButtonPress and event.button() == Qt.MouseButton.LeftButton:
                self._factory_press = event.position()
            elif event.type() == QEvent.Type.MouseButtonDblClick and event.button() == Qt.MouseButton.LeftButton:
                self._factory_press=None
                if self.mount_target is None:
                    pos=event.position(); width,height=self.plotter.render_window.GetSize()
                    x=pos.x()*width/max(1,self.plotter.width()); y=height-1-pos.y()*height/max(1,self.plotter.height())
                    if self._pick((x,y),deselect_empty=True): return True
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

    def _pick(self, pos, extend=False, *, deselect_empty=False):
        picker = vtkCellPicker()
        picker.SetTolerance(0.005)
        picker.PickFromListOn()
        for mid, actor in self._factory_actors.items():
            if self._factory_models[mid].visible:
                picker.AddPickList(actor)
        picker.Pick(pos[0], pos[1], 0, self.plotter.renderer)
        if picker.GetCellId() < 0:
            if deselect_empty and self.mount_target is None:
                self._select_callback(None,False); return True
            return False
        if deselect_empty: return False
        picked = picker.GetActor()
        for mid, actor in self._factory_actors.items():
            if picked is not None and picked.GetAddressAsString('') == actor.GetAddressAsString('') and self._factory_models[mid].visible:
                if self.mount_target is not None:
                    if mid==self.mount_target and self._mount_pick_callback is not None:
                        # Map picked world point to the nearest source triangle,
                        # rather than assuming display cell IDs match source IDs.
                        model=self._factory_models[mid]; mesh=model.geometry.trimesh_mesh
                        point=(np.asarray(picker.GetPickPosition())-model.transform[:3,3])@model.transform[:3,:3]
                        try:
                            from .mounting import source_locator,nearest_source_triangle
                            key=id(mesh)
                            if key not in self._source_locators:
                                self._source_locators[key]=(mesh,source_locator(mesh))
                            self._mount_pick_callback(mid,nearest_source_triangle(self._source_locators[key][1],point))
                        except Exception:
                            # No arbitrary fallback to a possibly unrelated face.
                            from PySide6.QtWidgets import QMessageBox
                            QMessageBox.warning(self.window(),'Mounting contact','Unable to resolve source triangle. Try another point.')
                    return
                self._select_callback(mid,extend)
                return

    def add_workpiece(self, model):
        mid = model.model_id
        if mid in self._factory_actors:
            raise ValueError('Duplicate actor')
        display=getattr(model.geometry,'factory_display_mesh',model.geometry.pyvista_mesh)
        actor = self.plotter.add_mesh(display,
            name=f'factory:{mid}:mesh', color=self._colors['mesh'],
            reset_camera=False, render=False)
        inferred_actor=None
        try:
            actor.user_matrix = model.transform
            actor.SetVisibility(model.visible)
            actor.SetPickable(model.visible)
            apply_mesh_style(actor, self._colors.get('mesh_display','solid'))
            inferred=getattr(model.geometry,'factory_inferred_mesh',None)
            if inferred is not None:
                # Orange reconstructed caps are display-only. They are never
                # added to source picking, contact or painting geometry.
                inferred_actor=self.plotter.add_mesh(inferred,name=f'factory:{mid}:inferred',color='#d98b2b',
                    reset_camera=False,render=False,pickable=False)
                inferred_actor.user_matrix=model.transform
                inferred_actor.SetVisibility(model.visible); inferred_actor.SetPickable(False)
                self._repair_actors[mid]=inferred_actor
        except Exception:
            if inferred_actor is not None: self.plotter.remove_actor(inferred_actor,render=False)
            self._repair_actors.pop(mid,None)
            self.plotter.remove_actor(actor, render=False)
            raise
        self._factory_actors[mid] = actor
        self._factory_models[mid] = model

    def remove_workpiece(self, mid):
        actor = self._factory_actors[mid]
        self.plotter.remove_actor(actor, render=False)
        del self._factory_actors[mid]
        cap=self._repair_actors.pop(mid,None)
        if cap is not None: self.plotter.remove_actor(cap,render=False)
        mesh=self._factory_models[mid].geometry.trimesh_mesh
        del self._factory_models[mid]
        if not any(m.geometry.trimesh_mesh is mesh for m in self._factory_models.values()): self._source_locators.pop(id(mesh),None)
        self._remove_fixture(mid)

    def _retire_unit_actor(self, actor):
        """Old actors are hidden before publication; renderer cleanup is retryable."""
        import logging
        try:
            self.plotter.remove_actor(actor,render=False)
        except Exception:
            logging.getLogger(__name__).exception('Factory source-scale actor cleanup failed')
            self._retired_unit_actors=getattr(self,'_retired_unit_actors',[])+[actor]

    def replace_workpiece_geometries(self,candidates,commit):
        from dataclasses import replace
        from uuid import uuid4
        temporary_ids={};old_meshes={};old_state=[]
        def discard_temporary(tid):
            body=self._factory_actors.pop(tid,None)
            cap=self._repair_actors.pop(tid,None)
            self._factory_models.pop(tid,None)
            for actor in (body,cap):
                if actor is not None:
                    actor.SetVisibility(False);actor.SetPickable(False)
                    self._retire_unit_actor(actor)
        try:
            for mid,candidate in candidates.items():
                old_meshes[mid]=self._factory_models[mid].geometry.trimesh_mesh
                temporary=replace(candidate,model_id=uuid4().hex)
                self.add_workpiece(temporary)
                temporary_ids[mid]=temporary.model_id
            # Do not destroy any live actor before the commit succeeds. A
            # removal exception must never leave two visible/pickable bodies.
            for mid in temporary_ids:
                for actor in (self._factory_actors[mid],self._repair_actors.get(mid)):
                    if actor is not None:
                        old_state.append((actor,actor.GetVisibility(),actor.GetPickable()))
                        actor.SetVisibility(False);actor.SetPickable(False)
            lives=commit()
        except Exception:
            for actor,visible,pickable in old_state:
                actor.SetVisibility(visible);actor.SetPickable(pickable)
            for tid in temporary_ids.values():discard_temporary(tid)
            raise
        retired=[]
        # Only in-memory dictionary operations after publication. Cleanup
        # failures are logged and retried, never reported as a failed scale.
        for mid,tid in temporary_ids.items():
            retired.append(self._factory_actors[mid])
            cap=self._repair_actors.pop(mid,None)
            if cap is not None:retired.append(cap)
            self._factory_actors[mid]=self._factory_actors.pop(tid)
            self._factory_models.pop(tid);self._factory_models[mid]=lives[mid]
            if tid in self._repair_actors:self._repair_actors[mid]=self._repair_actors.pop(tid)
        for old_mesh in old_meshes.values():
            if not any(m.geometry.trimesh_mesh is old_mesh for m in self._factory_models.values()):self._source_locators.pop(id(old_mesh),None)
        for actor in retired:self._retire_unit_actor(actor)

    def replace_workpiece_geometry(self,mid,candidate,commit):
        self.replace_workpiece_geometries({mid:candidate},lambda:{mid:commit()})

    def refresh(self, active_id):
        from app.ui.viewer import _hex_to_rgb
        retired=getattr(self,'_retired_unit_actors',[])
        self._retired_unit_actors=[]
        for actor in retired:self._retire_unit_actor(actor)
        for mid, actor in self._factory_actors.items():
            model = self._factory_models[mid]
            actor.SetVisibility(model.visible)
            actor.SetPickable(model.visible)
            actor.user_matrix = model.transform
            cap=self._repair_actors.get(mid)
            if cap is not None:
                cap.user_matrix=model.transform; cap.SetVisibility(model.visible); cap.SetPickable(False)
            actor.GetProperty().SetColor(*_hex_to_rgb('#0078d4' if mid in (active_id or set()) else self._colors['mesh']))
        self._refresh_fixtures()
        self._refresh_floor()
        manual=getattr(self,"manual_interaction",None)
        if manual is not None: manual.refresh_ring()
        self.plotter.render()

    def _remove_fixture(self,mid):
        for actor in self._fixture_actors.pop(mid,()):
            self.plotter.remove_actor(actor,render=False)
        self._fixture_keys.pop(mid,None)

    def _refresh_fixtures(self):
        import pyvista as pv
        for mid,model in self._factory_models.items():
            fixture=model.fixture
            if fixture is not self._fixture_keys.get(mid):
                self._remove_fixture(mid)
                if fixture is not None:
                    actors=[]
                    for i,part in enumerate(fixture.parts):
                        faces=np.column_stack((np.full(len(part.faces),3),part.faces)).ravel()
                        actor=self.plotter.add_mesh(pv.PolyData(part.vertices.copy(),faces),name=f'factory:{mid}:fixture:{i}',color='#71808d',reset_camera=False,render=False,pickable=False)
                        actors.append(actor)
                    self._fixture_actors[mid]=actors; self._fixture_keys[mid]=fixture
            if fixture is not None:
                matrix=np.eye(4); matrix[:3,3]=fixture.translation(model.transform)
                for actor in self._fixture_actors.get(mid,()):
                    actor.user_matrix=matrix; actor.SetVisibility(bool(model.visible and model.fixture_visible and self.stands_visible)); actor.SetPickable(False)

    def _refresh_floor(self):
        import pyvista as pv
        actors=[a for a in self._factory_actors.values() if a.GetVisibility()]
        actors += [a for group in self._fixture_actors.values() for a in group if a.GetVisibility()]
        fixed=getattr(self,"fixed_floor",None)
        if (not actors and fixed is None) or not self.floor_visible:
            if self._floor_actor is not None: self._floor_actor.SetVisibility(False)
            return
        manual=getattr(self,"manual_grid",None)
        if manual is not None:
            key=manual
        elif fixed is not None:
            x,y=fixed; key=(-x/2,x/2,-y/2,y/2)
        else:
            bounds=np.array([a.GetBounds() for a in actors]).reshape(-1,3,2)
            lo=bounds[:,:,0].min(axis=0); hi=bounds[:,:,1].max(axis=0)
            span=max(float(np.max((hi-lo)[:2])),1.); padding=span*.08
            key=(float(lo[0]-padding),float(hi[0]+padding),float(lo[1]-padding),float(hi[1]+padding))
        if key!=self._floor_key:
            if self._floor_actor is not None: self.plotter.remove_actor(self._floor_actor,render=False)
            x0,x1,y0,y1=key[:4]; points=[]; lines=[]
            nx,ny=(int(round((x1-x0)/key[4]))+1,int(round((y1-y0)/key[5]))+1) if len(key)==6 else (13,13)
            for x in np.linspace(x0,x1,nx):
                i=len(points); points.extend([(x,y0,0.),(x,y1,0.)]); lines.extend([2,i,i+1])
            for y in np.linspace(y0,y1,ny):
                i=len(points); points.extend([(x0,y,0.),(x1,y,0.)]); lines.extend([2,i,i+1])
            grid=pv.PolyData(np.array(points)); grid.lines=np.array(lines)
            self._floor_actor=self.plotter.add_mesh(grid,color='#a4a9ae',line_width=1,opacity=.45,reset_camera=False,render=False,pickable=False,name='factory:floor')
            self._floor_key=key
        self._floor_actor.SetVisibility(True)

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
        actors=list(self._factory_actors.values())+[a for group in self._fixture_actors.values() for a in group]
        bounds = [np.asarray(a.GetBounds()).reshape(3,2) for a in actors if a.GetVisibility()]
        if bounds:
            b=np.array(bounds)
            self._fit_bounds(np.column_stack((b[:,:,0].min(axis=0),b[:,:,1].max(axis=0))).ravel())

    def home_and_fit(self):
        self._view_cube._home()
        self.fit_all()
        self._view_cube._sync()

    def fit_models(self, ids):
        actors=[a for mid,a in self._factory_actors.items() if mid in ids]
        actors += [a for mid,group in self._fixture_actors.items() if mid in ids for a in group]
        bounds=[np.asarray(a.GetBounds()).reshape(3,2) for a in actors if a.GetVisibility()]
        if bounds:
            b=np.array(bounds); self._fit_bounds(np.column_stack((b[:,:,0].min(axis=0),b[:,:,1].max(axis=0))).ravel())

    def fit_model(self, mid):
        actor = self._factory_actors[mid]
        if actor.GetVisibility():
            self._fit_bounds(actor.GetBounds())

    def shutdown(self):
        manual=getattr(self,"manual_interaction",None)
        if manual is not None and not self._closing: manual.close()
        super().shutdown()
