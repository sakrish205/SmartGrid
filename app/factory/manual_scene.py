"""Mouse-only assembly manipulation; previews never mutate workspace state."""
import numpy as np
from PySide6.QtCore import QEvent, Qt
from vtkmodules.vtkRenderingCore import vtkCellPicker

from .layout import group_bounds
from .manual_layout import pivot_for


class ManualInteraction:
    def __init__(self,scene,controller):
        self.scene=scene; self.controller=controller; self.drag=None
        self.ring=None; self.ring_handles=None; self.ring_points=None; self.ring_mid=None; self.box=None
        self.pick_position=None; self.hover=False
        self.scene.plotter.setMouseTracking(True)
        self.last_key=None

    @property
    def workspace(self): return self.controller.workspace

    def enabled(self):
        w=self.workspace
        return (w.layout_config.manual and w.layout_config.confirmed_mm and not w.layout_locked
                and not self.controller.busy and not self.controller.closing and self.scene.mount_target is None)

    def remove(self,actor):
        if actor is not None: self.scene.plotter.remove_actor(actor,render=False)

    def screen_point(self,point):
        r=self.scene.plotter.renderer
        r.SetWorldPoint(float(point[0]),float(point[1]),float(point[2]),1.)
        r.WorldToDisplay()
        return np.asarray(r.GetDisplayPoint(),float)

    def display_scale(self):
        p=self.scene.plotter;w,h=p.render_window.GetSize()
        return max(.5,min(4.,float(w)/max(1,p.width()),float(h)/max(1,p.height())))

    def refresh_ring(self):
        if self.drag is not None:return
        if self.hover:self.scene.plotter.unsetCursor()
        self.remove(self.ring);self.remove(self.ring_handles)
        self.ring=None;self.ring_handles=None;self.ring_points=None;self.ring_mid=None;self.hover=False
        if not self.enabled():return
        w=self.workspace;m=w.active
        if m is None or not m.visible or len(w.selected_ids)!=1:return
        import pyvista as pv
        lo,hi=group_bounds(m);pivot=pivot_for(m)
        span=max(float(np.linalg.norm((hi-lo)[:2])),1e-6)
        # Place a compact handle over the assembly, rather than encircling
        # the whole bumper. Its nominal radius is 42 logical screen pixels.
        z=hi[2]+max(span*.025,1e-6)
        anchor=np.array([pivot[0],pivot[1],z]);centre=self.screen_point(anchor)[:2]
        sample=max(span*.1,1e-6)
        projected=[np.linalg.norm(self.screen_point(anchor+sample*axis)[:2]-centre)/sample for axis in np.eye(3)[:2]]
        pixels_per_mm=max(projected)
        radius=42.*self.display_scale()/max(pixels_per_mm,1e-12)
        radius=float(np.clip(radius,span*.035,span*.8))
        a=np.linspace(0.,2*np.pi,97);points=np.column_stack((pivot[0]+radius*np.cos(a),pivot[1]+radius*np.sin(a),np.full(len(a),z)))
        poly=pv.PolyData(points);poly.lines=np.r_[len(points),np.arange(len(points))]
        self.ring=self.scene.plotter.add_mesh(poly,color='#0078d4',line_width=4,lighting=False,pickable=False,reset_camera=False,render=False,name='factory:rotation-ring')
        handles=pv.PolyData(points[[0,24,48,72]])
        self.ring_handles=self.scene.plotter.add_mesh(handles,color='#0078d4',style='points',point_size=12,render_points_as_spheres=True,lighting=False,pickable=False,reset_camera=False,render=False,name='factory:rotation-handles')
        self.ring_points=points;self.ring_mid=m.model_id;self.pivot=pivot;self.ring_anchor=anchor
        self.ring_camera=self.camera_signature()

    def camera_signature(self):
        p=self.scene.plotter
        return (p.renderer.GetActiveCamera().GetMTime(),tuple(p.render_window.GetSize()))

    def ensure_ring_size(self):
        if self.ring is not None and self.camera_signature()!=self.ring_camera:
            self.refresh_ring();self.scene.plotter.render()

    def display(self,pos):
        p=self.scene.plotter; width,height=p.render_window.GetSize()
        return np.array([pos.x()*width/max(1,p.width()),height-1-pos.y()*height/max(1,p.height())])

    def plane_point(self,xy,z):
        renderer=self.scene.plotter.renderer; points=[]
        for depth in (0.,1.):
            renderer.SetDisplayPoint(float(xy[0]),float(xy[1]),depth); renderer.DisplayToWorld()
            p=np.array(renderer.GetWorldPoint(),float)
            if not np.isfinite(p).all() or abs(p[3])<1e-12: return None
            points.append(p[:3]/p[3])
        a,b=points; delta=b-a
        if abs(delta[2])<1e-4*np.linalg.norm(delta): return None
        t=(z-a[2])/delta[2]
        if not 0<=t<=1: return None
        return a+t*delta

    def ring_hit(self,xy):
        if self.ring_points is None:return False
        screen=np.array([self.screen_point(point)[:2] for point in self.ring_points])
        a=screen[:-1];d=np.diff(screen,axis=0)
        t=np.clip(np.sum((xy-a)*d,axis=1)/np.maximum(np.sum(d*d,axis=1),1e-9),0,1)
        return bool(np.min(np.linalg.norm(a+t[:,None]*d-xy,axis=1))<=14.*self.display_scale())

    def hover_ring(self,xy):
        hit=self.enabled() and self.ring_hit(xy)
        if hit==self.hover:return
        self.hover=hit
        color=(.95,.58,.08) if hit else (0.,.47,.83)
        for actor in (self.ring,self.ring_handles):
            if actor is not None:actor.GetProperty().SetColor(*color)
        if hit:self.scene.plotter.setCursor(Qt.CursorShape.OpenHandCursor)
        else:self.scene.plotter.unsetCursor()
        self.scene.plotter.render()

    def projected_basis(self,anchor,grid):
        centre=self.screen_point(anchor)[:2];spacing=np.asarray(grid[4:])
        columns=[self.screen_point(anchor+axis*step)[:2]-centre for axis,step in zip(np.eye(3)[:2],spacing)]
        matrix=np.column_stack(columns)
        # Suppress the unobservable direction in a side-on camera view.
        return np.diag(spacing)@np.linalg.pinv(matrix,rcond=.045)

    def drag_point(self,xy,d):
        point=self.plane_point(xy,d['z'])
        if point is not None and d['plane_start'] is not None:
            delta=point[:2]-d['plane_start'][:2]
            if np.max(np.abs(delta)/np.asarray(d['grid'][4:]))<=128:
                return d['start'][:2]+delta
        return d['start'][:2]+d['basis']@(xy-d['screen'])

    def pick(self,xy):
        self.pick_position=None
        picker=vtkCellPicker();picker.SetTolerance(.008);picker.PickFromListOn()
        actors=self.scene._factory_actors
        for mid,actor in actors.items():
            if self.workspace.get(mid).visible: picker.AddPickList(actor)
        picker.Pick(float(xy[0]),float(xy[1]),0,self.scene.plotter.renderer)
        a=picker.GetActor()
        if a is None or picker.GetCellId()<0: return None
        self.pick_position=np.asarray(picker.GetPickPosition(),float)
        return next((mid for mid,actor in actors.items() if actor.GetAddressAsString('')==a.GetAddressAsString('')),None)

    def start(self,event):
        if not self.enabled() or event.modifiers() & Qt.KeyboardModifier.ControlModifier:return False
        from .manual_layout import grid_reference, snap_centre
        self.ensure_ring_size()
        xy=self.display(event.position());rotate=self.ring_hit(xy)
        mid=self.ring_mid if rotate else self.pick(xy)
        if mid is None:return False
        if not rotate:self.controller.activate(mid)
        m=self.workspace.get(mid);lo,hi=group_bounds(m)
        grid=grid_reference(self.workspace.ordered_models(),self.workspace.layout_config)
        # Drag at the actual picked depth. A floor-only ray loses the grab
        # offset on elevated bodies, particularly with perspective cameras.
        if rotate:
            anchor=self.ring_anchor.copy();z=float(anchor[2])
            point=self.plane_point(xy,z)
            start=point if point is not None else anchor.copy()
        else:
            anchor=self.pick_position.copy() if self.pick_position is not None else (lo+hi)/2
            z=float(anchor[2]);point=self.plane_point(xy,z);start=anchor.copy()
        centre=(lo[:2]+hi[:2])/2
        self.drag=dict(mid=mid,rotate=rotate,z=z,start=start,plane_start=point,centre=centre,
                       initial_cell=snap_centre(centre,grid,clamp=False),grid=grid,
                       basis=self.projected_basis(anchor,grid),pivot=self.pivot.copy() if rotate else None,
                       ring_screen=self.screen_point(anchor)[:2] if rotate else None,
                       revision=self.workspace.revision,valid=False,args=None,screen=xy,cache={})
        self.last_key=None;self.scene._factory_press=None
        self.scene.plotter.setCursor(Qt.CursorShape.ClosedHandCursor)
        return True

    def preview_box(self,lo,hi,valid):
        import pyvista as pv
        if self.box is None:
            self.box=self.scene.plotter.add_mesh(pv.Box(bounds=(0,1,0,1,0,1)),style='wireframe',line_width=3,pickable=False,reset_camera=False,render=False,name='factory:manual-preview')
        matrix=np.eye(4);matrix[:3,:3]=np.diag(np.maximum(hi-lo,1e-6));matrix[:3,3]=lo
        self.box.user_matrix=matrix;self.box.GetProperty().SetColor(*( (.15,.7,.25) if valid else (.9,.15,.15)))

    def restore_actors(self):
        s=self.scene
        for m in self.workspace.ordered_models():
            if m.model_id not in s._factory_actors: continue
            s._factory_actors[m.model_id].user_matrix=m.transform
            if m.model_id in s._repair_actors: s._repair_actors[m.model_id].user_matrix=m.transform
            if m.fixture is not None:
                matrix=np.eye(4);matrix[:3,3]=m.fixture.translation(m.transform)
                for actor in s._fixture_actors.get(m.model_id,()): actor.user_matrix=matrix

    def move(self,event):
        from dataclasses import replace

        from .manual_layout import drag_cell, rotated, rotation_z, translated
        d=self.drag
        if not self.enabled() or d['revision']!=self.workspace.revision:
            self.finish(False);return
        xy=self.display(event.position());point=self.drag_point(xy,d)
        if np.linalg.norm(xy-d['screen'])<4.*self.display_scale():
            if self.last_key is not None:
                self.restore_actors();self.remove(self.box);self.box=None;self.last_key=None
                self.scene.plotter.render()
            d['valid']=False;d['args']=None;return
        m=self.workspace.get(d['mid']);args={}
        if d['rotate']:
            a=d['start'][:2]-d['pivot'][:2];b=point[:2]-d['pivot'][:2]
            if d['plane_start'] is not None and min(np.linalg.norm(a),np.linalg.norm(b))>1e-8:
                delta=np.arctan2(a[0]*b[1]-a[1]*b[0],np.dot(a,b))
            else:
                # A nearly horizontal camera has no well-conditioned XY
                # intersection. Allow a simple horizontal mouse sweep there.
                delta=(xy[0]-d['screen'][0])/(42.*self.display_scale())
            steps=int(round(delta/(np.pi/4)))%8
            args['steps']=steps;key=('rotate',steps)
        else:
            cell=drag_cell(d['centre'],d['start'],point,d['grid'])
            args['xy']=cell;key=('move',*cell)
            if np.allclose(cell,d['initial_cell'],rtol=0.,atol=1e-8):
                if self.last_key is not None:
                    self.restore_actors();self.remove(self.box);self.box=None;self.scene.plotter.render()
                self.last_key=None;d['valid']=False;d['args']=None;return
        if key==self.last_key:return
        self.last_key=key;self.restore_actors()
        # Cache bounded per-drag candidates, especially the eight orientations.
        cached=d['cache'].get(key)
        if cached is None:
            valid=True
            try:candidate,transforms=self.workspace.propose_manual(d['mid'],**args)
            except ValueError:
                valid=False;candidate=rotated(m,steps) if d['rotate'] else translated(m,cell)
                transforms={d['mid']:candidate.transform}
            if len(d['cache'])>=24:d['cache'].clear()
            d['cache'][key]=(valid,candidate,transforms)
        else:valid,candidate,transforms=cached
        candidate=replace(candidate,transform=transforms[d['mid']]);s=self.scene
        for mid,T in transforms.items():
            live=self.workspace.get(mid);s._factory_actors[mid].user_matrix=T
            if mid in s._repair_actors:s._repair_actors[mid].user_matrix=T
            if live.fixture is not None:
                matrix=np.eye(4);matrix[:3,3]=live.fixture.translation(T)
                if mid==d['mid'] and d['rotate']:matrix[:3,:3]=rotation_z(args['steps'])
                for actor in s._fixture_actors.get(mid,()):actor.user_matrix=matrix
        self.preview_box(*group_bounds(candidate),valid)
        d['valid']=valid;d['args']=args
        if d['rotate']:
            angle=(candidate.fixture.yaw_steps if candidate.fixture is not None else args.get('steps',0))*45
            status=f'Rotation: {angle}°'
        else:
            gx,gy=d['grid'][4:];dx,dy=np.rint((cell-d['initial_cell'])/np.array([gx,gy])).astype(int)
            status=f'Custom grid: X {dx:+d}, Y {dy:+d} cells'
        self.controller.window.statusBar().showMessage(status+(' · release to apply' if valid else ' · invalid; previous position retained'))
        s.plotter.render()

    def finish(self,commit):
        d=self.drag;self.drag=None;self.last_key=None
        self.remove(self.box);self.box=None
        self.scene.plotter.unsetCursor()
        if d is None:return
        self.restore_actors()
        if commit and d['valid'] and d['args'] is not None and self.enabled():
            try:self.workspace.commit_manual(d['mid'],revision=d['revision'],**d['args'])
            except ValueError as exc:self.controller.window.statusBar().showMessage(str(exc),5000)
        self.controller.refresh()

    def event(self,event):
        try:return self._event(event)
        except Exception as exc:
            if self.drag is not None:self.finish(False)
            self.controller.window.statusBar().showMessage(f'Manual placement: {exc}',5000)
            return False

    def _event(self,event):
        t=event.type()
        if self.drag is not None:
            if t==QEvent.Type.MouseMove:
                self.move(event);return True
            if t==QEvent.Type.MouseButtonRelease and event.button()==Qt.MouseButton.LeftButton:
                self.move(event)
                if self.drag is not None:self.finish(True)
                return True
            if t in (QEvent.Type.Hide,QEvent.Type.ContextMenu,QEvent.Type.UngrabMouse) or (t==QEvent.Type.KeyPress and event.key()==Qt.Key.Key_Escape):
                self.finish(False);return t==QEvent.Type.KeyPress
            if t==QEvent.Type.MouseButtonPress:return True
        if t==QEvent.Type.MouseButtonPress and event.button()==Qt.MouseButton.LeftButton:
            return self.start(event)
        if t==QEvent.Type.MouseMove and event.buttons()==Qt.MouseButton.NoButton:
            self.ensure_ring_size();self.hover_ring(self.display(event.position()))
        elif t==QEvent.Type.Leave and self.hover:
            self.hover_ring(np.array([-1e9,-1e9]))
        return False

    def close(self):
        self.drag=None;self.remove(self.box);self.remove(self.ring);self.remove(self.ring_handles)
        self.box=None;self.ring=None;self.ring_handles=None;self.ring_points=None
        self.scene.plotter.unsetCursor()
