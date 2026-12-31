"""Animation-owned non-pickable actors."""
import numpy as np
import pyvista as pv

from .surface import FaceColours, source_surface


def line_geometry(points):
    points=np.asarray(points,dtype=float)
    if points.ndim!=2 or points.shape[1]!=3 or len(points)%2 or not len(points):
        raise ValueError("Expected paired line endpoints")
    count=len(points)//2
    lines=np.column_stack((np.full(count,2),np.arange(len(points)).reshape(-1,2))).ravel()
    poly=pv.PolyData(points,lines=lines)
    if poly.n_cells!=count or poly.n_verts!=0:
        raise ValueError("Unexpected animation line topology")
    return poly


def reached_surface(points, counts):
    """Render only actual reached triangles; no mapper-dependent ghost flags."""
    ids=np.flatnonzero(counts>0)
    if not len(ids): return None
    cells=np.column_stack((np.full(len(ids),3),3*ids[:,None]+np.arange(3))).ravel()
    poly=pv.PolyData(points,faces=cells)
    frac=counts[ids]/7.
    poly.cell_data['rgb']=(np.array([145,155,165])*(1-frac[:,None])+np.array([34,197,94])*frac[:,None]).astype(np.uint8)
    return poly


class Actors:
    def __init__(self,view,timeline,profile):
        self.view=view; self.path_index=0; self.timeline=timeline; self.plot=view.plotter; self.names=[]; self.surfaces=[]; self.cone_key=None; self.cone=None
        self.gun=[]; self.path=[]; self.partial=None; self.arrow_actor=None
        try:
            length=float(profile.gun_body_length_mm); radius=float(profile.gun_body_diameter_mm)/2
            nozzle=float(profile.nozzle_radius_mm)
            if not np.isfinite([length,radius,nozzle]).all() or min(length,radius)<=0 or nozzle<0: raise ValueError('Invalid gun dimensions')
            self.gun.append(self.add(pv.Cylinder(center=(0,0,-length*.6),direction=(0,0,1),radius=radius,height=length*.8,resolution=24),'gun',color='silver'))
            self.gun.append(self.add(pv.Cylinder(center=(0,0,-length*.1),direction=(0,0,1),radius=max(nozzle,.1),height=length*.2,resolution=20),'nozzle',color='#475569'))
            for category in ('paint','travel','transfer'):
                on=category=='paint'
                edges=[(k,s.points[i:i+2]) for k,(s,i) in enumerate(timeline.edges)
                       if ('paint' if s.on else 'transfer' if s.kind=='transfer' else 'travel')==category]
                if not edges: continue
                poly=line_geometry(np.concatenate([p for k,p in edges]))
                rgb=np.tile([145,155,165] if on else [37,99,235] if category=='transfer' else [217,119,6],(len(edges),1)).astype(np.uint8)
                poly.cell_data['rgb']=rgb
                actor=self.add(poly,category+'path',scalars='rgb',rgb=True,preference='cell',line_width=3)
                self.path.append((actor,poly,np.array([k for k,p in edges]),on))
                if category=='transfer': self.transfer_actor=actor
            # One bounded batch of direction chevrons, available even if the ribbon arrows are off.
            heads=[]
            paint_edges=[(seg,i) for seg,i in timeline.edges if seg.on]
            stride=max(1,(len(paint_edges)+299)//300)
            for seg,i in paint_edges[::stride]:
                delta=seg.points[i+1]-seg.points[i]; length=np.linalg.norm(delta)
                if length<=1e-9: continue
                direction=delta/length; side=np.cross(direction,seg.matrices[i,:,2]); norm=np.linalg.norm(side)
                if norm<=1e-9: continue
                side/=norm; size=min(30.,seg.width*.25,length*.4); tip=(seg.points[i]+seg.points[i+1])*.5
                tail=tip-size*direction
                heads.extend([tail+side*size*.45,tip,tail-side*size*.45,tip])
            if heads:
                self.arrow_actor=self.add(line_geometry(heads),'arrows',color='#16a34a',line_width=2)
                self.arrow_actor.SetVisibility(False)
            poly=line_geometry(np.zeros((2,3))); self.partial=(self.add(poly,'partial',color='#22c55e',line_width=4),poly)
        except Exception:
            self.close(); raise

    def add(self,mesh,name,**kwargs):
        name='v74a:'+name; self.names.append(name)
        return self.plot.add_mesh(mesh,name=name,pickable=False,reset_camera=False,render=False,**kwargs)

    def surface(self,owner,mesh,transform,ids,hits):
        if not len(ids): return
        original=self.original(owner)
        if original is None: raise ValueError('Original workpiece actor unavailable')
        base=np.rint(np.array(original.GetProperty().GetColor())*255).astype(np.uint8)
        # Two mutually exclusive culled sides share exact source topology.
        sides=hits if hits.ndim==3 else np.stack((hits,np.full_like(hits,np.inf)))
        for side,events in enumerate(sides):
            poly=source_surface(mesh)
            colours=FaceColours(poly.n_cells,base,ids,events)
            poly.cell_data['paint_rgb']=colours.rgb
            colours.rgb=poly.cell_data['paint_rgb']
            actor=self.add(poly,'surface:'+owner+':'+str(side),scalars='paint_rgb',rgb=True,preference='cell',opacity=1.,lighting=True)
            actor.SetVisibility(False); actor.ForceOpaqueOn()
            if side==0: actor.GetProperty().BackfaceCullingOn()
            else: actor.GetProperty().FrontfaceCullingOn()
            actor.user_matrix=transform
            self.surfaces.append((owner,original,actor,poly,colours))

    def set_paint_colour(self, colour):
        for owner,original,actor,poly,colours in self.surfaces:
            colours.set_colour(colour)
            poly.GetCellData().GetArray('paint_rgb').Modified()

    def original(self,owner):
        if owner=='standard': return self.view._actors.get('base_mesh')
        return getattr(self.view,'_factory_actors',{}).get(owner)

    def surface_visibility(self,show,enabled):
        for owner,original,actor,poly,colours in self.surfaces:
            if self.original(owner) is not original:
                actor.SetVisibility(False)
                continue
            model=getattr(self.view,'_factory_models',{}).get(owner)
            visible=owner=='standard' or bool(model is not None and model.visible)
            replace=bool(show and enabled and visible)
            actor.SetVisibility(replace)
            if enabled: original.SetVisibility(visible and not replace)

    def update(self,frame,t,show_spray,show_path,show_paint,enabled=True,paint_enabled=True,show_arrows=True):
        p,r,s,k,on=frame; matrix=np.eye(4); matrix[:3,:3]=r; matrix[:3,3]=p
        for a in self.gun: a.user_matrix=matrix; a.SetVisibility(bool(enabled))
        if self.arrow_actor is not None: self.arrow_actor.SetVisibility(bool(enabled and show_arrows))
        key=(s.width,s.standoff)
        if on and enabled and s.standoff>0 and show_spray and key!=self.cone_key:
            if self.cone is not None: self.plot.remove_actor(self.cone,render=False)
            # VTK cone points toward its apex: apex at TCP, base toward target.
            self.cone=self.add(pv.Cone(center=(0,0,s.standoff/2),direction=(0,0,-1),height=s.standoff,radius=s.width/2,resolution=32),'cone',color='#22c55e',opacity=.22)
            self.cone_key=key
        if self.cone is not None:
            self.cone.user_matrix=matrix; self.cone.SetVisibility(bool(on and enabled and s.standoff>0 and show_spray))
        new_index=(len(self.timeline.edges) if t>=self.timeline.total else k) if enabled else 0
        for actor,poly,indices,painting in self.path:
            if painting and new_index!=self.path_index:
                lo,hi=np.searchsorted(indices,[min(new_index,self.path_index),max(new_index,self.path_index)])
                if hi>lo:
                    poly.cell_data['rgb'][lo:hi]=[34,197,94] if new_index>self.path_index else [145,155,165]
                    poly.GetCellData().GetArray('rgb').Modified()
            actor.SetVisibility(bool(show_path and enabled and (not hasattr(self.view,'_factory_actors') or actor is getattr(self,'transfer_actor',None))))
        self.path_index=new_index
        a,poly=self.partial; a.SetVisibility(bool(show_path and s.on and enabled)); poly.points=np.stack([s.points[self.timeline.edges[k][1]],p])
        for owner,original,actor,poly,colours in self.surfaces:
            if colours.seek(t,paint_enabled):
                poly.GetCellData().GetArray('paint_rgb').Modified()
        self.surface_visibility(show_paint,enabled)
        self.plot.render()

    def close(self):
        for name in reversed(self.names):
            try: self.plot.remove_actor(name,render=False)
            except Exception:
                import logging
                logging.getLogger(__name__).debug("Animation actor removal failed", exc_info=True)
        self.names.clear()
