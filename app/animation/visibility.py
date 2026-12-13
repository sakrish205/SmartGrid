"""Temporary viewport presentation; never changes selection data."""
class Visibility:
    def __init__(self, view, window):
        self.view=view
        self.window=window; self.saved={}

    def sync(self, arrows=True):
        actors=dict(self.view._actors)
        if hasattr(self.view,'_factory_actors'):
            # Factory route actor names are registered in the renderer.
            for key,actor in self.view.plotter.renderer.actors.items():
                if key=='factory:c22:transfers' or key.startswith('factory:c25:') or (key.startswith('factory:c21:') and key.endswith(':coverage')):
                    actors[key]=actor
        for mid,actor in getattr(self.view,'_factory_actors',{}).items():
            actors['preview_base:'+mid]=actor
        self.saved={identity:state for identity,state in self.saved.items() if actors.get(identity[0]) is state[0]}
        for key,actor in actors.items():
            hide=key=='factory:c22:transfers' or key.startswith(('bbox_face_','bbox_grid_','face_grid_','factory_coverage:')) or key in ('bbox_wire','bbox_solid','sel_mesh','coverage_preview') or key.endswith(':coverage')
            arrow=key.startswith(('arr_','factory:c25:'))
            base=key=='base_mesh' or key.startswith('preview_base:')
            if not (hide or arrow or base): continue
            identity=(key,id(actor))
            if identity not in self.saved:
                self.saved[identity]=(actor,actor.GetVisibility(),actor.GetPickable(),actor.GetProperty().GetOpacity())
            _,visible,pickable,opacity=self.saved[identity]
            if base:
                if key=='base_mesh':
                    actor.SetVisibility(True); actor.GetProperty().SetOpacity(1.)
            elif arrow:
                actor.SetVisibility(bool(arrows)); actor.SetPickable(False)
            else:
                actor.SetVisibility(False); actor.SetPickable(False)

    def has_visible_arrows(self):
        return any((key.startswith(('arr_','factory:c25:'))) and bool(actor.GetVisibility())
                   for (key,_),(actor,*_) in self.saved.items())

    def restore(self):
        if not self.saved: return
        actors=dict(self.view._actors)
        if hasattr(self.view,'_factory_actors'):
            actors.update(self.view.plotter.renderer.actors)
            actors.update({'preview_base:'+mid:a for mid,a in self.view._factory_actors.items()})
        for (key,_),(actor,visible,pickable,opacity) in self.saved.items():
            if actors.get(key) is actor:
                if key.startswith('preview_base:'):
                    model=getattr(self.view,'_factory_models',{}).get(key.split(':',1)[1])
                    if model is not None: visible=bool(model.visible)
                actor.SetVisibility(visible); actor.SetPickable(pickable); actor.GetProperty().SetOpacity(opacity)
        self.saved.clear()
