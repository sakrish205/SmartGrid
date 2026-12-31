"""Exercise the exact viewer overlay methods with fake actors, no Qt display."""
import ast
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest


@pytest.fixture
def viewer():
    source=Path(__file__).resolve().parents[1]/'app/ui/viewer.py'
    tree=ast.parse(source.read_text(encoding='utf-8'))
    cls=next(x for x in tree.body if isinstance(x,ast.ClassDef) and x.name=='MeshViewer')
    names={'show_face_grid_planes','show_adaptive_grid','show_face_grid_plane'}
    methods=[x for x in cls.body if isinstance(x,ast.FunctionDef) and x.name in names]
    calls=[]
    def render_plane(plotter,corners,color,*a):
        if corners is None: return None
        calls.append(color);return object(),object()
    def mk_grid(*a): return SimpleNamespace(n_points=4)
    env={'np':np,'_render_plane_quad':render_plane,'_make_plane_grid':mk_grid,
         '_make_multiline':lambda x:x,'adaptive_marker_points':lambda grid,route:route}
    exec(compile(ast.Module(body=methods,type_ignores=[]),str(source),'exec'),env)
    class Viewer:
        _FACE_PLANE_COLOR='blue';_SPRAY_PLANE_COLOR='red'
        def __init__(self):
            self._actors={'base_mesh':object(),'route':object()}
            self._colors={}
            self.plotter=SimpleNamespace(remove_actor=lambda x:None,render=lambda:None,add_mesh=lambda *a,**kw:object())
    for name in names: setattr(Viewer,name,env[name])
    return Viewer(),calls

@pytest.mark.parametrize('adaptive',[False,True])
def test_overlays_hidden_by_default_and_grid_toggle_is_reversible(viewer,adaptive):
    v,calls=viewer; corners=np.zeros((4,3));mesh=v._actors['base_mesh'];route=v._actors['route']
    grid=np.array([[[0.,0.,0.],[1.,0.,0.]],[[0.,1.,0.],[1.,1.,0.]]])
    def show(flag):
        if adaptive:v.show_adaptive_grid(corners,grid,show_grid=flag,route_points=np.zeros((2,3)))
        else:v.show_face_grid_planes(corners,corners,step_spacing=10.,show_grid=flag)
    show(False);assert not calls and set(v._actors)=={'base_mesh','route'}
    show(True);assert calls==(['blue'] if adaptive else ['blue','red'])
    assert any(k.startswith('face_grid_') for k in v._actors)
    show(False);assert set(v._actors)=={'base_mesh','route'}
    assert v._actors['base_mesh'] is mesh and v._actors['route'] is route

def test_explicit_spray_plane_helper_still_shows_requested_plane(viewer):
    v,calls=viewer;v.show_face_grid_plane(np.zeros((4,3)))
    assert calls==['red']
