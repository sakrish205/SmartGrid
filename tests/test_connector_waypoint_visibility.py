"""Test actual viewer methods with a minimal rendering double."""
import ast
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest


class Actor:
    def __init__(self, data): self.data=data; self.visible=True
    def SetVisibility(self, value): self.visible=bool(value)
    def GetVisibility(self): return self.visible
    def GetMapper(self): return self
    def SetResolveCoincidentTopologyToPolygonOffset(self): pass
    def SetRelativeCoincidentTopologyLineOffsetParameters(self,*args): pass

@pytest.fixture
def viewer():
    path=Path(__file__).resolve().parents[1]/'app/ui/viewer.py'
    cls=next(x for x in ast.parse(path.read_text(encoding='utf-8')).body if isinstance(x,ast.ClassDef) and x.name=='MeshViewer')
    names={'show_route','set_connectors_visible'}
    env={'np':np,'PaintRoute':object,'pv':SimpleNamespace(PolyData=lambda x:x),'_make_multiline':lambda x:x}
    exec(compile(ast.Module(body=[x for x in cls.body if isinstance(x,ast.FunctionDef) and x.name in names],type_ignores=[]),str(path),'exec'),env)
    class Viewer:
        def __init__(self):
            self._actors={};self._mesh_data=None;self._show_connectors=True
            self._colors={'pass_forward':'orange','pass_reverse':'red','connector':'pink'}
            self.plotter=SimpleNamespace(add_mesh=lambda data,**kw:Actor(data),render=lambda:None)
        def clear_route(self,render=False): self._actors.clear()
    for name in names:setattr(Viewer,name,env[name])
    return Viewer()

def route():
    p=lambda x:SimpleNamespace(points=np.array(x,float),id=0,is_forward=True)
    return SimpleNamespace(passes=[p([[0,0,0],[1,0,0],[2,0,0]]),p([[4,0,0],[5,0,0]])],connections=[p([[2,0,0],[3,1,0],[4,0,0]])])

@pytest.mark.parametrize('initial',[True,False])
def test_toggle_and_regeneration(viewer,initial):
    v=viewer;v.set_connectors_visible(initial);r=route();v.show_route([r],show_waypoints=True)
    for flag in (initial,not initial,initial):
        v.set_connectors_visible(flag)
        assert v._actors['conn_0'].visible==flag
        assert v._actors['wpt_conn_0'].visible==flag
        assert v._actors['wpt_ends_0'].visible and v._actors['wpt_0'].visible
        np.testing.assert_array_equal(v._actors['wpt_conn_0'].data,[[3,1,0]])
    v.show_route([r],show_waypoints=True)
    assert v._actors['wpt_conn_0'].visible==initial
    np.testing.assert_array_equal(r.connections[0].points,[[2,0,0],[3,1,0],[4,0,0]])

def test_waypoints_disabled_remain_disabled(viewer):
    v=viewer;v.show_route([route()],show_waypoints=False)
    v.set_connectors_visible(False);v.set_connectors_visible(True)
    assert not any(k.startswith('wpt_') for k in v._actors)
