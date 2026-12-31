import numpy as np

from app.path import generation_cache as gc
from app.path.surface_domains import frame_scope


def test_exact_query_reuse_and_scope():
    calls=[]
    @gc.cached_query
    def query(locator,p):
        calls.append(1);return float(np.sum(p))
    loc=object()
    @gc.generation_cache
    def run():
        assert query(loc,np.array([1.,2.]))==3
        assert query(loc,np.array([1.,2.]))==3
        assert query(loc,np.array([1.,2.00000001]))!=3
        assert query(object(),np.array([1.,2.]))==3
    run();run();assert len(calls)==6


def test_visibility_cache_frame_identity_and_copy():
    calls=[]; mesh=object(); ids=np.array([0,2],dtype=int)
    @gc.cached_visible_faces
    def visible(m,pairs,up):
        calls.append(1);return np.array([len(calls)],dtype=int)
    @gc.generation_cache
    def run():
        a=visible(mesh,[('LEFT',ids)],2);a[0]=99
        assert visible(mesh,[('LEFT',ids)],2)[0]==1
        with frame_scope(mesh,[('LEFT',ids,(np.eye(3)[0],np.eye(3)[1],np.eye(3)[2]))]):
            assert visible(mesh,[('LEFT',ids)],2)[0]==2
            assert visible(mesh,[('LEFT',ids)],2)[0]==2
        assert visible(mesh,[('LEFT',ids)],2)[0]==1
        assert visible(mesh,[('LEFT',np.array([0,3]))],2)[0]==3
    run();assert len(calls)==3


def test_cache_bounds():
    c=gc.Cache();c.limit=1024;c.count=2
    for i in range(8):c.get(i,lambda:i)
    assert len(c.items)<=2 and c.bytes<=c.limit


def test_cache_reset_after_exception():
    @gc.generation_cache
    def run():raise ValueError('test')
    import pytest
    with pytest.raises(ValueError):run()
    assert gc._state.get() is None


def test_model_actor_restored_without_coverage():
    from types import SimpleNamespace

    from app.ui.viewer import MeshViewer
    class Actor:
        def __init__(self):self.visible=False
        def SetVisibility(self,value):self.visible=value
        def GetPickable(self):return False
    class Plotter:
        def __init__(self):self.renderer=SimpleNamespace(actors={});self.renders=0
        def add_actor(self,actor,**kwargs):
            assert kwargs['reset_camera'] is False
            self.renderer.actors[kwargs['name']]=actor
        def render(self):self.renders+=1
    actor=Actor();plotter=Plotter();dummy=SimpleNamespace(_actors={'base_mesh':actor},plotter=plotter)
    MeshViewer.restore_base_mesh(dummy)
    assert actor.visible and plotter.renderer.actors['smartgrid_base_mesh'] is actor
    actor.visible=False;dummy._actors['coverage_preview']=object()
    MeshViewer.restore_base_mesh(dummy);assert not actor.visible


def test_mode_change_preserves_selection_and_clears_stale_route():
    from types import SimpleNamespace

    from app.main_window import MainWindow
    events=[];selected={'LEFT'}
    dummy=SimpleNamespace(_closing=False,_factory_active=False,_worker=None,_load_worker=None,
        _selected_regions=selected,_last_params=SimpleNamespace(path_mode='Adaptive'),
        _ribbon=SimpleNamespace(get_path_target=lambda:'conform'),
        _viewer=SimpleNamespace(restore_base_mesh=lambda:events.append('restore')),
        _clear_paths=lambda:events.append('clear'),_auto_set_direction=lambda:events.append('direction'),
        _sync_standard_export_controls=lambda:events.append('export'))
    MainWindow._on_path_mode_changed(dummy)
    assert events==['clear','restore','direction','export'] and dummy._selected_regions=={'LEFT'}


def test_shared_locator_lifetime():
    mesh=object();calls=[]
    def factory(m):
        calls.append(m);return object()
    @gc.generation_cache
    def run():
        assert gc.scoped_first_surface(mesh,factory) is gc.scoped_first_surface(mesh,factory)
    run();run();assert len(calls)==2


def test_validated_run_reuse_preserves_evidence_and_arrays():
    from collections import Counter
    calls=[];loc=object();q=np.array([[0.,0.,0.],[1.,0.,0.]]);n=np.array([[0.,0.,1.],[0.,0.,1.]])
    @gc.cached_validated_runs
    def fit(surface,normals,spacing,h,locator,probe,diagnostics,max_angle,*,ranges_out=None):
        calls.append(1);diagnostics['refined_waypoint_standoff']+=2
        ranges_out.append((0.,1.));return [(surface+normals*h,normals.copy(),.25)]
    @gc.generation_cache
    def run():
        a=Counter();ar=[];b=Counter();br=[]
        first=fit(q,n,0.,100.,loc,5.,a,15.,ranges_out=ar)
        first[0][0][0,0]=42
        second=fit(q,n,0.,100.,loc,5.,b,15.,ranges_out=br)
        assert a==b==Counter(refined_waypoint_standoff=2) and ar==br==[(0.,1.)]
        assert np.array_equal(second[0][0],q+n*100.)
        fit(q,n,0.,101.,loc,5.,Counter(),15.)
    run();assert len(calls)==2
