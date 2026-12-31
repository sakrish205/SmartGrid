import numpy as np
import pytest

from app.animation.timeline import Segment, Timeline, frame, transit


def segment(a,b,on=True,speed=450):
    return Segment(np.array([a,b]),np.repeat(np.eye(3)[None],2,axis=0),speed,on,100,200,'part','paint')


def test_duration_and_position():
    t=Timeline([segment([0,0,0],[900,0,0])]); assert t.total==2
    assert np.allclose(t.sample(1)[0],[450,0,0]); assert not t.sample(2)[-1]


def test_gap_rejected():
    with pytest.raises(ValueError,match='Disconnected'): Timeline([segment([0,0,0],[1,0,0]),segment([2,0,0],[3,0,0])])


def test_transit_speed_and_state():
    a=segment([0,0,0],[450,0,0]); b=segment([900,0,0],[1350,0,0]); c=transit([[450,0,0],[900,0,0]],a,b)
    t=Timeline([a,c,b]); assert t.total==3; assert not t.sample(1.5)[-1]; assert t.sample(2.5)[-1]


def test_frame_and_snapshot():
    r=frame([0,0,1],[1,0,0]); assert np.allclose(r[:,2],[0,0,-1]); assert np.isclose(np.linalg.det(r),1)
    s=segment([0,0,0],[1,0,0]); assert not s.points.flags.writeable
    with pytest.raises(ValueError): s.points.setflags(write=True)


def test_invalid_orientation():
    with pytest.raises(ValueError): frame([0,0,0],[1,0,0])


def test_rotation_midpoint():
    from scipy.spatial.transform import Rotation
    r=Rotation.from_euler('z',[[0],[90]],degrees=True).as_matrix()
    s=Segment([[0,0,0],[900,0,0]],r,450,True,100,200,'part','paint')
    assert np.allclose(Timeline([s]).sample(1)[1],Rotation.from_euler('z',45,degrees=True).as_matrix())


def test_surface_time():
    from types import SimpleNamespace

    from app.animation.coverage import first_hits
    mesh=SimpleNamespace(triangles=np.array([[[0,0,0],[1,0,0],[0,1,0]]]),face_normals=np.array([[0,0,1]]))
    r=np.repeat(frame([0,0,1],[1,0,0])[None],2,axis=0)
    s=Segment([[-100,0,200],[100,0,200]],r,100,True,20,200,'part','paint')
    ids,hits=first_hits(mesh,np.eye(4),[3],Timeline([s]),'part')
    assert ids.tolist()==[0]; assert np.all(hits>0); assert np.all(hits<2)


@pytest.mark.parametrize("count", [1, 5, 6, 100])
def test_render_line_cell_rgb(count):
    pytest.importorskip("pyvista")
    from app.animation.actors import line_geometry
    points=np.arange(count*6,dtype=float).reshape(-1,3)
    poly=line_geometry(points)
    assert poly.n_cells==poly.n_lines==count
    assert poly.n_verts==0
    poly.cell_data["rgb"]=np.tile([34,197,94],(count,1)).astype(np.uint8)
    assert poly.cell_data["rgb"].shape==(count,3)
    assert np.array_equal(poly.points,points)


@pytest.mark.parametrize('counts,expected', [([0,0,0],[]),([7,0,0],[0]),([0,3,7],[1,2]),([0,0,0],[])])
def test_reached_surface_topology(counts,expected):
    pytest.importorskip('pyvista')
    from app.animation.actors import reached_surface
    points=np.arange(27,dtype=float).reshape(-1,3)
    poly=reached_surface(points,np.asarray(counts))
    if not expected:
        assert poly is None
    else:
        assert poly.n_cells==len(expected)
        assert poly.faces.reshape(-1,4)[:,1:].tolist()==[[3*i,3*i+1,3*i+2] for i in expected]
        assert poly.cell_data['rgb'].shape==(len(expected),3)


def test_future_surface_not_credited_at_gap():
    from types import SimpleNamespace

    from app.animation.coverage import first_hits
    r=np.repeat(frame([0,0,1],[1,0,0])[None],2,axis=0)
    mesh=SimpleNamespace(triangles=np.array([[[0,0,0],[1,0,0],[0,1,0]],[[1000,0,0],[1001,0,0],[1000,1,0]]]),face_normals=np.array([[0,0,1],[0,0,1]]))
    s=Segment([[-100,0,200],[100,0,200]],r,100,True,20,200,'part','paint')
    t=Timeline([s],'Missing connector')
    ids,hits=first_hits(mesh,np.eye(4),[3,3],t,'part')
    assert ids.tolist()==[0,1]
    assert np.all(np.isfinite(hits[0])) and np.all(np.isinf(hits[1]))
    assert not t.sample(t.total)[-1]


def test_r3_visibility_restore():
    from types import SimpleNamespace as NS

    from app.animation.visibility import Visibility
    class Actor:
        def __init__(self,v=1,o=1.): self.v=v; self.o=o; self.p=1
        def GetVisibility(self): return self.v
        def SetVisibility(self,v): self.v=v
        def GetPickable(self): return self.p
        def SetPickable(self,p): self.p=p
        def GetProperty(self): return self
        def GetOpacity(self): return self.o
        def SetOpacity(self,o): self.o=o
    base=Actor(0,.35); face=Actor(); arrow=Actor(0); path=Actor()
    view=NS(_actors={'base_mesh':base,'bbox_face_LEFT':face,'arr_x':arrow,'pass_x':path})
    vis=Visibility(view,NS(_factory_active=False)); vis.sync(True)
    assert base.v and base.o==1 and not face.v and arrow.v and path.v
    vis.sync(False); assert not arrow.v
    vis.restore(); assert not base.v and base.o==.35 and face.v and not arrow.v and path.v


def test_r3_final_pass_and_travel():
    a=segment([0,0,0],[450,0,0]); b=segment([900,0,0],[1350,0,0]); c=transit([[450,0,0],[900,0,0]],a,b)
    t=Timeline([a,c,b]); assert np.allclose(t.sample(t.total)[0],b.points[-1]); assert not t.sample(t.total)[-1]


@pytest.mark.parametrize('condition', ['flagged','unchecked','missing','invalid','clear'])
def test_r3_standard_connector_policy(monkeypatch,condition):
    import sys
    from dataclasses import dataclass
    from types import ModuleType
    from types import SimpleNamespace as NS

    from app.animation import adapters
    @dataclass
    class Route:
        passes: list
        connections: list
        region_id: str='LEFT'
    def paint(i,a,b):
        return NS(id=i,points=np.array([a,b],float),tangent=None,process_state=None)
    left=paint(0,[0,0,20],[10,0,20]); right=paint(1,[20,0,20],[30,0,20])
    points=[[10,0,20],[20,0,20]] if condition!='invalid' else [[11,0,20],[20,0,20]]
    links=[] if condition=='missing' else [NS(id=0,from_pass_id=0,to_pass_id=1,points=np.array(points),process_state=None)]
    route=Route([left,right],links)
    neutral=ModuleType('app.export.neutral_geometry'); neutral.pass_normal=lambda *a: np.array([0.,0.,1.])
    clearance=ModuleType('app.path.automatic_clearance')
    def check(*a,details=None):
        if condition=='unchecked': raise ValueError('unavailable')
        if condition=='flagged': details.append({'kind':'connector','flag':'collision'})
    clearance.detect_automatic_clearance=check
    monkeypatch.setitem(sys.modules,neutral.__name__,neutral); monkeypatch.setitem(sys.modules,clearance.__name__,clearance)
    monkeypatch.setattr(adapters,'context',lambda *a:(None,('test',),None))
    monkeypatch.setattr(adapters,'profile',lambda:NS(nozzle_radius_mm=1.))
    window=NS(_last_params=NS(standoff_mm=20,spray_width_mm=100,paint_speed_mmpm=27000,path_mode='Conform'),_model=NS(data=NS(trimesh_mesh=None)),_current_routes=[route],_ensure_coverage=lambda:None)
    _,_,timeline,_,_=adapters.capture(window,'All')
    if condition in ('missing','invalid'):
        assert timeline.warning and len(timeline.segments)==1
    else:
        assert not timeline.warning and len(timeline.segments)==3
        assert not timeline.segments[1].on
        assert np.allclose(timeline.sample(timeline.total)[0],right.points[-1])
    if condition=='flagged': assert 'COLLISION' in timeline.notice
    if condition=='unchecked': assert 'unavailable' in timeline.notice


def test_v74b_face_event_buffer():
    from app.animation.surface import GREEN, FaceColours
    base=[80,90,100]
    hits=np.array([[2,3,4,5,6,7,8],[0,1,2,3,4,5,6],[np.inf]*7])
    b=FaceColours(5,base,[3,1,4],hits)
    assert np.all(b.rgb==base)
    assert b.seek(0) and np.array_equal(b.rgb[1],GREEN)
    assert not b.seek(1)
    assert b.seek(2) and np.array_equal(b.rgb[3],GREEN)
    assert np.array_equal(b.rgb[4],base)
    assert b.seek(1) and np.array_equal(b.rgb[3],base)
    assert b.seek(0,False) and np.all(b.rgb==base)


@pytest.mark.parametrize('ids,hits', [([1,1],np.zeros((2,7))),([5],np.zeros((1,7))),([0],np.full((1,7),np.nan)),([0],np.zeros((1,6)))])
def test_v74b_invalid_face_mapping(ids,hits):
    from app.animation.surface import FaceColours
    with pytest.raises(ValueError): FaceColours(3,[1,2,3],ids,hits)


def test_v74b_source_surface_topology():
    pytest.importorskip('pyvista')
    from types import SimpleNamespace as NS

    from app.animation.surface import GREEN, FaceColours, source_surface
    mesh=NS(vertices=np.array([[0.,0,0],[1,0,0],[0,1,0],[1,1,0]]),faces=np.array([[0,1,2],[1,3,2]]))
    poly=source_surface(mesh)
    assert poly.n_cells==2 and poly.n_verts==0
    b=FaceColours(2,[100,100,100],[1],np.zeros((1,7)))
    poly.cell_data['paint_rgb']=b.rgb
    b.rgb=poly.cell_data['paint_rgb']; b.seek(0)
    poly.GetCellData().GetArray('paint_rgb').Modified()
    assert np.array_equal(poly.cell_data['paint_rgb'][1],GREEN)
    assert np.array_equal(poly.cell_data['paint_rgb'][0],[100,100,100])


def test_v74b_factory_scene_restore_after_switch():
    from types import SimpleNamespace as NS

    from app.animation.visibility import Visibility
    class Actor:
        v=1; p=1; o=1.
        def GetVisibility(self): return self.v
        def SetVisibility(self,v): self.v=v
        def GetPickable(self): return self.p
        def SetPickable(self,p): self.p=p
        def GetProperty(self): return self
        def GetOpacity(self): return self.o
        def SetOpacity(self,o): self.o=o
    base=Actor(); cov=Actor(); fixtures=Actor()
    view=NS(_actors={},_factory_actors={'a':base},_factory_models={'a':NS(visible=True)},plotter=NS(renderer=NS(actors={'factory:c21:a:coverage':cov,'factory:fixture':fixtures})))
    window=NS(_factory_active=True)
    v=Visibility(view,window); v.sync(); assert not cov.v and fixtures.v
    base.SetVisibility(False); window._factory_active=False; v.restore()
    assert base.v and cov.v and fixtures.v


def test_preview2_occlusion_and_side():
    from types import SimpleNamespace as NS

    from app.animation.coverage import first_hits
    r=np.repeat(frame([0,0,1],[1,0,0])[None],2,axis=0)
    mesh=NS(triangles=np.array([[[0,0,0],[10,0,0],[0,10,0]],[[0,0,-1],[10,0,-1],[0,10,-1]]]),face_normals=np.array([[0,0,1],[0,0,1]]))
    s=Segment([[-5,0,20],[15,0,20]],r,100,True,20,20,'part','paint')
    ids,hits=first_hits(mesh,np.eye(4),[3,3],Timeline([s]),'part',sided=True)
    assert np.isfinite(hits[0,0]).any() and np.isinf(hits[:,1]).all() and np.isinf(hits[1,0]).all()


def test_preview2_colour_and_video_times():
    from app.animation.surface import FaceColours
    from app.animation.video import frame_times
    b=FaceColours(2,[1,2,3],[0],np.zeros((1,7))); b.seek(0); b.set_colour([255,0,0]); assert b.rgb.tolist()==[[255,0,0],[1,2,3]]
    b.seek(0,False); assert b.rgb.tolist()==[[1,2,3],[1,2,3]]
    t=list(frame_times(1.03,30,2)); assert t[0]==0 and t[-1]==1.03 and len(t)==17
