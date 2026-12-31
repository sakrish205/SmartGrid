from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from app.animation.demo_surface import demo_first_hits, sample_poses
from app.animation.timeline import Segment, Timeline, frame


def fixture(reverse=False):
    vertices=np.array([[0.,0,0],[1,0,0],[0,1,0],[0,0,-.1],[1,0,-.1],[0,1,-.1]])
    faces=np.arange(6).reshape(2,3)
    mesh=SimpleNamespace(vertices=vertices,faces=faces,triangles=vertices[faces],face_normals=np.array([[0.,0,1],[0,0,1]]))
    pts=np.array([[0.,0,1],[.5,0,1],[1,0,1]])
    matrices=np.stack([frame([0,0,1],[1,0,0])]*3)
    return mesh,Segment(pts,matrices,1.,True,2.,1.,'part','paint')


def test_demo_opaque_layers_and_bound():
    mesh,seg=fixture(); stats={}
    ids,hits=demo_first_hits(mesh,np.eye(4),[3,3],Timeline([seg]),'part',unsigned=True,metrics=stats)
    assert ids.tolist()==[0,1]
    assert hits.shape==(2,2,7)
    assert np.isfinite(hits[0,0]).any()
    assert np.isinf(hits[:,1]).all() and np.isinf(hits[1,0]).all()
    assert stats['rays']<=9*stats['poses']


def test_demo_transformed_meshflow_mask():
    from scipy.spatial.transform import Rotation
    mesh,seg=fixture(); T=np.eye(4); T[:3,:3]=Rotation.from_euler('x',38,degrees=True).as_matrix(); T[:3,3]=[8,4,12]
    s=replace(seg,points=seg.points@T[:3,:3].T+T[:3,3],matrices=T[:3,:3]@seg.matrices,face_ids=np.array([0]))
    _,a=demo_first_hits(mesh,T,[3,3],Timeline([s]),'part',unsigned=True)
    assert np.isfinite(a[0,0]).any() and np.isinf(a[:,1]).all()


def test_demo_excluded_front_still_blocks():
    mesh,seg=fixture(); _,hits=demo_first_hits(mesh,np.eye(4),[0,3],Timeline([seg]),'part',unsigned=True)
    assert np.isinf(hits).all()


def test_demo_reverse_shell_and_gun_off():
    mesh,seg=fixture(); mesh.triangles=mesh.triangles[:1]; mesh.faces=mesh.faces[:1]
    mesh.face_normals=mesh.face_normals[:1]; seg=replace(seg,points=seg.points*np.array([1,1,-1]),matrices=np.stack([frame([0,0,-1],[1,0,0])]*3))
    _,hits=demo_first_hits(mesh,np.eye(4),[3],Timeline([seg]),'part',unsigned=True)
    assert np.isfinite(hits[1,0]).any() and np.isinf(hits[0,0]).all()
    _,hits=demo_first_hits(mesh,np.eye(4),[3],Timeline([replace(seg,on=False)]),'part',unsigned=True)
    assert np.isinf(hits).all()


def test_demo_cancel_and_sampling():
    mesh,seg=fixture()
    with pytest.raises(InterruptedError): demo_first_hits(mesh,np.eye(4),[3,3],Timeline([seg]),'part',cancel=lambda:True)
    points=np.column_stack([np.linspace(0,100,1001),np.zeros(1001),np.ones(1001)])
    dense=replace(seg,points=points,matrices=np.repeat(seg.matrices[:1],len(points),axis=0),width=30.)
    poses=list(sample_poses(dense))
    assert len(poses)==11
    np.testing.assert_allclose(poses[-1][0],points[-1]); assert poses[-1][2]==pytest.approx(100.)
