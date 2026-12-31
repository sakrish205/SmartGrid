import numpy as np
import trimesh

from app.meshflow.recovery_stations import supported_windows


def test_stations_use_real_samples_and_exclude_incompatible_normals():
    mesh=trimesh.Trimesh(vertices=[[0,0,0],[4,0,0],[0,4,0],[0,0,1],[0,4,1],[0,0,5]],faces=[[0,1,2],[3,4,5]],process=False)
    ids=np.array([0,0,1]); pts=np.array([[.2,.2,0],[.2,3,0],[0,1,2]])
    d,s,n=np.eye(3)
    windows=supported_windows(mesh,ids,pts,np.array([1.,1.,100.]),d,s,n,10,[])
    assert windows
    assert {a for a,_,_ in windows}=={.2,3.}
    assert all(b<=.2<=c for _,b,c in windows)


def test_stations_are_bounded_and_skip_attempted_windows():
    mesh=trimesh.creation.box()
    ids=np.flatnonzero(abs(mesh.face_normals[:,2])>.5)
    pts=mesh.triangles_center[ids]; d,s,n=np.eye(3)
    w=np.ones(len(ids))
    first=supported_windows(mesh,ids,pts,w,d,s,n,10,[],limit=1)
    assert len(first)==1
    second=supported_windows(mesh,ids,pts,w,d,s,n,10,first,limit=8)
    assert all(abs(a-first[0][0])>=.5 or b>first[0][2] or c<first[0][1] for a,b,c in second)
    assert supported_windows(mesh,ids,pts,w,d,s,n,10,[],limit=0)==[]
