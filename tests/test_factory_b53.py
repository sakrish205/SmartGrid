"""Rotation-aware preview and spatial index regression."""
import numpy as np
import pytest
import trimesh
from scipy.spatial.transform import Rotation

from app.factory.contact_geometry import ContactAnalysis
from app.factory.mount_search import prepare_preview_mounts
from app.factory.mounting import MountSpec
from app.factory.validation import validate_model
from tests.test_factory_layout import configure, workspace


def test_index_matches_brute_force():
    rng=np.random.default_rng(53)
    mesh=trimesh.creation.icosphere(subdivisions=3,radius=50)
    a=ContactAnalysis(mesh,Rotation.from_euler('xyz',[30,-30,45],degrees=True).as_matrix(),np.array([1.,2.,3.]),800.)
    for _ in range(500):
        xy=rng.uniform(-60,60,2); width=rng.uniform(0,40); h=width/2
        expected=np.flatnonzero(np.all(a.hi[:,:2]>=xy-h-a.tol,axis=1)&np.all(a.lo[:,:2]<=xy+h+a.tol,axis=1))
        np.testing.assert_array_equal(a.nearby(xy,width),expected)


def test_analytical_contact_height():
    v=np.array([[-100,-100,10],[-100,100,-50],[100,-100,50],[100,100,-10]])
    mesh=trimesh.Trimesh(vertices=v,faces=[[0,1,2],[1,3,2]],process=False)
    a=ContactAnalysis(mesh,np.eye(3),np.zeros(3),800.)
    for xy in np.random.default_rng(53).uniform(-90,90,(500,2)):
        z,_=a.contact_at(xy)
        assert z==pytest.approx(800+.2*xy[0]-.3*xy[1],abs=1e-10,rel=0)


@pytest.mark.parametrize('stand',['Pedestal','Dual post','Frame'])
@pytest.mark.parametrize('angles',[(0,0,0),(30,0,0),(0,-30,0),(30,20,45)])
def test_rotated_cuboid_preview(stand,angles):
    w=workspace(1);configure(w);ids=(w.active.model_id,);w.select(ids)
    p=prepare_preview_mounts(w.ordered_models(),ids,MountSpec(side='BOTTOM',stand=stand,angles=angles),w.layout_config)
    w.commit_preview_mounts(p,ids,w.revision)
    assert not validate_model(w.active)
