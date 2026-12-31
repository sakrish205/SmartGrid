"""Bounded B5.5 candidate: support width and conservative boundary diagnostics."""
import numpy as np
import pytest
import trimesh

from app.factory.topology import _boundary_clusters, _small_caps, analyze_mesh
from app.factory.validation import Status, validate_model
from tests.test_factory_b52 import panel
from tests.test_factory_b54 import mount


@pytest.mark.parametrize('stand,count',[('Pedestal',1),('Dual post',2),('Frame',4)])
def test_adaptive_support_width_floor(stand,count):
    m=mount(panel(),stand=stand)
    posts=[p for p in m.fixture.parts if p.name=='post']
    assert len(posts)==count
    assert all(min(p.half[:2])*2>=8.-1e-8 for p in posts)
    assert not any(f.status==Status.INVALID for f in validate_model(m))

def test_six_corner_small_cap_is_diagnostic_only():
    # A small hexagonal pyramid without its base, alongside a large closed body.
    t=np.arange(6)*np.pi/3
    v=np.vstack((np.column_stack((.1*np.cos(t),.1*np.sin(t),np.zeros(6))),[0,0,.1]))
    f=np.array([[i,(i+1)%6,6] for i in range(6)])
    small=trimesh.Trimesh(vertices=v,faces=f,process=False)
    small.apply_translation([900.,0.,0.])
    mesh=trimesh.util.concatenate((trimesh.creation.box(extents=[1000.]*3),small))
    before=mesh.faces.copy(); report=analyze_mesh(mesh)
    assert len(report.solid_components)==1
    c=report.unresolved_components[0]
    assert c.caps==4 and not c.verified_solid
    np.testing.assert_array_equal(mesh.faces,before)

def test_boundary_diagnostics_do_not_certify_open_surface():
    mesh=panel(); report=analyze_mesh(mesh)
    assert not report.solid_components
    assert 'Source boundary clusters:' in report.details()
    assert 'cycles exceeding diagnostic cap diameter' in report.details()

def test_star_boundary_not_capped():
    t=np.arange(5)*2*np.pi/5
    v=np.vstack((np.column_stack((.1*np.cos(t),.1*np.sin(t),np.zeros(5))),[0,0,.1]))
    seq=[0,2,4,1,3]; f=np.array([[a,b,5] for a,b in zip(seq,seq[1:]+seq[:1])])
    clusters,_,_=_boundary_clusters(v,f)
    caps,n=_small_caps(v,f,clusters,1.,lambda:False)
    assert n==0 and len(caps)==0
