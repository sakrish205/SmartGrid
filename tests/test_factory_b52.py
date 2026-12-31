"""Source-triangle conforming contact columns: conservative geometry tests."""
from dataclasses import replace

import numpy as np
import pytest
import trimesh

from app.factory.contact_geometry import ContactAnalysis, adaptive_fixture
from app.factory.mount_search import prepare_preview_mounts
from app.factory.mounting import MountSpec, box_part, propose_mount
from app.factory.validation import Status, validate_model
from tests.test_factory_layout import configure, workspace


def panel(n=17):
    # Generic tessellated nonplanar underside; winding faces the floor.
    x=np.linspace(-80.,80.,n); y=x.copy()
    v=np.array([(a,b,.001*a*a+.002*b*b) for b in y for a in x]); f=[]
    for j in range(n-1):
        for i in range(n-1):
            k=j*n+i; f.extend(((k,k+n,k+1),(k+1,k+n,k+n+1)))
    return trimesh.Trimesh(vertices=v,faces=f,process=False)


def analysis(mesh=None):
    return ContactAnalysis(panel() if mesh is None else mesh,np.eye(3),np.zeros(3),800.)


def test_contact_cap_closed_and_follows_multiple_triangles():
    a=analysis(); v,f,cap=a.cap((1.,2.),24.)
    solid=trimesh.Trimesh(vertices=v,faces=f,process=False)
    assert solid.is_watertight and solid.is_winding_consistent and solid.volume>0
    assert len(cap.face_ids)>2 and np.ptp(v[:len(v)//2,2])>0.1
    assert cap.bottom==pytest.approx(v[:,2].min())
    assert np.ptp(v[:,0])==pytest.approx(24.)


def test_no_contact_over_hole():
    m=panel(); centres=m.triangles_center
    m.update_faces(~((np.abs(centres[:,0])<10.)&(np.abs(centres[:,1])<10.)))
    with pytest.raises(ValueError): analysis(m).cap((15.,0.),24.)


def test_overlapping_disconnected_sheet_not_accepted():
    m=panel(); other=m.copy(); m=trimesh.util.concatenate((m,other))
    with pytest.raises(ValueError): analysis(m).cap((1.,2.),24.)


def test_obstructing_vertical_triangle_rejected():
    m=trimesh.util.concatenate((panel(),trimesh.Trimesh(vertices=[[5.,-5.,-5.],[5.,5.,-5.],[5.,5.,5.]],faces=[[0,1,2]],process=False)))
    with pytest.raises(ValueError): analysis(m).cap((1.,2.),24.)


def test_contact_analysis_cancelled():
    with pytest.raises(InterruptedError): analysis().cap((1.,2.),24.,cancelled=lambda:True)


@pytest.mark.parametrize('stand,count',[('Pedestal',1),('Dual post',2),('Frame',4)])
def test_adaptive_fixture_independent_pad_proofs(stand,count):
    w=workspace(1,panel());configure(w);m=w.active
    T,f=propose_mount(m,MountSpec(side='BOTTOM',stand=stand))
    f=adaptive_fixture(m,T,f);m.transform=T;m.fixture=f
    pads=[p for p in f.parts if p.name=='pad'];posts=[p for p in f.parts if p.name=='post']
    assert len(pads)==len(posts)==count
    assert all(p.contact_footprint is not None for p in pads)
    assert not any(p.name=='head' for p in f.parts)
    assert all(p.contact_footprint.bottom==pytest.approx(q.vertices[:,2].max()) for p,q in zip(pads,posts))
    findings=validate_model(m)
    assert len(findings)==1 and findings[0].status==Status.UNCERTAIN and 'containment cannot be certified' in findings[0].message
    if count>1: assert len({round(p.contact_footprint.bottom,6) for p in pads})>1


def mounted_panel():
    w=workspace(1,panel());configure(w);m=w.active
    T,f=propose_mount(m,MountSpec(side='BOTTOM'));m.transform=T;m.fixture=adaptive_fixture(m,T,f)
    assert any(p.contact_footprint for p in m.fixture.parts)
    return m


def test_review_rejects_tampered_conformal_vertices():
    m=mounted_panel();f=m.fixture;p=next(p for p in f.parts if p.contact_footprint)
    v=p.vertices.copy();v[0,2]+=.1
    m.fixture=replace(f,parts=tuple(replace(p,vertices=v) if q is p else q for q in f.parts))
    assert any(x.status==Status.INVALID and 'Adaptive pad proof failed' in x.message for x in validate_model(m))


def test_review_rejects_post_interference():
    m=mounted_panel();f=m.fixture;p=next(p for p in f.parts if p.name=='post')
    bad=box_part('post',p.centre+[0.,0.,20.],p.half*2)
    m.fixture=replace(f,parts=tuple(bad if q is p else q for q in f.parts))
    assert any(x.status==Status.INVALID and 'post' in x.message for x in validate_model(m))


def test_review_translation_invariance():
    m=mounted_panel(); before=[(x.status,x.message) for x in validate_model(m)]
    m.transform=m.transform.copy();m.transform[:2,3]+=[120000.,-190000.]
    assert [(x.status,x.message) for x in validate_model(m)]==before


def test_manual_dimensions_unchanged():
    w=workspace(1,panel());configure(w);m=w.active
    T,f=propose_mount(m,MountSpec(side='BOTTOM',pad_width=20.))
    assert adaptive_fixture(m,T,f) is f


def test_preview_integrates_adaptive_fallback_and_reuses_source():
    w=workspace(2,panel(33));configure(w);ids=tuple(m.model_id for m in w.ordered_models());w.select(ids)
    proposals,_,_=prepare_preview_mounts(w.ordered_models(),ids,MountSpec(side='BOTTOM'),w.layout_config)
    assert proposals[0].fixture is proposals[1].fixture
    assert any(p.contact_footprint is not None for p in proposals[0].fixture.parts)
    assert all(m.fixture is None for m in w.ordered_models())


def test_closed_curved_mesh_preview_and_review():
    mesh=trimesh.creation.icosphere(subdivisions=4,radius=50.)
    w=workspace(1,mesh);configure(w);ids=(w.active.model_id,);w.select(ids)
    proposals=prepare_preview_mounts(w.ordered_models(),ids,MountSpec(side='BOTTOM'),w.layout_config)
    w.commit_preview_mounts(proposals,ids,w.revision)
    assert any(p.contact_footprint is not None for p in w.active.fixture.parts)
    assert not validate_model(w.active)
