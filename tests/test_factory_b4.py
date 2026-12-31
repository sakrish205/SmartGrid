"""Synthetic geometry regressions for directional, centre-priority mounting.

No production bumper or robot data is used. The existing full geometric
Review remains authoritative for all proposed fixtures.
"""
from dataclasses import replace

import numpy as np
import pytest
import trimesh

from app.factory.mounting import (
    MountSpec,
    _direction_accessible,
    box_part,
    propose_mount,
    select_patch,
    side_vector,
    source_locator,
)
from app.factory.validation import Status, validate_layout, validate_model
from tests.test_factory_layout import configure, workspace


def swept_panel():
    """Closed thin swept panel, with a recessed flat middle and curved ends."""
    xs=[-900.,-750.,-550.,-250.,250.,550.,750.,900.]
    ys=[350.,340.,180.,-130.,-130.,180.,340.,350.]
    vertices=[]; faces=[]
    for x,y in zip(xs,ys):
        vertices.extend([(x,y-40.,-100.),(x,y,-100.),(x,y,100.),(x,y-40.,100.)])
    for i in range(len(xs)-1):
        for j in range(4):
            a=4*i+j; b=4*i+(j+1)%4
            faces.extend([(a,b,b+4),(a,b+4,a+4)])
    faces.extend([(0,2,1),(0,3,2)])
    k=4*(len(xs)-1); faces.extend([(k,k+1,k+2),(k,k+2,k+3)])
    mesh=trimesh.Trimesh(vertices=vertices,faces=faces,process=False)
    trimesh.repair.fix_normals(mesh)
    assert mesh.is_watertight and mesh.is_winding_consistent
    return mesh


@pytest.mark.parametrize('stand',['Pedestal','Dual post','Frame'])
def test_recessed_right_mount_uses_centre_not_tip(stand):
    mesh=swept_panel(); vertices=mesh.vertices.copy(); faces=mesh.faces.copy()
    w=workspace(2,mesh); configure(w)
    w.mount_models([m.model_id for m in w.ordered_models()],MountSpec(side='RIGHT',stand=stand))
    for m in w.ordered_models():
        f=m.fixture
        assert abs(f.contact[0])<1e-6
        assert f.contact[1]==pytest.approx(-130.)  # outside old outer 10% band
        assert f.normal@side_vector('RIGHT',2)>.99
        assert f.contact[1]<mesh.bounds[:,1].mean()
        assert not validate_model(m)
    np.testing.assert_array_equal(mesh.vertices,vertices)
    np.testing.assert_array_equal(mesh.faces,faces)
    w.configure_layout(w.layout_config,True)
    assert validate_layout(w.ordered_models(),w.layout_config,True).status==Status.VALID


def test_oblique_right_face_found_without_reversing_normals():
    mesh=trimesh.creation.box(extents=[1800.,200.,80.])
    mesh.apply_transform(trimesh.transformations.rotation_matrix(np.pi/4,[1,0,0]))
    w=workspace(1,mesh); T,f=propose_mount(w.active,MountSpec(side='RIGHT'))
    facing=f.normal@side_vector('RIGHT',2)
    assert np.cos(np.deg2rad(55))<facing<np.cos(np.deg2rad(35))
    assert abs(f.contact[0])<1e-6
    np.testing.assert_allclose(T[:3,:3]@f.normal,[0.,0.,-1.],atol=1e-10)


def test_directional_ray_rejects_hidden_contact():
    a=trimesh.creation.box(extents=[400.,20.,200.]); a.apply_translation([0.,-100.,0.])
    b=a.copy(); b.apply_translation([0.,200.,0.]); mesh=trimesh.util.concatenate([a,b])
    locator=source_locator(mesh); direction=np.array([0.,1.,0.])
    assert not _direction_accessible(locator,mesh,[0.,-90.,0.],direction)
    assert _direction_accessible(locator,mesh,[0.,110.,0.],direction)
    w=workspace(1,mesh); _,f=propose_mount(w.active,MountSpec(side='RIGHT'))
    assert f.contact[1]==pytest.approx(110.)


def test_only_tip_candidates_rejected_but_manual_pick_allowed():
    a=trimesh.creation.box(extents=[120.,80.,80.]); a.apply_translation([-840.,0.,0.])
    b=a.copy(); b.apply_translation([1680.,0.,0.]); mesh=trimesh.util.concatenate([a,b])
    w=workspace(1,mesh)
    with pytest.raises(ValueError,match='central support'):
        propose_mount(w.active,MountSpec(side='RIGHT'))
    seed=int(np.argmax(mesh.face_normals[:,1])); _,f=propose_mount(w.active,MountSpec(side='Manual',seed=seed))
    assert abs(f.contact[0])>700. and seed in f.face_ids


def test_automatic_avoids_longitudinal_end_named_end_preserved():
    mesh=trimesh.creation.box(extents=[120.,200.,1800.]); w=workspace(1,mesh)
    _,auto=propose_mount(w.active,MountSpec())
    assert abs(auto.contact[2])<1e-6 and abs(auto.normal[2])<1e-8
    _,explicit=propose_mount(w.active,MountSpec(side='BOTTOM'))
    assert explicit.contact[2]==pytest.approx(-900.)


@pytest.mark.parametrize('width',[9.,12.,15.])
def test_automatic_pad_shrinks_to_narrow_planar_strip(width):
    mesh=trimesh.creation.box(extents=[1800.,width,100.]); w=workspace(1,mesh); configure(w)
    w.mount_models(w.selected_ids,MountSpec(side='TOP'))
    pad=next(p for p in w.active.fixture.parts if p.name=='pad')
    assert 8.<=2*pad.half[0]<=width
    assert not validate_model(w.active)


def test_closed_surface_too_narrow_rejected_not_certified():
    w=workspace(1,trimesh.creation.box(extents=[1800.,4.,100.]))
    with pytest.raises(ValueError,match='central support'):
        propose_mount(w.active,MountSpec(side='TOP'))


@pytest.mark.parametrize('stand,count',[('Dual post',2),('Frame',4)])
def test_distributed_pads_share_plane_and_all_are_proven(stand,count):
    w=workspace(1); configure(w); w.mount_models(w.selected_ids,MountSpec(stand=stand,angles=(30.,15.,20.)))
    m=w.active; f=m.fixture; pads=[p for p in f.parts if p.name=='pad']
    assert len(pads)==count
    n=m.transform[:3,:3]@f.normal
    for p in pads:
        assert np.dot(p.centre-p.rotation[:,2]*p.half[2]-[0.,0.,f.spec.height],n)==pytest.approx(0.,abs=1e-9)
    assert not validate_model(m)
    T=m.transform.copy(); T[:2,3]+=[1e7,-1e7]; w.set_transform(m.model_id,T)
    assert not validate_model(m)


def test_dual_post_can_span_disconnected_coplanar_ribs():
    parts=[]
    for x in (-400.,0.,400.):
        b=trimesh.creation.box(extents=[180.,120.,100.]); b.apply_translation([x,0.,0.]);parts.append(b)
    mesh=trimesh.util.concatenate(parts); w=workspace(1,mesh); configure(w)
    w.mount_models(w.selected_ids,MountSpec(stand='Dual post',base_width=1600.,base_depth=300.))
    m=w.active; f=m.fixture; pads=[p for p in f.parts if p.name=='pad']
    assert len(pads)==2 and len(f.face_ids)==6
    assert sorted(round(p.centre[0]) for p in pads)==[-400,400]
    assert not validate_model(m)


@pytest.mark.parametrize('index',[0,1])
def test_one_unproved_pad_cannot_be_masked_by_other_pad(index):
    w=workspace(1); configure(w); w.mount_models(w.selected_ids,MountSpec(stand='Dual post'))
    m=w.active; f=m.fixture; p=[p for p in f.parts if p.name=='pad'][index]
    moved=box_part('pad',p.centre+.1*p.rotation[:,2],2*p.half,p.rotation)
    m.fixture=replace(f,parts=tuple(moved if q is p else q for q in f.parts))
    findings=validate_model(m)
    assert any(x.status==Status.UNCERTAIN and 'footprint' in x.message for x in findings)


def test_distributed_pad_penetration_still_invalid():
    w=workspace(1); configure(w); w.mount_models(w.selected_ids,MountSpec(stand='Dual post'))
    m=w.active; f=m.fixture; p=next(p for p in f.parts if p.name=='pad')
    moved=box_part('pad',p.centre-1.*p.rotation[:,2],2*p.half,p.rotation)
    m.fixture=replace(f,parts=tuple(moved if q is p else q for q in f.parts))
    assert any(x.status==Status.INVALID for x in validate_model(m))


def test_stand_type_does_not_change_workpiece_orientation():
    w=workspace(1,trimesh.creation.box(extents=[200.,1800.,100.]))
    transforms=[propose_mount(w.active,MountSpec(stand=kind))[0] for kind in ('Pedestal','Dual post','Frame')]
    for T in transforms[1:]: np.testing.assert_allclose(T,transforms[0],atol=1e-10)
    _,f=propose_mount(w.active,MountSpec(stand='Dual post'))
    posts=[p.centre for p in f.parts if p.name=='post']
    assert abs(posts[0][1]-posts[1][1])>100. and abs(posts[0][0]-posts[1][0])<1e-8


def test_open_curved_shell_not_certified_by_provisional_pad():
    mesh=trimesh.creation.icosphere(subdivisions=3,radius=20.); mesh.update_faces(np.arange(len(mesh.faces))!=0); mesh.remove_unreferenced_vertices()
    w=workspace(1,mesh); configure(w); w.mount_models(w.selected_ids,MountSpec(side='RIGHT'))
    w.configure_layout(w.layout_config,True)
    assert validate_layout(w.ordered_models(),w.layout_config,True).status!=Status.VALID


def test_narrow_patch_dual_post_keeps_single_proven_shared_pad():
    w=workspace(1,trimesh.creation.box(extents=[100.,20.,100.])); configure(w)
    w.mount_models(w.selected_ids,MountSpec(side='TOP',stand='Dual post',base_width=1000.,base_depth=200.))
    f=w.active.fixture
    assert len([p for p in f.parts if p.name=='pad'])==1
    assert not validate_model(w.active)
