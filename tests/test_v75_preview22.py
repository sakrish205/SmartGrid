"""V7.5.0-preview.2.2 numerical, topology and acceptance contracts."""
from types import SimpleNamespace as NS

import numpy as np
import pytest
import trimesh

from app.path.surface_domains import (
    accepted_pairs,
    closed_outward_faces,
    connected_allowed,
    group_domains,
    ids_array,
    plan_named_domains,
    propagate_domains,
)
from app.path.surface_hybrid import (
    bounded_repair_positions,
    choose_lanes,
    compare_reports,
    hybrid_guard,
    meshflow_transverse_pitch,
    metric_arc,
    transverse_lanes,
    transverse_metric,
)


def test_compound_slope_transverse_metric():
    fu,fv=1.,np.sqrt(3.)
    m=np.array([[-fu,-fv,1.]])
    expected=np.sqrt(1.+fv*fv/(1.+fu*fu))
    np.testing.assert_allclose(transverse_metric(m,[0,1,0]),[expected])


def test_metric_winding_scale_and_cap():
    a=np.array([[0.,1.,0.],[1.,1.,0.],[0.,0.,0.]])
    np.testing.assert_allclose(transverse_metric(a,[0,2,0],2.),[2.,np.sqrt(2.),1.])
    np.testing.assert_allclose(transverse_metric(-3*a,[0,1,0],2.),transverse_metric(a,[0,1,0],2.))


def test_metric_range_max():
    e,a=metric_arc([0.,25.],[75.,100.],[1.5,2.],100.)
    np.testing.assert_allclose(e,[0.,25.,50.,75.,100.])
    # Inclusive bins at shared endpoints match the conservative range update.
    np.testing.assert_allclose(np.diff(a),[50.,50.,50.,50.])


def test_flat_transverse_family_unchanged():
    p=np.array([50.,150.,250.]);n=np.array([0.,0.,1.]);s=np.array([1.,0.,0.])
    np.testing.assert_array_equal(transverse_lanes(p,[0.],[300.],[n],n,s,100.,cap=4.,min_alignment=1e-8),p)


def test_compound_slope_lane_family():
    p=np.array([50.,150.,250.]);n=np.array([0.,0.,1.]);s=np.array([1.,0.,0.])
    m=np.array([[1.,1.,1.]])/np.sqrt(3.)
    q=transverse_lanes(p,[0.],[300.],m,n,s,100.,cap=4.,min_alignment=1e-8)
    g=float(transverse_metric(m,s)[0])
    assert len(q)==int(np.ceil(300.*g/100.))
    assert np.ptp(np.diff(q))<1e-8 and np.max(np.diff(q))*g<=100.+1e-8


def test_meshflow_transverse_uniform_pitch():
    m=np.array([[1.,1.,1.]])/np.sqrt(3.)
    n=np.array([0.,0.,1.]);s=np.array([1.,0.,0.])
    expected=100./np.sqrt(1.5)
    assert meshflow_transverse_pitch(m,n,s,100.)==pytest.approx(expected)
    assert meshflow_transverse_pitch(-m,n,s,100.)==pytest.approx(expected)


def test_repair_is_bounded_and_preserves_candidate_stations():
    ref=np.arange(25.,1000.,50.);proposal=np.arange(50.,1000.,100.)
    xyz=np.c_[ref,np.zeros((len(ref),2))]
    fixed=bounded_repair_positions(ref,proposal,[1.,0.,0.],xyz,100.,max_add=4)
    assert len(fixed)==len(proposal)+4 and np.isin(proposal,fixed).all()
    assert np.isin(np.setdiff1d(fixed,proposal),ref).all()


def test_coverage_gate_rejects_compensating_loss():
    a=dict(sample_hits=np.array([[True,False]]),percent=50.)
    b=dict(sample_hits=np.array([[False,True]]),percent=50.)
    c=dict(sample_hits=np.array([[True,True]]),percent=100.)
    assert not compare_reports(a,b) and compare_reports(a,c)


def test_closed_component_survives_open_fragment():
    box=trimesh.creation.box(extents=[100.,80.,60.])
    patch=trimesh.Trimesh(vertices=[[200.,0.,0.],[201.,0.,0.],[200.,1.,0.]],faces=[[0,1,2]],process=False)
    mesh=trimesh.util.concatenate([box,patch]);assert not mesh.is_watertight
    flag=closed_outward_faces(mesh)
    assert flag[:len(box.faces)].all() and not flag[-1]


def test_inward_closed_component_not_auto_expanded():
    box=trimesh.creation.box();box.invert()
    assert not closed_outward_faces(box).any()


def test_connected_return_does_not_cross_blocked_gap():
    edges=np.array([[0,1],[1,2],[2,3],[3,4],[4,5]])
    a=np.array([True,True,False,True,True,True])
    np.testing.assert_array_equal(connected_allowed(6,edges,a,[0]),[0,1])


def test_compatible_selected_masks_merge_before_generation():
    pairs=[('TOP',np.array([0,1])),('LEFT',np.array([2,3]))]
    edges=np.array([[0,1],[1,2],[2,3]])
    groups=group_domains(pairs,4,edges,lambda anchor,ids:anchor=='TOP')
    assert len(groups)==1 and groups[0].anchor=='TOP'
    assert groups[0].sources==('LEFT','TOP')
    np.testing.assert_array_equal(groups[0].ids,[0,1,2,3])


def test_incompatible_or_disconnected_masks_not_merged():
    pairs=[('TOP',[0,1]),('LEFT',[2,3])]
    assert len(group_domains(pairs,4,np.array([[0,1],[1,2],[2,3]]),lambda *a:False))==2
    assert len(group_domains(pairs,4,np.array([[0,1],[2,3]]),lambda *a:True))==2


def test_face_masks_empty_and_invalid():
    assert ids_array((),4).dtype.kind in 'iu'
    with pytest.raises(ValueError):ids_array([-1],4)
    with pytest.raises(ValueError):ids_array([4],4)


def test_domain_metadata_preserves_canonical_anchor():
    a=NS(_v7522_domains=[('LEFT',np.array([0,1]))]);b=NS()
    out=propagate_domains([a],b)
    assert out is b and accepted_pairs([out])[0][0]=='LEFT'
    np.testing.assert_array_equal(accepted_pairs([out])[0][1],[0,1])


@pytest.mark.parametrize('loss',[True,False])
def test_hybrid_public_guard_preserves_reference(monkeypatch,loss):
    from app.path import adaptive_refinement as a
    from app.path import face_grid_coverage as c
    monkeypatch.setattr(a,'visible_coverage_faces',lambda mesh,pairs,up:np.array([0]))
    monkeypatch.setattr(a,'exterior_normals',lambda mesh:np.array([[0.,0.,1.]]))
    # Real lane-family math, controlled independent coverage witness outcomes.
    n=np.array([0.,0.,1.]);s=np.array([1.,0.,0.]);m=np.array([[np.sqrt(3)/2,0.,.5+1e-5]])
    base=np.array([50.,150.,250.]);calls=[]
    from app.path.surface_spacing import supplement_lanes
    reference=supplement_lanes(base,[0.],[300.],m,n,s,100.,cap=2.,min_alignment=.1)
    @hybrid_guard('Adaptive')
    def generate(region,face_indices,mesh,up_axis,spray_width_mm,standoff_mm=100.):
        p=choose_lanes(base,[0.],[300.],m,n,s,spray_width_mm,cap=2.,min_alignment=.1)
        calls.append(p)
        return NS(positions=p),None
    def fake_coverage(mesh,ids,routes,width,h,**kw):
        same=np.array_equal(routes[0].positions,reference)
        v=np.array([[same or not loss]*7],dtype=bool)
        return dict(sample_hits=v,percent=100.*float(v.mean()))
    monkeypatch.setattr(c,'estimate_coverage',fake_coverage)
    mesh=NS(faces=np.array([[0,1,2]]),area_faces=np.array([1.]),triangles=np.array([[[0.,0.,0.],[1.,0.,0.],[0.,1.,0.]]]))
    r,_=generate('LEFT',[0],mesh,2,100.)
    assert len(calls)>=2
    if loss:np.testing.assert_array_equal(r.positions,reference)
    else:assert r._v7522_hybrid['decision']=='candidate'


def test_named_plan_preserves_mounting_exclusion(monkeypatch):
    from app.path import adaptive_refinement as a
    from app.path import face_grid_generator as f
    mesh=trimesh.creation.box()
    monkeypatch.setattr(a,'exterior_normals',lambda mesh:mesh.face_normals)
    monkeypatch.setattr(a,'exterior_side_candidates',lambda mesh,name,ids,up:np.asarray(ids,dtype=int))
    monkeypatch.setattr(a,'adaptive_surface_basis',lambda *args:(np.array([0.,0.,1.]),np.array([1.,0.,0.]),np.array([0.,1.,0.])))
    monkeypatch.setattr(f,'_resolve_face_map',lambda up:{'TOP':(2,1)})
    result=plan_named_domains(mesh,[('TOP',[0,1,2])],2,[1],allow_returns=False)
    np.testing.assert_array_equal(result[0].ids,[0,2])


def test_frozen_frame_matches_exact_domain_and_resets():
    from app.path.surface_domains import frame_scope, planning_frame
    mesh=object();ids=np.array([0,2,5]);frame=(np.eye(3)[2],np.eye(3)[0],np.eye(3)[1])
    assert planning_frame(mesh,'LEFT',ids) is None
    with frame_scope(mesh,[('LEFT',ids,frame)]):
        n,d,s=planning_frame(mesh,'LEFT',ids)
        np.testing.assert_array_equal(n,frame[0]);n[:]=0
        np.testing.assert_array_equal(planning_frame(mesh,'LEFT',ids)[0],frame[0])
        assert planning_frame(mesh,'LEFT',[0,2]) is None
        assert planning_frame(object(),'LEFT',ids) is None
    assert planning_frame(mesh,'LEFT',ids) is None


def test_expanded_domain_keeps_original_station_coordinates():
    from app.path.surface_hybrid import lane_policy
    p=np.array([50.,150.,250.]);n=np.array([0.,0.,1.]);s=np.array([1.,0.,0.]);fixed=np.array([70.,140.,210.])
    with lane_policy('Adaptive','candidate',mandatory={'LEFT':fixed}):
        out=choose_lanes(p,[0.],[300.],[n],n,s,100.,cap=2.,min_alignment=.5,region='LEFT')
    np.testing.assert_array_equal(out,fixed)


def test_target_pitch_proxy_flat_and_gun_off():
    from app.path.surface_hybrid import measure_target_pitch
    p=lambda y,gun: NS(points=np.array([[0.,y,100.],[400.,y,100.]]),normals=np.array([[0.,0.,1.],[0.,0.,1.]]),
                      slice_position=y,process_state=NS(gun_on=gun))
    route=NS(spray_normal=np.array([0.,0.,1.]),passes=[p(0.,True),p(50.,False),p(100.,True)])
    r=measure_target_pitch(route,100.,100.,[0.,1.,0.])
    assert r['samples']>0 and r['mean_mm']==pytest.approx(100.) and r['p95_absolute_error_mm']==pytest.approx(0.)


@pytest.mark.parametrize('mode',['Adaptive','Conform'])
def test_real_generator_preserves_compound_slope_reference(mode):
    from app.path.adaptive_refinement import (
        classify_adaptive_regions,
        exterior_normals,
        generate_improved_adaptive_route,
        visible_coverage_faces,
    )
    from app.path.conform_refinement import generate_improved_conform_route
    from app.path.face_grid_coverage import estimate_coverage
    from app.path.surface_hybrid import lane_policy
    mesh=trimesh.creation.box(extents=[300.,260.,50.])
    mesh.apply_transform(trimesh.transformations.euler_matrix(.30,.25,0.))
    ids=classify_adaptive_regions(mesh,2)['TOP'];pitch=80.;h=30.
    def generate():
        if mode=='Adaptive':return generate_improved_adaptive_route('TOP',ids,mesh,2,pitch,standoff_mm=h)[0]
        return generate_improved_conform_route('TOP',ids,mesh,2,pitch,standoff_mm=h)
    with lane_policy(mode,'reference'):reference=generate()
    candidate=generate();eligible=visible_coverage_faces(mesh,[('TOP',ids)],2)
    field=exterior_normals(mesh)
    assert len(eligible) and reference.passes and candidate.passes
    before=estimate_coverage(mesh,eligible,[reference],pitch,h,normal_field=field,return_sample_hits=True)
    after=estimate_coverage(mesh,eligible,[candidate],pitch,h,normal_field=field,return_sample_hits=True)
    assert compare_reports(before,after)
