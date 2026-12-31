"""Bounded additive station recovery; existing raster and motion gates remain authoritative."""
from copy import copy

import numpy as np


def recovery_positions(base, low, high, normals, axis, cross, pitch, missed, weights):
    from app.path.surface_hybrid import transverse_lanes
    base=np.unique(np.asarray(base,float))
    if not len(base):return base
    metric=transverse_lanes(base,low,high,normals,axis,cross,pitch,cap=2.,min_alignment=.5)
    edges=np.r_[float(np.min(low)),base,float(np.max(high))]
    mid=(edges[:-1]+edges[1:])/2
    options=np.unique(np.r_[metric,mid])
    options=options[np.min(abs(options[:,None]-base),axis=1)>=pitch*.20]
    if not len(options) or not len(missed):return base
    score=np.zeros(len(options))
    for i,v in enumerate(options):
        score[i]=np.sum(weights[abs(missed-v)<=pitch*.35])
    order=np.argsort(-score,kind='stable'); added=[]
    for i in order:
        if score[i]<=0:break
        v=options[i]
        if all(abs(v-u)>=pitch*.20 for u in added):added.append(v)
        if len(added)>=min(8,max(1,len(base)//2)):break
    return np.sort(np.r_[base,added])

def improve_whole_lanes(base,data,region,strategy,explicit,spacing,direction,h,geom,generate):
    from app.path.face_grid_coverage import estimate_coverage
    from app.path.r5_conform_planner import NewMotionGuard
    from app.path.surface_hybrid import compare_reports
    from app.robot.robot_profile import get_active_profile

    from .lane_planner import resolve_lane_pitch
    mesh=data.trimesh_mesh
    if spacing!=0 or direction is not None or not getattr(region,'_meshflow_named_region',False) or len(mesh.faces)>500000:return base
    ids=np.asarray(base._meshflow_selected_faces,int)
    if len(ids)<1000 or not 2<=len(base.passes)<=128:return base
    pitch=resolve_lane_pitch(explicit,strategy)
    try:
        geom.checkpoint()
        before=estimate_coverage(mesh,ids,[base],pitch,h,unsigned_facing=True,return_sample_hits=True)
        if before['percent']>=98:return base
        ids=ids[mesh.area_faces[ids]>1e-12]
        d=np.asarray(region.primary_direction);s=np.asarray(region.spacing_direction);n=np.asarray(base.spray_normal)
        p0=mesh.triangles_center[base._meshflow_selected_faces].mean(axis=0)
        coords=(mesh.triangles[ids]-p0)@s
        missed=1-before['sample_hits'].mean(axis=1)
        old=np.asarray(getattr(base,'_meshflow_lane_positions',np.unique([p.slice_position for p in base.passes])))
        positions=recovery_positions(old,coords.min(axis=1),coords.max(axis=1),mesh.face_normals[ids],n,s,pitch,coords.mean(axis=1),mesh.area_faces[ids]*missed)
        if len(positions)==len(old):return base
        trial_region=copy(region)
        trial=generate(data,trial_region,strategy,explicit,spacing,direction,h,geom,_frame=(d,s,n),_extra_positions=positions)
        after=estimate_coverage(mesh,ids,[trial],pitch,h,unsigned_facing=True,return_sample_hits=True)
        if not compare_reports(before,after) or after['percent']<=before['percent']+.05:return base
        profile=data._factory_profile if hasattr(data,'_factory_profile') else get_active_profile()
        if not NewMotionGuard(base,mesh,profile.nozzle_radius_mm if profile else 0.,geometry=geom).accepts(trial):return base
        trial._r5_reference=getattr(base,'_r5_reference',base)
        trial._v753_coverage_candidate=True
        trial._meshflow_diagnostics.update(v753_added_lanes=len(positions)-len(old),v753_coverage_gain=after['percent']-before['percent'])
        return trial
    except (ValueError,TimeoutError):
        geom.checkpoint()
        return base


def improve_coverage(base,data,region,strategy,explicit,spacing,direction,h,geom,generate):
    from .local_recovery import recover_local
    return recover_local(base,data,region,strategy,explicit,h,geom)
