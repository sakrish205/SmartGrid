"""Mesh Flow: selected-side lane-first linear planner.
The host PaintPass, Connection, PaintRoute and entry signature are unchanged.
All geometry operates in the host's already-normalized millimetre coordinates.
"""
from __future__ import annotations

import logging
from time import perf_counter

import numpy as np

from app.mesh.preprocessor import MeshData
from app.meshflow.open_decisions import LanePitchStrategy
from app.path import local_normals as _local_normals
from app.path.path_model import MeshFlowRegion, PaintPass, PaintRoute, ProcessState

from . import direction_estimator, lane_planner, surface_intersector, transition_planner
from .curve_conditioner import fit_external_linear_path
from .diagnostics import GenerationDiagnostics, estimate_sampled_reach
from .geometry import Geometry, unit
from .sequence_optimizer import order_lane_groups

log=logging.getLogger(__name__)

def _arc_length(pts):return float(np.linalg.norm(np.diff(pts,axis=0),axis=1).sum())


def _candidate_frames(region,mesh,user_direction):
    d,s=direction_estimator.local_scan_frame(region,mesh,user_direction); n=unit(np.cross(d,s))
    yield d,s,n
    if user_direction is None:
        yield s,-d,n
    # Do not automatically flip or tilt the spray-side normal to produce a
    # superficially successful path on the wrong side. Host selection is authoritative.


def _select_pattern(region,mesh,geom,user_direction,pitch):
    best=None
    for d,s,n in _candidate_frames(region,mesh,user_direction):
        region.primary_direction=d;region.spacing_direction=s
        planes=lane_planner.generate_lane_planes(region,mesh,pitch)
        slicer=surface_intersector.LaneSlicer(mesh,region,s,d,n,geom)
        # A cheap pilot of <=5 lanes estimates useful stroke length, missing
        # lanes and fragmentation. Explicit H/V remains a hard constraint.
        if user_direction is not None:
            return d,s,n,planes,slicer
        sample=np.unique(np.linspace(0,len(planes)-1,min(5,len(planes)),dtype=int))
        count=0;length=0.;nonempty=0
        for i in sample:
            _,o,_=planes[i];chains=slicer.remember_pilot(float(o@s))
            nonempty+=bool(chains);count+=len(chains)
            length+=sum(float((c[-1]-c[0])@d) for c in chains)
        # Prefer more covered projected area, then fewer fragmentation events,
        # then longer useful strokes. Pilot is a heuristic, not coverage proof.
        area_proxy=length*len(planes)/max(1,len(sample))*pitch
        score=(nonempty/max(1,len(sample)),area_proxy/(1+.10*max(0,count-nonempty)),length/max(1,count))
        if best is None or score>best[0]:best=(score,d,s,n,planes,slicer)
    _,d,s,n,planes,slicer=best
    slicer.numeric_seams_merged=0
    return d,s,n,planes,slicer


def generate_mesh_flow_route(mesh_data: MeshData,region: MeshFlowRegion,
                             lane_pitch_strategy: LanePitchStrategy,
                             explicit_pitch_mm: float | None,
                             waypoint_spacing_mm: float=0.0,
                             user_direction: np.ndarray | None=None,
                             standoff_mm: float=0.0)->PaintRoute:
    return _generate(mesh_data,region,lane_pitch_strategy,explicit_pitch_mm,waypoint_spacing_mm,user_direction,standoff_mm)


def _generate_raster(mesh_data,region,lane_pitch_strategy,explicit_pitch_mm,waypoint_spacing_mm=0.,user_direction=None,standoff_mm=0.,geometry=None):
    # Reuse the original mesh index across a bounded second direction attempt.
    geom=geometry if geometry is not None else Geometry(mesh_data.trimesh_mesh)
    try:
        return _generate_once(mesh_data,region,lane_pitch_strategy,explicit_pitch_mm,waypoint_spacing_mm,user_direction,standoff_mm,geom)
    except ValueError as first:
        if user_direction is not None or not any(x in str(first) for x in ('connector','no exterior painting passes','painting intersection')):
            raise
        geom.checkpoint(f"{region.region_id}: alternate direction after {first}")
        d,s=direction_estimator.local_scan_frame(region,mesh_data.trimesh_mesh,None)
        # Try the alternate to the frame actually selected by the failed run.
        alternate=s if region.primary_direction is None or abs(np.dot(region.primary_direction,d))>.9 else d
        try:
            return _generate_once(mesh_data,region,lane_pitch_strategy,explicit_pitch_mm,waypoint_spacing_mm,alternate,standoff_mm,geom)
        except ValueError as second:
            raise ValueError(f'Mesh Flow: both raster attempts failed: {first}; alternate: {second}') from second


def _generate_reference(mesh_data,region,lane_pitch_strategy,explicit_pitch_mm,waypoint_spacing_mm=0.,user_direction=None,standoff_mm=0.,geometry=None):
    """V6 first; one bounded alternative on the same frame if geometry needs it."""
    from copy import copy

    from app.path.face_grid_coverage import estimate_coverage
    from app.path.r5_conform_planner import NewMotionGuard
    from app.path.r5_coverage import keeps_gui_samples
    from app.path.r5_pattern import better_route
    from app.robot.robot_profile import get_active_profile
    mesh=mesh_data.trimesh_mesh
    geom=geometry if geometry is not None else Geometry(mesh)
    base=_generate_raster(mesh_data,region,lane_pitch_strategy,explicit_pitch_mm,waypoint_spacing_mm,user_direction,standoff_mm,geom)
    diag=base._meshflow_diagnostics
    def finish(route):
        for item in (base,route):
            if hasattr(item,'_meshflow_source_profiles'):del item._meshflow_source_profiles
        return route
    if waypoint_spacing_mm!=0 or not 2<=len(base.passes)<=128 or not getattr(region,'_meshflow_named_region',False):return finish(base)
    d=np.asarray(region.primary_direction).copy();s=np.asarray(region.spacing_direction).copy();n=np.asarray(base.spray_normal).copy()
    short=sum(abs(float((p.points[-1]-p.points[0])@d))<base.spacing_mm*.5 for p in base.passes)
    if short<2 or len(base.passes)-diag['visible_lanes']<2:return finish(base)
    from .r5_support import improve_regional_support
    profile=mesh_data._factory_profile if hasattr(mesh_data,"_factory_profile") else get_active_profile();clearance=profile.nozzle_radius_mm if profile else 0.
    # Fit accepted strokes on their original exact visible profiles. Keep the
    # baseline lane order and connector endpoints. Only if that yields no
    # usable result consider a single uniform shifted raster family.
    try:
        improved=improve_regional_support(base,mesh,geom,d,s,n,standoff_mm,
            lane_planner.resolve_lane_pitch(explicit_pitch_mm,lane_pitch_strategy),clearance)
    except ValueError:
        improved=base
    if improved is not base:
        improved._r5_reference=base
        return finish(improved)
    trial_region=copy(region)
    try:
        trial=_generate_once(mesh_data,trial_region,lane_pitch_strategy,explicit_pitch_mm,waypoint_spacing_mm,user_direction,standoff_mm,geom,_frame=(d,s,n),_adapt=True)
        td=trial._meshflow_diagnostics
        if not (td['r5_shifted_family'] or td['r5_support_fits']):return finish(base)
        if td['rejected_intervals']>diag['rejected_intervals'] or not better_route(base,trial,d):return finish(base)
        # Do not alter regional entry/exit on a support-only candidate;
        # moved families may alter them, so global assembly has its own gate.
        profile=mesh_data._factory_profile if hasattr(mesh_data,"_factory_profile") else get_active_profile();clearance=profile.nozzle_radius_mm if profile else 0.
        if not NewMotionGuard(base,mesh,clearance,geometry=geom).accepts(trial):return finish(base)
        pitch=lane_planner.resolve_lane_pitch(explicit_pitch_mm,lane_pitch_strategy)
        ids=base._meshflow_selected_faces
        before=estimate_coverage(mesh,ids,[base],pitch,standoff_mm,unsigned_facing=True,return_sample_hits=True)
        after=estimate_coverage(mesh,ids,[trial],pitch,standoff_mm,unsigned_facing=True,return_sample_hits=True)
        if not keeps_gui_samples(before,after):return finish(base)
        trial._meshflow_diagnostics.update(r5_verified=True,r5_coverage_delta_pp=after['percent']-before['percent'])
        trial._r5_reference=base
        region.primary_direction=trial_region.primary_direction;region.spacing_direction=trial_region.spacing_direction;region.lane_pitch_mm=trial_region.lane_pitch_mm
        return finish(trial)
    except (ValueError,TimeoutError):
        # A timed-out optional candidate cannot bypass the existing global
        # deadline; its complete V6 reference is still subject to all gates.
        geom.checkpoint()
        return finish(base)


def _generate(mesh_data,region,lane_pitch_strategy,explicit_pitch_mm,waypoint_spacing_mm=0.,user_direction=None,standoff_mm=0.,geometry=None):
    from .coverage_recovery import improve_coverage
    geom=geometry if geometry is not None else Geometry(mesh_data.trimesh_mesh)
    base=_generate_reference(mesh_data,region,lane_pitch_strategy,explicit_pitch_mm,waypoint_spacing_mm,user_direction,standoff_mm,geom)
    return improve_coverage(base,mesh_data,region,lane_pitch_strategy,explicit_pitch_mm,waypoint_spacing_mm,user_direction,standoff_mm,geom,_generate_once)


def _generate_once(mesh_data,region,lane_pitch_strategy,explicit_pitch_mm,waypoint_spacing_mm=0.,user_direction=None,standoff_mm=0.,geometry=None, *, _frame=None, _adapt=False, _extra_positions=None):
    start=perf_counter();mesh=mesh_data.trimesh_mesh
    if not np.isfinite(standoff_mm) or standoff_mm<=0:
        raise ValueError('Mesh Flow requires positive configured spray standoff (mm)')
    if not np.isfinite(waypoint_spacing_mm) or waypoint_spacing_mm<0:raise ValueError('Mesh Flow: invalid waypoint spacing')
    ids=np.asarray(region.face_indices,dtype=int)
    if ids.ndim!=1 or not len(ids) or ids.min()<0 or ids.max()>=len(mesh.faces):raise ValueError(f'Mesh Flow: {region.region_id}: empty or invalid selected-face mask')
    ids=np.unique(ids)
    # If a caller constructs a named region directly, preserve its exact face
    # mask, but honor SmartGrid's actual selected axis (when provided).
    if getattr(region,'_meshflow_side_normal',None) is None and hasattr(mesh_data,'up_axis'):
        from .region_manager import side_vectors
        side=side_vectors(mesh_data.up_axis).get(str(region.region_id).upper())
        if side is not None:region._meshflow_side_normal=np.asarray(side,float)
    pitch=lane_planner.resolve_lane_pitch(explicit_pitch_mm,lane_pitch_strategy)
    diag=GenerationDiagnostics(str(region.region_id),len(mesh.faces),len(ids),pitch,float(standoff_mm))
    geom=geometry if geometry is not None else Geometry(mesh);diag.timings['index']=perf_counter()-start
    t=perf_counter()
    geom.checkpoint(f"{region.region_id}: selecting raster direction")
    if _frame is None:
        d,s,n,planes,slicer=_select_pattern(region,mesh,geom,user_direction,pitch)
    else:
        d,s,n=_frame;region.primary_direction=d;region.spacing_direction=s
        planes=lane_planner.generate_lane_planes(region,mesh,pitch)
        slicer=surface_intersector.LaneSlicer(mesh,region,s,d,n,geom)
    shifted=False
    if _adapt and user_direction is None:
        from app.path.r5_pattern import choose_positions
        original=np.array([float(o@s) for _,o,_ in planes])
        changed=choose_positions(mesh,ids,d,s,original,pitch,uniform=True)
        if np.any(np.abs(changed-original)>1e-8):
            planes=[(v,o+(b-a)*s,pos+(b-a)) for (v,o,pos),a,b in zip(planes,original,changed)]
            shifted=True
    # Optional R5 candidate only: maintain a uniform projected plane family.
    # Existing regional/global motion and coverage acceptance gates remain.
    if _adapt and user_direction is None and len(planes)>1:
        from app.path.surface_hybrid import meshflow_transverse_pitch
        candidate_pitch=meshflow_transverse_pitch(mesh.face_normals[ids],n,s,pitch)
        if candidate_pitch < pitch-1e-8:
            trial_planes=lane_planner.generate_lane_planes(region,mesh,candidate_pitch)
            if len(planes)<len(trial_planes)<=min(2*len(planes),128):
                planes=trial_planes
                shifted=True
    if _extra_positions is not None:
        p0=mesh.triangles_center[ids].mean(axis=0)
        planes=[(s.copy(),p0+float(v)*s,float(v)) for v in _extra_positions]
    selected_fits=0; source_profiles={}
    region.primary_direction=d;region.spacing_direction=s
    actual_pitch=float(np.median(np.diff([v for _,_,v in planes]))) if len(planes)>1 else pitch
    region.lane_pitch_mm=actual_pitch
    diag.selection_policy='named_directional' if getattr(region,'_meshflow_named_region',False) else 'explicit_face_mask'
    diag.actual_pitch=actual_pitch;diag.normal=n.tolist();diag.direction=d.tolist();diag.candidate_lanes=len(planes)
    diag.timings['frame_and_pattern']=perf_counter()-t
    # Preview-only geometric envelope tolerance. Not a calibrated paint recipe.
    fit_tol=min(5.,standoff_mm*.10)
    clearance=max(geom.eps*10,min(.5,standoff_mm*.05))
    diag.fit_tolerance=fit_tol;diag.clearance=clearance
    passes=[];lane_groups=[]; t=perf_counter();fit_time=0.
    geom.checkpoint(f"{region.region_id}: slicing and fitting {len(planes)} lanes")
    from app.factory.c24_support import report
    for lane_index,(_,origin,position) in enumerate(planes):
        report("Mesh Flow lanes",lane_index,len(planes))
        geom.checkpoint()
        chains=slicer.chains(float(origin@s))
        if not chains:diag.empty_lanes+=1;continue
        diag.visible_lanes+=1;diag.visible_intervals+=len(chains)
        group=[]
        for sub_index,chain in enumerate(chains):
            # Surface triangles may straddle the selected half-space. The
            # exact profile is clipped to that side before motion fitting.
            floor=getattr(region,'_meshflow_side_floor',None)
            if floor is not None:
                from .surface_intersector import clip_chains_to_side
                pieces=clip_chains_to_side(chain,n,floor,geom.eps)
            else:pieces=[chain]
            for piece in pieces:
                group.append((sub_index,piece))
        fitted_group=[]
        for sub_index,chain in group:
            ti=perf_counter()
            try:
                pts=fit_external_linear_path(chain,n,standoff_mm,fit_tol,geom)
                if _adapt and len(pts)>2:
                    from .r5_support import fit_directional_support
                    candidate=fit_directional_support(chain,n,standoff_mm,fit_tol,geom,pts)
                    if candidate is not pts:selected_fits+=1;pts=candidate
            except ValueError as e:
                # Report failed intervals; do not silently publish partial routes
                # as complete. Keep valid intervals for diagnostic viewer usage.
                diag.rejected_intervals+=1
                if len(diag.rejection_examples)<8:diag.rejection_examples.append(f'lane {position:.3f}, interval {sub_index}: {e}')
                continue
            finally:fit_time+=perf_counter()-ti
            source_profiles[(float(position),len(fitted_group))]=chain
            fitted_group.append((len(fitted_group),pts))
        if fitted_group:lane_groups.append((position,fitted_group))
    diag.timings['slice_and_fit']=perf_counter()-t;diag.timings['fit_subset']=fit_time
    diag.numeric_seams_merged=slicer.numeric_seams_merged
    if not lane_groups:
        raise ValueError(f'Mesh Flow: {region.region_id}: no exterior painting passes; selected={len(ids)}, lanes={len(planes)}, visible={diag.visible_lanes}, rejected={diag.rejected_intervals}, scan_normal={np.round(n,4).tolist()}. Check selected face mask and standoff. {diag.rejection_examples[:2]}')
    # Compare the ordinary serpentine against island-aware sequencing and
    # use the shorter endpoint-travel estimate. Preserve all accepted strokes.
    def serpentine(initial):
        out=[]
        for k,(position,group) in enumerate(lane_groups):
            fwd=(k%2==0)==initial
            for sub,points in (group if fwd else list(reversed(group))):
                out.append((position,sub,fwd,points if fwd else points[::-1].copy()))
        return out
    def travel(order):
        return sum(float(np.linalg.norm(a[3][-1]-b[3][0])) for a,b in zip(order[:-1],order[1:]))
    geom.checkpoint(f"{region.region_id}: ordering {sum(len(group) for _,group in lane_groups)} strokes")
    simple=serpentine(True)
    if user_direction is None:simple=min((simple,serpentine(False)),key=travel)
    # Bound combinatorial island ordering on extremely fragmented inputs.
    improved=order_lane_groups(lane_groups,d,actual_pitch,prefer_forward=user_direction is not None) if len(simple)<=2000 else simple
    ordered=improved if travel(improved)+geom.eps<travel(simple) else simple
    diag.sequence_policy='island_raster' if ordered is improved and improved is not simple else 'serpentine'
    diag.direct_air_distance_baseline=travel(simple)
    diag.direct_air_distance_selected=travel(ordered)
    # Try a bounded set of raster-consistent traversal orders when a connector
    # fails. All accepted strokes are preserved; no unsafe fallback.
    from .overlap_resolver import find_conflict, unique_strokes
    alternatives=[ordered, simple]
    if user_direction is None:
        alternatives.extend([serpentine(True),serpentine(False)])
    t=perf_counter();errors=[];seen_orders=set()
    for trial in alternatives:
        key=tuple((float(pos),int(sub),bool(fwd)) for pos,sub,fwd,_ in trial)
        if key in seen_orders:continue
        seen_orders.add(key)
        trial,removed=unique_strokes(trial,geom.eps)
        passes=[]
        for position,sub,fwd,pts in trial:
            normals=np.repeat(n[None,:],len(pts),axis=0)
            frame_points=pts[0]+np.arange(len(pts))[:,None]*d
            tangent=_local_normals.build_tcp_frames(frame_points,normals)
            passes.append(PaintPass(id=len(passes),region_id=region.region_id,direction='mesh_flow',points=pts,
                is_forward=fwd,sub_index=sub,slice_position=position,normals=normals,tangent=tangent,
                process_state=ProcessState(gun_on=True)))
        # All traversal alternatives contain the same geometric strokes.
        # Check each trial, since quantized duplicate suppression can retain
        # different representatives depending on traversal order.
        geom.checkpoint(f"{region.region_id}: raster attempt {len(seen_orders)}; intersection check ({len(passes)} passes)")
        conflict=find_conflict(passes, checkpoint=geom.checkpoint)
        if conflict is not None:raise ValueError(f'Mesh Flow: painting intersection between passes {conflict}')
        geom.checkpoint(f"{region.region_id}: raster attempt {len(seen_orders)}; connectors")
        try:
            connections=transition_planner.plan_transitions(passes,mesh,region,spray_width_mm=pitch,
                waypoint_spacing_mm=0.0,geometry=geom,clearance=clearance)
        except ValueError as exc:
            print(f"Mesh Flow: {region.region_id}: connector attempt failed: {exc}",flush=True)
            errors.append(str(exc));continue
        diag.direct_air_distance_selected=travel(trial)
        if len(seen_orders)>1:diag.sequence_policy='connector_recovery_raster'
        break
    else:
        raise ValueError(f'Mesh Flow: no certified connector sequence in {len(seen_orders)} raster orders: {errors[:3]}')
    diag.timings['connectors']=perf_counter()-t
    # Final independent pass over ordered motion, using the ORIGINAL mesh and
    # directional exterior constraint. Never return a known-unsafe segment.
    t=perf_counter()
    geom.checkpoint(f"{region.region_id}: final regional clearance validation")
    for p in [*passes,*connections]:
        floor=getattr(region,'_meshflow_side_floor',None)
        if floor is not None and np.min(p.points@n)<floor-geom.eps:
            raise ValueError(f'Mesh Flow: segment record {p.id} leaves selected-side half-space')
        if not all(geom.exterior_segment(a,b,n,clearance) for a,b in zip(p.points[:-1],p.points[1:])):
            raise ValueError(f'Mesh Flow: final exterior/clearance validation failed for segment record {p.id}')
    for c in connections:
        if not np.allclose(c.points[0],passes[c.from_pass_id].points[-1],rtol=0,atol=geom.eps) or not np.allclose(c.points[-1],passes[c.to_pass_id].points[0],rtol=0,atol=geom.eps):
            raise ValueError('Mesh Flow: connector execution order mismatch')
    diag.timings['final_geometry']=perf_counter()-t
    paint_len=sum(_arc_length(p.points) for p in passes);air_len=sum(_arc_length(c.points) for c in connections)
    diag.paint_passes=len(passes);diag.paint_waypoints=sum(len(p.points) for p in passes)
    diag.connectors=len(connections);diag.connector_waypoints=sum(len(c.points) for c in connections)
    diag.paint_distance=paint_len;diag.air_distance=air_len
    t=perf_counter()
    geom.checkpoint(f"{region.region_id}: sampled coverage estimate")
    diag.sampled_reach=estimate_sampled_reach(mesh,ids,passes,n,d,s,actual_pitch,geom)
    diag.timings['reach_estimate']=perf_counter()-t
    diag.timings['total']=perf_counter()-start
    route=PaintRoute(region_id=region.region_id,passes=passes,connections=connections,unit='mm',
        spacing_mm=actual_pitch,total_passes=len(passes),total_length_mm=paint_len+air_len,spray_normal=n)
    route._meshflow_frame=tuple(np.array(v, dtype=float, copy=True) for v in (d,s,n))
    for v in route._meshflow_frame: v.setflags(write=False)
    route._meshflow_lane_positions=np.asarray([v for _,_,v in planes],float)
    route._meshflow_source_profiles=source_profiles
    route._meshflow_selected_faces=ids.copy()
    route._meshflow_nominal_standoff=float(standoff_mm)
    route._meshflow_diagnostics=diag.as_dict()
    route._meshflow_diagnostics.update(r5_shifted_family=bool(shifted),r5_support_fits=int(selected_fits),duplicate_strokes_removed=removed,
        exclusive_region_ownership=bool(getattr(region,'_meshflow_exclusive_ownership',False)))
    route._meshflow_global_start=passes[0].points[0].copy()
    route._meshflow_global_end=passes[-1].points[-1].copy()
    route._meshflow_v3_directional_only=not geom._watertight
    route._meshflow_side_floor=getattr(region,'_meshflow_side_floor',None)
    log.warning('Mesh Flow preview diagnostics: %s',route._meshflow_diagnostics)
    return route
