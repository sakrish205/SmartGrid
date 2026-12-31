"""Additive local recovery. Legacy witnesses remain the acceptance contract."""
from copy import copy
from dataclasses import replace

import numpy as np

BARY=np.array([[1/3,1/3,1/3],[.8,.1,.1],[.1,.8,.1],[.1,.1,.8],[.45,.45,.1],[.45,.1,.45],[.1,.45,.45]])

def clip_interval(chain,d,lo,hi,eps):
    x=chain@d
    if np.any(np.diff(x)<=eps):return None
    lo=max(lo,x[0]);hi=min(hi,x[-1])
    if hi-lo<=eps:return None
    middle=chain[(x>lo+eps)&(x<hi-eps)]
    ends=np.array([[np.interp(t,x,chain[:,j]) for j in range(3)] for t in (lo,hi)])
    return np.vstack((ends[:1],middle,ends[1:]))

def clip_pieces(chain,d,lo,hi,eps):
    """Split at reversals; preserve disconnected intervals and fitting order."""
    chain=np.asarray(chain,float)
    if len(chain)<2:return []
    x=chain@d
    cuts=np.flatnonzero(np.diff(x)<=eps)+1
    result=[]
    # Include the reversing segment separately, in increasing scan order.
    start=0
    for end in [*cuts,len(chain)]:
        part=chain[start:end]
        if len(part)>1:
            clipped=clip_interval(part,d,lo,hi,eps)
            if clipped is not None:result.append(clipped)
        if end<len(chain) and x[end-1]-x[end]>eps:
            clipped=clip_interval(chain[end-1:end+1][::-1],d,lo,hi,eps)
            if clipped is not None:result.append(clipped)
        start=end
    return result

def patch_windows(points,weights,d,s,pitch,limit=12):
    # Spatial bins preserve both coordinates; do not bridge remote intervals.
    uv=np.column_stack((points@d,points@s))
    if not len(uv):return []
    bins=np.floor(uv/(pitch*.5)).astype(np.int64)
    _,inv=np.unique(bins,axis=0,return_inverse=True)
    mass=np.bincount(inv,weights=weights)
    result=[]
    for k in np.argsort(-mass,kind='stable')[:limit]:
        mask=inv==k; v=uv[mask]; w=weights[mask]
        result.append((float(np.average(v[:,1],weights=w)),float(v[:,0].min()-pitch*.25),float(v[:,0].max()+pitch*.25)))
    return result

def insertion_slots(passes, candidate, limit=4):
    """Rank interior insertions by endpoint lower bound; preserve regional ends."""
    a,b=candidate.points[0],candidate.points[-1]
    costs=[]
    for i,(prev,nxt) in enumerate(zip(passes[:-1],passes[1:]),1):
        x,y=prev.points[-1],nxt.points[0]
        cost=np.linalg.norm(x-a)+np.linalg.norm(b-y)-np.linalg.norm(x-y)
        costs.append((float(cost),i))
    return [i for _,i in sorted(costs)[:limit]]


def insertion_connections(previous, ordered, slot, mesh, region, pitch, geom, clearance):
    """Reuse unchanged adjacent transitions; recompute only the two new edges.

    The original transition planner depends only on adjacent strokes and the
    immutable geometry/frame/clearance. Missing coincident transitions stay absent.
    """
    from .transition_planner import plan_transitions
    old = {(c.from_pass_id, c.to_pass_id): c for c in previous.connections}
    old_passes = previous.passes
    fresh = plan_transitions(ordered[slot-1:slot+2], mesh, region,
                             spray_width_mm=pitch, waypoint_spacing_mm=0.,
                             geometry=geom, clearance=clearance)
    new = {(c.from_pass_id,c.to_pass_id):c for c in fresh}
    result = []
    for i in range(len(ordered)-1):
        if i in (slot-1,slot):
            c = new.get((i,i+1))
        else:
            j = i if i < slot-1 else i-1
            c = old.get((old_passes[j].id,old_passes[j+1].id))
        if c is not None:
            result.append(replace(c,id=len(result),from_pass_id=i,to_pass_id=i+1))
    return result


def recover_local(base,data,region,strategy,explicit,h,geom):
    from app.path.face_grid_coverage import estimate_coverage
    from app.path.path_model import ProcessState
    from app.path.r5_conform_planner import NewMotionGuard
    from app.robot.robot_profile import get_active_profile

    from .core_generator import _arc_length, _local_normals
    from .curve_conditioner import fit_external_linear_path
    from .lane_planner import resolve_lane_pitch
    from .overlap_resolver import find_conflict
    from .surface_intersector import LaneSlicer, clip_chains_to_side
    from .transition_planner import plan_transitions
    mesh=data.trimesh_mesh; pitch=resolve_lane_pitch(explicit,strategy)
    ids=np.unique(np.asarray(base._meshflow_selected_faces,dtype=np.int64));ids=ids[mesh.area_faces[ids]>1e-12]
    if not len(ids) or not base.passes or len(mesh.faces)>500000:return base
    best=base; accepted=0; rejected=[]
    try:
        before=estimate_coverage(mesh,ids,[base],pitch,h,unsigned_facing=True,return_sample_hits=True)
        if before['percent']>=98:return base
        frame=getattr(base,'_meshflow_frame',None)
        if frame is None:
            raise ValueError('Missing original raster frame')
        d,s,n=frame
        local=copy(region);local.primary_direction=d;local.spacing_direction=s;local.face_indices=ids
        slicer=LaneSlicer(mesh,local,s,d,n,geom)
        rows,cols=np.nonzero(~before['sample_hits']);points=np.einsum('ij,ijk->ik',BARY[cols],mesh.triangles[ids[rows]])
        from .recovery_topology import topology_windows
        windows=topology_windows(mesh,ids[rows],points,mesh.area_faces[ids[rows]]/7,d,s,pitch,limit=24)
        profile=data._factory_profile if hasattr(data,'_factory_profile') else get_active_profile()
        guard=NewMotionGuard(base,mesh,profile.nozzle_radius_mm if profile else 0.,geometry=geom)
        clearance=base._meshflow_diagnostics['clearance']; current=before
        def recovery_windows():
            yield from windows
            if accepted >= 8:
                return
            # Recompute missed samples after the original recovery attempts.
            from .recovery_stations import supported_windows
            r,c=np.nonzero(~current['sample_hits'])
            pts=np.einsum('ij,ijk->ik',BARY[c],mesh.triangles[ids[r]])
            yield from supported_windows(mesh,ids[r],pts,mesh.area_faces[ids[r]]/7,
                                         d,s,n,pitch,windows,limit=8)
        for station,lo,hi in recovery_windows():
            geom.checkpoint()
            if accepted>=8:break
            for chain in slicer.chains(station):
                floor=getattr(local,'_meshflow_side_floor',None)
                pieces=clip_chains_to_side(chain,n,floor,geom.eps) if floor is not None else [chain]
                for clipped in [part for piece in pieces for part in clip_pieces(piece,d,lo,hi,geom.eps)]:
                    try:
                        pts=fit_external_linear_path(clipped,n,h,min(5.,h*.1),geom)
                        normals=np.repeat(n[None,:],len(pts),axis=0)
                        tangent=_local_normals.build_tcp_frames(pts[0]+np.arange(len(pts))[:,None]*d,normals)
                        p=replace(base.passes[0],id=len(best.passes),points=pts,normals=normals,tangent=tangent,is_forward=True,slice_position=float(station-mesh.triangles_center[ids].mean(axis=0)@s),sub_index=0,process_state=ProcessState(gun_on=True))
                        single=copy(base);single.passes=[p];single.connections=[]
                        hits=estimate_coverage(mesh,ids,[single],pitch,h,unsigned_facing=True,return_sample_hits=True,_candidate_mask=~current['sample_hits'])['sample_hits']
                        gain=float(np.dot(mesh.area_faces[ids],(hits & ~current['sample_hits']).mean(axis=1)))
                        if gain<=0:
                            rejected.append('no new legacy sample hits');continue
                        # Evaluate actual validated connector cost, not just endpoint distance.
                        # Preserve regional entry/exit to avoid costly global detours.
                        trial=None; best_cost=float('inf')
                        old_cost=sum(_arc_length(c.points) for c in best.connections)
                        for slot in insertion_slots(best.passes,p):
                            geom.checkpoint()
                            ordered=[*best.passes[:slot],p,*best.passes[slot:]]
                            ordered=[replace(q,id=i) for i,q in enumerate(ordered)]
                            try:
                                connections=insertion_connections(best,ordered,slot,mesh,local,pitch,geom,clearance)
                                cost=sum(_arc_length(c.points) for c in connections)
                                if cost>=best_cost or cost-old_cost>max(2*pitch,2*_arc_length(p.points)):continue
                                if not all(geom.exterior_segment(a,b,n,clearance) for motion in [p,*connections] for a,b in zip(motion.points[:-1],motion.points[1:])):continue
                                option=copy(best);option.passes=ordered;option.connections=connections
                                if find_conflict(ordered,checkpoint=geom.checkpoint) is not None:continue
                                if not guard.accepts(option):continue
                                option.total_passes=len(ordered);option.total_length_mm=sum(_arc_length(m.points) for m in [*ordered,*connections])
                                trial=option;best_cost=cost
                            except ValueError as exc:rejected.append(str(exc))
                        if trial is None:
                            rejected.append('no validated low-cost insertion');continue
                        after=estimate_coverage(mesh,ids,[trial],pitch,h,unsigned_facing=True,return_sample_hits=True)
                        if np.any(current['sample_hits'] & ~after['sample_hits']) or after['percent']<=current['percent']:
                            rejected.append('reference loss or no net gain');continue
                        best=trial;current=after;accepted+=1
                        break
                    except ValueError as exc:rejected.append(str(exc))
                if accepted>=8:break
            if accepted>=8:break
        if best is not base:
            best._r5_reference=getattr(base,'_r5_reference',base);best._v753_coverage_candidate=True
            best._meshflow_diagnostics=dict(base._meshflow_diagnostics,v7531_local_strokes=accepted,v7531_gain=current['percent']-before['percent'])
    except ValueError as exc:rejected.append(str(exc))
    best._meshflow_diagnostics=dict(best._meshflow_diagnostics,v7531_rejections=rejected[:24])
    print(f'Mesh Flow local recovery {region.region_id}: {accepted} accepted; {rejected[:24]}',flush=True)
    return best
