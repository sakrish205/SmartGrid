"""Mesh Flow validation: independent geometric checks, fail closed.
A passed TCP check is not certification of robot, tool or controller clearance.
"""
from __future__ import annotations

import numpy as np

from app.path.path_model import (
    RouteValidationReport,
    ValidationFinding,
    ValidationStatus,
)

from .geometry import Geometry, unit
from .open_decisions import ProcessConstraints


def _status_from_findings(findings):
    if any(f.severity=='hard' for f in findings):return ValidationStatus.BLOCKED
    if any(f.severity=='incomplete' for f in findings):return ValidationStatus.INCOMPLETE
    return ValidationStatus.PASSED


def validate_route_hard_gates(route,mesh,tolerances,tool_axis_convention,process_constraints=None):
    findings=[]; pc=process_constraints or ProcessConstraints()
    def add(severity,rule,message,pid=None,index=None):
        findings.append(ValidationFinding(severity=severity,rule_or_formula=rule,pass_id=pid,waypoint_index=index,message=message))
    def done():
        return RouteValidationReport(region_id=route.region_id,findings=findings,tolerances_used=tolerances,status=_status_from_findings(findings))
    try: geom=Geometry(mesh)
    except Exception as e:
        add('hard','F47',f'invalid mesh: {e}'); return done()
    if not route.passes: add('hard','F56','empty painting route'); return done()
    clearance=tolerances.collision_clearance_mm
    if clearance is None:
        add('incomplete','F47','collision clearance not configured'); clearance=0.
    elif not np.isfinite(clearance) or clearance<0:
        add('hard','F47','invalid collision clearance'); clearance=0.
    if not mesh.is_watertight:
        add('incomplete','F57','open mesh: sheet crossings checked, solid inside/outside and absolute exterior side not certified')
    if not tool_axis_convention.verified:
        add('incomplete','F59','tool axis not calibrated for controller')
    selected=getattr(route,'_meshflow_selected_faces',None)
    if selected is None:
        add('incomplete','F56','original selected-face mask unavailable for independent target validation')
    else: selected=set(np.asarray(selected,dtype=int).tolist())
    standoff=pc.standoff_range_mm
    if standoff is None:
        add('incomplete','F59','standoff range not configured')
    elif len(standoff)!=2 or not np.isfinite(standoff).all() or standoff[0]<=0 or standoff[1]<standoff[0]:
        add('hard','F59','invalid standoff range'); standoff=None
    if tolerances.surface_deviation_mm is None:
        add('incomplete','F56','surface-deviation tolerance not configured')
    else:
        nominal=getattr(route,'_meshflow_nominal_standoff',None)
        if nominal is None: add('incomplete','F56','nominal target standoff unavailable')
    if pc.max_angle_limit_deg is None: add('incomplete','F59','incidence angle limit not configured')
    if tolerances.orientation_jump_deg is None: add('incomplete','F45','orientation jump tolerance not configured')
    if pc.max_speed_mmpm is None: add('incomplete','F47','process speed limit not configured')
    mixed=getattr(route,'_meshflow_connector_normals',None)
    if mixed is not None:
        add('incomplete','F47','global preview: host mixed-normal execution/export integration not certified')
    # Verify every segment including air moves, even on open shells.
    all_segments=[(p,True) for p in route.passes]+[(c,False) for c in route.connections]
    for item,paint in all_segments:
        pid=item.id if paint else None
        try:
            pts=np.asarray(item.points,float)
            if pts.ndim!=2 or pts.shape[1]!=3 or len(pts)<2 or not np.isfinite(pts).all():
                add('hard','F58','invalid or degenerate path points',pid); continue
            floor=getattr(route,'_meshflow_side_floor',None)
            if floor is not None and np.min(pts@unit(route.spray_normal))<floor-geom.eps:
                add('hard','F58','paint or air segment leaves selected-side half-space',pid)
            if mesh.is_watertight:
                for k,p in enumerate(pts):
                    inside=geom.inside(p)
                    if inside is True: add('hard','F57','waypoint inside solid',pid,k); break
                    if inside is None: add('incomplete','F57','ambiguous solid classification',pid,k); break
            for k,(a,b) in enumerate(zip(pts[:-1],pts[1:])):
                if not geom.segment_clear(a,b,clearance):
                    add('hard','F58','paint or air segment intersects mesh, has inadequate clearance, or is degenerate',pid,k)
                elif getattr(route,'_meshflow_diagnostics',None) is not None and not geom.exterior_segment(a,b,unit(item.normals[k] if paint and mixed is not None else mixed[item.id][k] if mixed is not None else route.spray_normal),clearance):
                    add('hard','F58','paint or air segment enters selected-side directional shadow',pid,k)
            state=getattr(item,'process_state',None)
            if state is not None:
                if not paint and getattr(state,'gun_on',False): add('hard','F47','air movement has gun ON',pid)
                if paint and not getattr(state,'gun_on',True): add('hard','F47','painting pass has gun OFF',pid)
            if pc.max_speed_mmpm is not None:
                speed=getattr(state,'speed_mmpm',None)
                if speed is None: add('incomplete','F47','segment speed not assigned',pid)
                elif not np.isfinite(speed) or speed<=0 or speed>pc.max_speed_mmpm: add('hard','F47','segment speed violates configured limits',pid)
            if not paint: continue
            normals=np.asarray(item.normals,float)
            if normals.shape!=pts.shape or not np.isfinite(normals).all():
                add('hard','F45','missing or invalid tool normals',pid); continue
            normals=np.array([unit(n) for n in normals])
            # Canonical scan projection must progress in one direction.
            d=pts[-1]-pts[0]; n=unit(np.mean(normals,axis=0)); d=d-n*(d@n)
            if np.linalg.norm(d)<geom.eps or np.any(np.diff(pts,axis=0)@unit(d)<=geom.eps):
                add('hard','F45','painting pass reverses or has zero scan progression',pid)
            jumps=np.degrees(np.arccos(np.clip(np.sum(normals[:-1]*normals[1:],axis=1),-1,1)))
            if tolerances.orientation_jump_deg is not None and np.any(jumps>tolerances.orientation_jump_deg):
                add('hard','F45','normal orientation jump exceeds tolerance',pid)
            frames=np.asarray(getattr(item,'tangent',None),float)
            if not np.isfinite(frames).all() or frames.shape[0:1]!=(len(pts),):
                add('incomplete','F45','host tool frame unavailable or unknown shape',pid)
            elif frames.shape==(len(pts),3,3):
                if not np.allclose(frames@np.swapaxes(frames,1,2),np.eye(3),atol=1e-5) or np.any(np.linalg.det(frames)<.999):
                    add('hard','F45','tool frames not proper orthonormal rotations',pid)
                elif tolerances.orientation_jump_deg is not None:
                    rel=np.swapaxes(frames[:-1],1,2)@frames[1:]
                    angles=np.degrees(np.arccos(np.clip((np.trace(rel,axis1=1,axis2=2)-1)/2,-1,1)))
                    if np.any(angles>tolerances.orientation_jump_deg): add('hard','F45','full-frame rotation jump exceeds tolerance',pid)
            # Directional spray-target checks sampled independently. These do
            # not replace the exact slice-envelope fitting in the generator.
            spacing=max(1.,min(10.,float(route.spacing_mm)/8))
            for k,(a,b) in enumerate(zip(pts[:-1],pts[1:])):
                count=max(2,int(np.ceil(np.linalg.norm(b-a)/spacing))+1)
                for t in np.linspace(0,1,count):
                    p=a+(b-a)*t; v=unit(normals[k]*(1-t)+normals[k+1]*t)
                    distances,faces=geom.ray_hits(p,-v)
                    hit=(float(distances[0]),int(faces[0])) if len(distances) else None
                    if hit is None:
                        # Exact boundary targets are numerically ambiguous;
                        # interior misses are real. Endpoints remain reported.
                        add('hard','F56','spray ray misses target mesh',pid,k); break
                    dist,face=hit
                    target_ids=getattr(route,'_meshflow_pass_faces',{}).get(pid)
                    target_set=selected if target_ids is None else set(map(int,target_ids))
                    if target_set is not None and face not in target_set:
                        # Coincident duplicate CAD faces represent the same
                        # geometric hit; only a strictly nearer excluded face
                        # must block the selected target.
                        tied=[int(f) for f in faces[distances<=dist+geom.eps*10] if int(f) in target_set]
                        if not tied:
                            add('hard','F56','spray ray strikes excluded/occluding face',pid,k); break
                        face=tied[0]
                    if standoff is not None and not standoff[0]-geom.eps<=dist<=standoff[1]+geom.eps:
                        add('hard','F59',f'directional standoff {dist:.3f} mm out of range',pid,k); break
                    nominal=getattr(route,'_meshflow_nominal_standoff',None)
                    if nominal is not None and tolerances.surface_deviation_mm is not None and abs(dist-nominal)>tolerances.surface_deviation_mm+geom.eps:
                        add('hard','F56','directional target deviation exceeds tolerance',pid,k); break
                    if pc.max_angle_limit_deg is not None:
                        alignment=float(v@mesh.face_normals[face])
                        if alignment<0:
                            add('incomplete','F59','target face winding disagrees with outward tool normal; incidence not certified',pid,k); break
                        angle=np.degrees(np.arccos(np.clip(alignment,-1,1)))
                        if angle>pc.max_angle_limit_deg:
                            add('hard','F59',f'incidence angle {angle:.1f} deg exceeds limit',pid,k); break
        except Exception as e:
            add('incomplete','F47',f'validation unavailable: {type(e).__name__}: {e}',pid)
    # Connector geometry must join actual ordered endpoints. No missing air move.
    connectors=list(route.connections); j=0
    for p,q in zip(route.passes[:-1],route.passes[1:]):
        if np.linalg.norm(p.points[-1]-q.points[0])<=geom.eps: continue
        if j>=len(connectors): add('hard','F58','missing inter-pass connector'); break
        c=connectors[j]; j+=1
        if not np.allclose(c.points[0],p.points[-1],rtol=0,atol=geom.eps) or not np.allclose(c.points[-1],q.points[0],rtol=0,atol=geom.eps):
            add('hard','F58','connector endpoints do not follow execution order')
    if j!=len(connectors): add('hard','F58','unexpected connector count')
    diag=getattr(route,'_meshflow_diagnostics',None)
    if diag is not None and diag.get('rejected_intervals',0):
        add('incomplete','F40',f"{diag['rejected_intervals']} visible intervals rejected during generation; coverage incomplete")
    # Coverage needs a calibrated spray footprint and complete target metadata.
    # Do not silently approve a geometric approximation as coating coverage.
    add('incomplete','F40','calibrated footprint/coverage acceptance not implemented in supplied host interface')
    add('incomplete','F47','applicator swept volume, robot reachability and blended controller motion not validated')
    return done()
