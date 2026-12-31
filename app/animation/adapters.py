"""Capture current Standard or Factory paths without editing them."""
import numpy as np

from .timeline import Segment, Timeline, frame, transit


def profile():
    from app.robot.robot_profile import RobotProfile, get_active_profile
    return get_active_profile() or RobotProfile('Preview defaults')


def context(window,scope):
    from app import standard_state
    from app.robot.robot_profile import get_active_profile
    if window._closing: raise ValueError('Application closing')
    if not window._factory_active:
        pr=get_active_profile(); reason=standard_state.export_problem(window,pr)
        if reason: raise ValueError(reason)
        return window._viewer, ('standard',standard_state.export_token(window,pr),window._clearance_status),None
    c=window._factory; w=c.workspace; ui=c.c2_ui
    if c.busy or not w.generation_eligibility()[0]: raise ValueError('Factory is busy or layout not eligible')
    ids=tuple(m.model_id for m in w.ordered_models() if (scope=='All' or scope=='Selected' and m.model_id in w.selected_ids))
    if not ids: raise ValueError('No workpieces in animation scope')
    results=tuple(ui.repo.current(mid) for mid in ids)
    if scope=='All':
        ids=tuple(mid for mid,r in zip(ids,results) if r is not None); results=tuple(r for r in results if r is not None)
    if not results or any(r is None for r in results): raise ValueError('Generate current paths for the selected scope')
    return c.scene, ('factory',ids,tuple((r.key,r.operation,id(r)) for r in results),ui.current_transfer_key(),ui.transfer_key),results


def make_paint(p, normals, tangents, speed,width,h,owner,kind='paint',on=True,face_ids=None):
    pts=np.asarray(p,float); normals=np.asarray(normals,float)
    if normals.shape!=pts.shape: raise ValueError('Missing paint orientation')
    if tangents is None:
        tangents=np.vstack((np.diff(pts,axis=0),pts[-1]-pts[-2]))
    matrices=np.stack([frame(n,t) for n,t in zip(normals,tangents)])
    return Segment(pts,matrices,speed,on,width,h,owner,kind,face_ids)


def capture(window,scope, *, captured=None, captured_profile=None):
    view,token,results=context(window,scope) if captured is None else captured; pr=profile() if captured_profile is None else captured_profile; segments=[]; surfaces={}; warning=''; notices=[]; captured=0; total_passes=0
    def add(s,connector=None,kind='travel'):
        if segments:
            if connector is not None:
                try: segments.append(transit(connector,segments[-1],s,kind=kind))
                except ValueError as exc: return str(exc)
            elif not np.allclose(segments[-1].points[-1],s.points[0],atol=1e-6,rtol=0): return 'Missing connector; preview stopped at gap.'
        segments.append(s); return ''
    if results is None:
        from dataclasses import replace

        from app.export.neutral_geometry import pass_normal
        from app.path.automatic_clearance import detect_automatic_clearance
        params=window._last_params; mesh=window._model.data.trimesh_mesh
        h=float(params.standoff_mm); width=float(params.spray_width_mm); speed=float(params.paint_speed_mmpm)/60
        routes=list(window._current_routes); total_passes=sum(len(r.passes) for r in routes)
        if params.path_mode=='Mesh Flow': h=float(getattr(routes[0],'_meshflow_nominal_standoff',h))
        if params.path_mode != 'Mesh Flow' and any(r.connections for r in routes):
            details=[]
            if h<=0:
                notices.append('Existing connectors: clearance unverified (geometric preview only)')
            else:
                try:
                    detect_automatic_clearance([replace(r,passes=[]) for r in routes],mesh,pr.nozzle_radius_mm,details=details)
                except Exception:
                    notices.append('Connector clearance unavailable (geometric preview only)')
                flagged=[d for d in details if d['kind']=='connector']
                if flagged:
                    notices.append(f'COLLISION / NEAR-MISS WARNING: {len(flagged)} connector findings; visualization only')
        if params.path_mode!='Boundary Box' and h>0:
            report=window._ensure_coverage()
            if report is not None: surfaces['standard']=(mesh,np.eye(4),np.asarray(report['states']))
        for route in routes:
            links={(c.from_pass_id,c.to_pass_id):c for c in route.connections}; previous=None
            for p in route.passes:
                normals=np.stack([pass_normal(p,route,params,i) for i in range(len(p.points))]); state=p.process_state
                v=float(state.speed_mmpm)/60 if state is not None and state.speed_mmpm is not None else speed
                masks=getattr(route,'_meshflow_pass_faces',None); ids=masks.get(p.id) if masks is not None else None
                s=make_paint(p.points,normals,p.tangent,v,width,h,'standard',on=state is None or state.gun_on,face_ids=ids)
                link=links.get((previous.id,p.id)) if previous is not None else None
                if link is not None and link.process_state is not None and link.process_state.gun_on: raise ValueError('Invalid gun-on connector')
                warning=add(s,link.points if link is not None else None)
                if warning:
                    if previous is not None:
                        reason='Missing or invalid connector'
                        warning=f'{reason}: pass {previous.id} to {p.id}. {warning}'
                    break
                captured+=1; previous=p
            if warning: break
    else:
        c=window._factory; ui=c.c2_ui; w=c.workspace
        transfers={(t.source,t.target):t for t in ui.transfers} if ui.transfer_key==ui.current_transfer_key() else {}
        warning_owners={}; prior=None; transfer_count=0; total_passes=sum(sum(s.gun_on for s in r.world) for r in results)
        for part_index,result in enumerate(results,1):
            for message in result.animation_warnings:
                warning_owners.setdefault(message,[]).append(part_index)
            m=w.get(result.model_id); h=float(m.settings.standoff_mm); width=float(m.settings.pitch_mm)
            if result.coverage_states is not None and h>0: surfaces[m.model_id]=(m.geometry.trimesh_mesh,np.asarray(m.transform),result.coverage_states)
            pending=None; first=True
            for seg in (result.animation_world or result.world):
                if not seg.gun_on: pending=seg.points; continue
                s=make_paint(seg.points,seg.normals,seg.tangents,float(seg.speed_mmpm)/60,width,h,m.model_id)
                kind='travel'
                if first and prior is not None:
                    tr=transfers.get((prior,m.model_id))
                    pair=f'Workpieces {part_index-1} to {part_index}'
                    if tr is None or tr.points is None or tr.gun_on:
                        reason=('Transfer data is stale or not planned' if ui.transfer_key!=ui.current_transfer_key()
                                else getattr(tr,'reason','') or 'No checked transfer for this pair')
                        warning=f'{pair}: {reason}; preview stopped.'; break
                    if tr.reason: notices.append(f'{pair}: {tr.reason}')
                    pending=tr.points; kind='transfer'
                warning=add(s,pending,kind)
                if warning:
                    if kind=='transfer': warning=f'{pair}: checked transfer cannot be joined: {warning}'
                    break
                if kind=='transfer': transfer_count+=1
                captured+=1; pending=None; first=False
            if warning: break
            prior=m.model_id
        notices.extend(f"Workpiece(s) {', '.join(map(str, owners))}: {message}" for message,owners in warning_owners.items())
    timeline=Timeline(segments,warning)
    timeline.notice=' | '.join(notices)
    timeline.pass_summary=f'{captured}/{total_passes} passes captured'
    if results is not None: timeline.pass_summary+=f' | {transfer_count}/{max(0,len(results)-1)} transfers'
    return view,token,timeline,surfaces,pr
