"""Detached numerical preparation; no widgets or renderer access in worker."""
import hashlib
from copy import deepcopy
from time import perf_counter
from types import SimpleNamespace as NS

import numpy as np

from .adapters import capture, context, profile
from .demo_surface import demo_first_hits


def snapshot(window, scope):
    view, token, results = context(window, scope)
    pr = deepcopy(profile())
    if results is None:
        mesh = deepcopy(window._model.data.trimesh_mesh)
        routes = deepcopy(window._current_routes)
        params = deepcopy(window._last_params)
        report = getattr(window, '_coverage_result', None)
        cached = None if report is None else {'states': np.array(report['states'], copy=True)}
        ctx = getattr(window, '_coverage_context', None)
        args = None if ctx is None else deepcopy(ctx[1:])
        def coverage():
            if cached is not None: return cached
            if args is None: return None
            from app.path.generation_service import estimate_route_coverage
            try: return estimate_route_coverage(mesh, *args, routes)
            except Exception: return None
        proxy = NS(_model=NS(data=NS(trimesh_mesh=mesh)), _current_routes=routes,
                   _last_params=params, _ensure_coverage=coverage)
        modes = {'standard': params.path_mode}
    else:
        c=window._factory; ui=c.c2_ui
        models={}
        for result in results:
            m=c.workspace.get(result.model_id)
            models[result.model_id]=NS(model_id=m.model_id, settings=deepcopy(m.settings),
                geometry=NS(trimesh_mesh=deepcopy(m.geometry.trimesh_mesh)), transform=np.array(m.transform,copy=True))
        modes={mid:m.settings.mode for mid,m in models.items()}
        current_key=deepcopy(ui.current_transfer_key())
        transfer_key=deepcopy(ui.transfer_key)
        transfers=deepcopy(ui.transfers) if transfer_key==current_key else ()
        proxy=NS(_factory=NS(workspace=NS(get=models.__getitem__), c2_ui=NS(transfers=transfers,
            transfer_key=transfer_key,current_transfer_key=lambda:current_key)))
        results=deepcopy(results)
    return view, token, (proxy, scope, results, pr, modes)


def local_cache_key(mesh, transform, states, timeline, owner, mode, unsigned):
    selected=[(seg,float(start)) for seg,start in zip(timeline.segments,timeline.starts)
              if seg.on and seg.owner==owner and seg.standoff>0]
    if not selected: return None,0.
    origin=selected[0][1]; r,t=transform[:3,:3],transform[:3,3]
    digest=hashlib.sha256()
    def add(value):
        array=np.ascontiguousarray(value)
        digest.update(repr((array.shape,array.dtype.str)).encode()+b'\0')
        digest.update(array.tobytes())
    add(mesh.vertices); add(mesh.faces); add(states)
    digest.update(repr((mode,unsigned)).encode())
    for seg,start in selected:
        add((seg.points-t)@r); add(r.T@seg.matrices)
        add([start-origin,seg.speed,seg.width,seg.standoff])
        digest.update(b'none' if seg.face_ids is None else b'faces')
        if seg.face_ids is not None: add(seg.face_ids)
    return digest.digest(),origin


def prepare(request, cancel=lambda:False, progress=lambda text:None):
    proxy, scope, results, pr, modes=request
    start=perf_counter(); notes=[]; events=[]
    def check():
        if cancel(): raise InterruptedError('Preparation cancelled')
    check(); progress('Preparing trajectory and coverage…')
    _,_,timeline,surfaces,pr=capture(proxy,scope,captured=(None,None,results),captured_profile=pr)
    check()
    for index,(owner,(mesh,transform,states)) in enumerate(surfaces.items(),1):
        check(); progress(f'Checking surface {index}/{len(surfaces)}…')
        surface_start=perf_counter()
        try:
            unsigned=modes[owner]=='Mesh Flow' or not bool(getattr(mesh,'is_watertight',True))
            warnings=[]; metrics={}
            ids,hits=demo_first_hits(mesh,transform,states,timeline,owner,unsigned=unsigned,
                cancel=cancel,metrics=metrics,warnings=warnings)
            if warnings: notes.append(f'Workpiece {index}: {warnings[0]}')
            if not np.isfinite(hits).any(): notes.append(f'Workpiece {index}: no visible demo paint events')
            print(f'Animation surface {index}/{len(surfaces)} {modes[owner]}: {perf_counter()-surface_start:.3f}s {metrics}',flush=True)
            events.append((owner,mesh,transform,ids,hits))
        except InterruptedError: raise
        except Exception as exc: notes.append(f'Workpiece {index}: surface preview unavailable: {exc}')
    check(); progress('Publishing animation…')
    return timeline,pr,events,notes,perf_counter()-start
