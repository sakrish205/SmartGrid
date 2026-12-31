"""Factory geometric export adapter. No execution authority; never call native OLP.

UI must supply current transfer records only, with existing RouteUI identity
checks. This module never generates, optimizes or changes a path.
"""
import csv
import json
import os
from dataclasses import dataclass, replace
from pathlib import Path
from tempfile import TemporaryDirectory
from zipfile import ZIP_DEFLATED, ZipFile

import numpy as np

from app.export.full_pack import OLP_FORMATS
from app.factory.c2_routes import capture, length, validate_result
from app.path.path_model import (
    Connection,
    MotionSegmentKind,
    PaintPass,
    PaintRoute,
    ProcessState,
)

ALLOWED = frozenset(('json','csv','stl','cad_dxf','full_pack'))
BLOCK_REASON = 'Factory C2 geometric preview: robot execution / simulation format validation unavailable.'

@dataclass(frozen=True)
class FactoryExport:
    routes: tuple
    workpieces: tuple
    speeds: dict
    segment_info: dict
    gaps: tuple


def _points(points):
    p=np.asarray(points,dtype=float)
    if p.ndim!=2 or p.shape[1]!=3 or len(p)<2 or not np.isfinite(p).all():raise ValueError('Invalid transfer points')
    return p


def prepare(workspace, repository, selected_ids, profile, *, current_transfers=()):
    """Capture current validated repository results in existing workspace order."""
    if workspace.c1.active is not None:raise ValueError('Factory operation active')
    if not workspace.c1.sync():raise ValueError('Factory state invalid')
    ids=tuple(selected_ids)
    if not ids or len(set(ids))!=len(ids):raise ValueError('Select unique workpieces')
    all_models=tuple(workspace.ordered_models()); models=[m for m in all_models if m.model_id in ids]
    if len(models)!=len(ids):raise ValueError('Unknown workpiece')
    results=[]
    for m in models:
        r=repository.current(m.model_id)
        if r is None:raise ValueError('Missing or stale path: '+m.name)
        job=replace(capture(m,profile,repository.key(m.model_id)),operation=r.operation)
        validate_result(job,r)
        results.append((m,job,r))
    routes=[];meta=[];speeds={};info={};gaps=[];counter=0
    for m,job,r in results:
        mapping={};passes=[];conns=[]
        for s in r.world:
            if not s.gun_on:continue
            pid=counter;counter+=1;mapping[s.segment_id]=pid
            passes.append(PaintPass(pid,s.region,job.direction,s.points,True,0,0.,s.normals,s.tangents,process_state=ProcessState(gun_on=True,speed_mmpm=s.speed_mmpm)))
            speeds[pid]=np.full(len(s.points),s.speed_mmpm)
            info[pid]={'workpiece_id':m.model_id,'kind':s.kind,'speed_mmpm':s.speed_mmpm,'source_segment_id':s.segment_id}
        for s in r.world:
            if s.gun_on:continue
            cid=counter;counter+=1
            a,b=(mapping[i] for i in s.endpoints)
            conns.append(Connection(cid,a,b,s.points,True,MotionSegmentKind(s.kind),ProcessState(gun_on=False,speed_mmpm=s.speed_mmpm)))
            info[cid]={'workpiece_id':m.model_id,'kind':s.kind,'speed_mmpm':s.speed_mmpm,'source_segment_id':s.segment_id}
        gaps.extend((mapping[a],mapping[b]) for a,b in r.discontinuities)
        routes.append(PaintRoute('FACTORY',passes,conns,'mm',job.pitch,len(passes),r.paint_length+r.transit_length,passes[0].normals[0]))
        meta.append({'id':m.model_id,'name':m.name,'pitch_mm':job.pitch,'standoff_mm':job.standoff,'mode':job.mode,'direction':job.direction,'sweep':job.sweep,'regions':list(job.regions),'paint_speed_mmpm':job.speed,'pass_ids':[p.id for p in passes]})
    transfers={}
    for t in current_transfers:
        pair=(t.source,t.target)
        if pair in transfers:raise ValueError('Duplicate transfer')
        transfers[pair]=t
    # Never join across excluded workspace entries or synthesize a transfer.
    all_ids=[m.model_id for m in all_models]
    for i,(a,b) in enumerate(zip(models,models[1:])):
        prev,nxt=routes[i].passes[-1],routes[i+1].passes[0]
        t=transfers.get((a.model_id,b.model_id))
        adjacent=all_ids.index(b.model_id)==all_ids.index(a.model_id)+1
        if not adjacent or t is None or t.points is None:
            gaps.append((prev.id,nxt.id));continue
        if t.gun_on:raise ValueError('Unexpected Gun-ON transfer')
        pts=_points(t.points)
        if not (np.allclose(pts[0],prev.points[-1],atol=1e-6,rtol=0) and np.allclose(pts[-1],nxt.points[0],atol=1e-6,rtol=0) and np.isclose(length(pts),t.length_mm,rtol=1e-8,atol=1e-6)):
            raise ValueError('Invalid transfer endpoints or length')
        pts=np.frombuffer(pts.tobytes(),dtype=pts.dtype).reshape(pts.shape)
        cid=counter;counter+=1
        routes[i].connections.append(Connection(cid,prev.id,nxt.id,pts,True,MotionSegmentKind.REGION_TRANSIT,ProcessState(gun_on=False)))
        routes[i].total_length_mm+=length(pts)
        info[cid]={'workpiece_id':a.model_id,'target_workpiece_id':b.model_id,'kind':'inter_workpiece_transfer','speed_mmpm':None}
    return FactoryExport(tuple(routes),tuple(meta),speeds,info,tuple(gaps))


def _metadata(context):
    return {'workspace_mode':'factory','coordinate_system':'world','execution_authority':False,'notice':'Geometric preview; not validated robot motion.','workpieces':context.workpieces,'discontinuities':context.gaps,'segments':context.segment_info}


def _write(context, key, path, stl_options=None):
    if key not in ALLOWED or key=='full_pack':raise ValueError(BLOCK_REASON)
    routes=list(context.routes)
    if key=='json':
        from app.export.json_export import export_route_json
        export_route_json(routes,str(path))
        data=json.loads(path.read_text(encoding='utf-8'));data['factory']=_metadata(context)
        path.write_text(json.dumps(data,indent=2,allow_nan=False),encoding='utf-8')
    elif key=='csv':
        from app.export.csv_export import export_route_csv
        export_route_csv(routes,str(path),speeds_map=context.speeds)
        # Preserve the existing columns and add Factory-only segment information.
        with path.open(newline='',encoding='utf-8') as f:
            reader=csv.DictReader(f);fields=list(reader.fieldnames);rows=list(reader)
        fields+=['workpiece_id','target_workpiece_id','kind','discontinuity_before']
        breaks={b for _,b in context.gaps}
        with path.open('w',newline='',encoding='utf-8') as f:
            f.write('# Factory geometric preview, no execution authority\n')
            f.write('# factory_metadata='+json.dumps(_metadata(context),separators=(',',':'),ensure_ascii=True,allow_nan=False)+'\n')
            writer=csv.DictWriter(f,fieldnames=fields);writer.writeheader()
            for row in rows:
                pid=int(row['pass_id']);s=context.segment_info[pid]
                row.update(workpiece_id=s['workpiece_id'],target_workpiece_id=s.get('target_workpiece_id',''),kind=s['kind'],discontinuity_before=int(pid in breaks and row['pt_idx']=='0'))
                if row['Trigger']=='OFF' and s.get('speed_mmpm') is not None:row['speed_mmpm']=s['speed_mmpm']
                writer.writerow(row)
    elif key=='stl':
        from app.export.mesh_export import export_route_mesh
        export_route_mesh(routes,str(path),**(stl_options or {}))
    else:
        from app.export.olp_export import export_cad_dxf
        export_cad_dxf(routes,str(path))


def export(context,key,destination,*,stl_options=None):
    if key not in ALLOWED:raise ValueError(BLOCK_REASON)
    target=Path(destination).resolve()
    with TemporaryDirectory(prefix='.sgfactory-',dir=target.parent) as directory:
        root=Path(directory)
        if key=='full_pack':
            manifest={'notice':'Factory geometric preview only; no execution authority.','exported':{},'blocked':{v[0]:BLOCK_REASON for k,v in OLP_FORMATS.items() if k!='cad_dxf'},'factory':_metadata(context)}
            for fmt,folder,ext in [('json','JSON','.json'),('csv','CSV','.csv'),('stl','STL','.stl'),('cad_dxf','CAD_DXF','.dxf')]:
                sub=root/folder;sub.mkdir();out=sub/('toolpath'+ext);_write(context,fmt,out,stl_options)
                if not out.stat().st_size:raise ValueError('Empty export')
                manifest['exported'][folder]=[out.relative_to(root).as_posix()]
            (root/'manifest.json').write_text(json.dumps(manifest,indent=2,allow_nan=False),encoding='utf-8')
            paths=list(p for p in root.rglob('*') if p.is_file());out=root/'pack.zip'
            with ZipFile(out,'w',ZIP_DEFLATED) as z:
                for p in paths:z.write(p,p.relative_to(root).as_posix())
            with ZipFile(out) as z:
                if z.testzip() is not None:raise ValueError('Invalid export ZIP')
        else:
            ext={'json':'.json','csv':'.csv','stl':'.stl','cad_dxf':'.dxf'}[key]
            out=root/('toolpath'+ext);_write(context,key,out,stl_options)
            if not out.stat().st_size:raise ValueError('Empty export')
        os.replace(out,target)
