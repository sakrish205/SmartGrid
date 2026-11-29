"""Opt-in global preview planner; existing single-region API stays unchanged.
No home positions or robot configuration are invented. Transfers are certified
relative to at least one outward direction along each complete segment.
"""
from dataclasses import replace
from itertools import product
import numpy as np
from app.path.path_model import PaintRoute, Connection, MotionSegmentKind, ProcessState
from .geometry import Geometry, unit
from .core_generator import _generate, _arc_length
from .overlap_resolver import unique_strokes


def _transfer(a,b,n,m,g,c):
    normals=[unit(n),unit(m),*np.eye(3),*-np.eye(3)]
    def certificate(p,q):
        if np.linalg.norm(q-p)<=g.eps:return None
        for v in normals:
            if g.exterior_segment(p,q,v,c):return np.array(v)
        return None
    v=certificate(a,b)
    if v is not None:return np.array([a,b]),[v]
    # Escape along the two already validated painting-side normals, then use
    # the expanded box surface. Every segment still needs its own certificate.
    margin=max(1.,2*c)
    u=a+n*max(0.,g.upper_bound(n)+margin-a@n)
    w=b+m*max(0.,g.upper_bound(m)+margin-b@m)
    lo,hi=g.mesh.bounds;lo=lo-margin;hi=hi+margin
    corners=[np.array(x) for x in product(*zip(lo,hi))]
    nodes=[u,w,*corners]; edges=[[] for _ in nodes]
    for i,p in enumerate(nodes):
        for j in range(i+1,len(nodes)):
            q=nodes[j];v=certificate(p,q)
            if v is not None:
                cost=float(np.linalg.norm(q-p));edges[i].append((j,cost));edges[j].append((i,cost))
    import heapq
    heap=[(0.,0,[0])];seen=set();path=None
    while heap:
        cost,i,seq=heapq.heappop(heap)
        if i in seen:continue
        seen.add(i)
        if i==1:path=seq;break
        for j,d in edges[i]:
            if j not in seen:heapq.heappush(heap,(cost+d,j,seq+[j]))
    if path is None:raise ValueError('Mesh Flow V4: no certified inter-region transfer')
    pts=[a]
    for p in [*(nodes[i] for i in path),b]:
        if np.linalg.norm(p-pts[-1])>g.eps:pts.append(p)
    i=1
    while i<len(pts)-1:
        if certificate(pts[i-1],pts[i+1]) is not None:pts.pop(i)
        else:i+=1
    cert=[certificate(p,q) for p,q in zip(pts[:-1],pts[1:])]
    if any(v is None for v in cert):raise ValueError('Mesh Flow V4: transfer failed final exterior check')
    return np.asarray(pts),cert


def generate_global_route(mesh_data,regions,lane_pitch_strategy,explicit_pitch_mm,
                          waypoint_spacing_mm=0.,user_direction=None,standoff_mm=0.):
    """Host must call once with all regions, instead of looping the legacy API.
    user_direction can be a dict keyed by region ID or a shared vector.
    Preview route only: mixed-normal exporter integration is not certified.
    """
    if not regions:raise ValueError('Mesh Flow V4: no selected regions')
    geom=Geometry(mesh_data.trimesh_mesh)
    # Reject externally assembled overlapping masks rather than quietly
    # deleting requested coverage. build_regions resolves named overlaps.
    seen=set()
    for region in regions:
        ids=set(map(int,region.face_indices))
        if seen&ids:raise ValueError('Mesh Flow V4: overlapping region face masks; build selected regions together')
        seen.update(ids)
    routes=[]
    for r in regions:
        d=user_direction.get(r.region_id) if isinstance(user_direction,dict) else user_direction
        routes.append(_generate(mesh_data,r,lane_pitch_strategy,explicit_pitch_mm,waypoint_spacing_mm,d,standoff_mm,geometry=geom))
    # Preserve regional raster order, select nearest next region by its
    # existing entry point. Never reverse a pass without its frame metadata.
    order=[routes.pop(0)]
    while routes:
        last=order[-1].passes[-1].points[-1]
        k=min(range(len(routes)),key=lambda i:np.linalg.norm(routes[i].passes[0].points[0]-last))
        order.append(routes.pop(k))
    passes=[];connections=[];certificates={};selected={};clearance=max(r._meshflow_diagnostics['clearance'] for r in order)
    for r in order:
        # retain local pass IDs only for local lookup, reassign globally.
        offset=len(passes)
        if passes:
            a=passes[-1]; b=r.passes[0]
            if np.linalg.norm(a.points[-1]-b.points[0])>geom.eps:
                pts,cert=_transfer(a.points[-1],b.points[0],unit(a.normals[-1]),unit(b.normals[0]),geom,clearance)
                c=Connection(len(connections),a.id,offset,pts,True,MotionSegmentKind.REGION_TRANSIT,ProcessState(gun_on=False))
                certificates[c.id]=cert;connections.append(c)
        for p in r.passes:
            p=replace(p,id=offset+p.id);passes.append(p);selected[p.id]=r._meshflow_selected_faces
        for c in r.connections:
            c=replace(c,id=len(connections),from_pass_id=offset+c.from_pass_id,to_pass_id=offset+c.to_pass_id)
            certificates[c.id]=[r.spray_normal]*(len(c.points)-1);connections.append(c)
    records=[(0,i,True,p.points) for i,p in enumerate(passes)]
    if unique_strokes(records,geom.eps)[1]:raise ValueError('Mesh Flow V4: duplicate stroke across regions; review selection')
    by_pair={(c.from_pass_id,c.to_pass_id):c for c in connections}
    for p,q in zip(passes[:-1],passes[1:]):
        c=by_pair.get((p.id,q.id))
        if c is None:
            if np.linalg.norm(p.points[-1]-q.points[0])>geom.eps:raise ValueError('Mesh Flow V4: disconnected global sequence')
        else:
            if not np.allclose(c.points[0],p.points[-1],atol=geom.eps,rtol=0) or not np.allclose(c.points[-1],q.points[0],atol=geom.eps,rtol=0):raise ValueError('Mesh Flow V4: invalid global endpoints')
            if not all(geom.exterior_segment(a,b,n,clearance) for a,b,n in zip(c.points[:-1],c.points[1:],certificates[c.id])):raise ValueError('Mesh Flow V4: global connector failed validation')
    route=PaintRoute('MESH_FLOW_GLOBAL',passes,connections,'mm',float(min(r.spacing_mm for r in order)),len(passes),sum(_arc_length(p.points) for p in [*passes,*connections]),order[0].spray_normal)
    route._meshflow_global_start=passes[0].points[0].copy();route._meshflow_global_end=passes[-1].points[-1].copy()
    route._meshflow_selected_faces=np.array(sorted(seen));route._meshflow_nominal_standoff=standoff_mm
    route._meshflow_pass_faces=selected;route._meshflow_connector_normals=certificates
    route._meshflow_diagnostics={'version':4,'global_preview_only':True,'region_order':[r.region_id for r in order],'rejected_intervals':sum(r._meshflow_diagnostics['rejected_intervals'] for r in order),'clearance':clearance,'paint_passes':len(passes),'connectors':len(connections)}
    return route
