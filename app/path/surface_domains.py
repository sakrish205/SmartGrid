"""Bounded, conservative compatible named-domain candidates.

Original regional ownership and source face IDs stay intact. A candidate may
combine compatible requested masks and add connected visible closed-component
returns. Existing generators keep their named-side, standoff and visibility
predicates; a failed candidate cannot replace the reference route.
"""
from __future__ import annotations

from contextlib import contextmanager
from contextvars import ContextVar
from copy import copy
from dataclasses import dataclass

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

MAX_FACES=350_000
MAX_ADDITIONS=50_000
LOCAL_DOT=np.cos(np.deg2rad(35.))
FRAME_DOT=.55

@dataclass(frozen=True)
class Domain:
    anchor:str
    sources:tuple[str,...]
    ids:np.ndarray
    added:np.ndarray
    basis_ids:np.ndarray|None=None
    frame:tuple|None=None

_frame_scope=ContextVar('smartgrid_v7522_domain_frames',default=())


def planning_frame(mesh,name,ids):
    for owner,anchor,basis,frame in reversed(_frame_scope.get()):
        if owner is mesh and anchor==name and np.array_equal(basis,ids):
            return tuple(x.copy() for x in frame)
    return None


@contextmanager
def frame_scope(mesh,frames):
    entries=tuple((mesh,name,ids,frame) for name,ids,frame in frames)
    token=_frame_scope.set(_frame_scope.get()+entries)
    try:yield
    finally:_frame_scope.reset(token)


def domain_frames(groups):
    return [(g.anchor,g.basis_ids,g.frame) for g in groups if g.frame is not None]


def accepted_frames(routes):
    return [frame for r in routes for frame in getattr(r,'_v7522_frames',())]


def ids_array(ids,n):
    a=np.asarray(ids,dtype=np.intp)
    if a.ndim!=1 or (len(a) and (a.min()<0 or a.max()>=n)):
        raise ValueError('Invalid source face IDs')
    return np.unique(a)


def union(arrays):
    return np.unique(np.concatenate(arrays)).astype(np.intp) if len(arrays) else np.empty(0,np.intp)


def _graph_components(n,edges):
    edges=np.asarray(edges,dtype=np.intp).reshape(-1,2)
    a,b=edges.T
    graph=coo_matrix((np.ones(2*len(edges),dtype=bool),(np.r_[a,b],np.r_[b,a])),shape=(n,n)).tocsr()
    return connected_components(graph,directed=False,return_labels=True)


def closed_outward_faces(mesh):
    """Per connected component closed, positive-volume, consistent winding.

    Does not change global watertightness, fix winding, remove faces or infer
    interior/exterior for ambiguous/open components. Indexed cavity semantics
    are left unchanged by callers.
    """
    n=len(mesh.faces)
    if not n or not mesh.is_winding_consistent:return np.zeros(n,bool)
    count,labels=_graph_components(n,mesh.face_adjacency)
    inv=np.asarray(mesh.edges_unique_inverse,dtype=np.intp)
    if len(inv)!=3*n:return np.zeros(n,bool)
    mult=np.bincount(inv)[inv].reshape(n,3)
    bad=np.bincount(labels,weights=np.any(mult!=2,axis=1),minlength=count)>0
    tri=mesh.triangles-mesh.bounds.mean(axis=0)
    signed=np.einsum('ij,ij->i',tri[:,0],np.cross(tri[:,1],tri[:,2]))/6.
    volume=np.bincount(labels,weights=signed,minlength=count)
    closed=(~bad)&np.isfinite(volume)&(volume>1e-9)
    return closed[labels]


def connected_allowed(n,edges,allowed,seeds):
    allowed=np.asarray(allowed,bool);seeds=np.asarray(seeds,dtype=np.intp)
    if not len(seeds):return np.empty(0,np.intp)
    edges=np.asarray(edges,dtype=np.intp).reshape(-1,2)
    e=edges[allowed[edges].all(axis=1)]
    _,labels=_graph_components(n,e)
    return np.flatnonzero(allowed&np.isin(labels,labels[seeds[allowed[seeds]]]))


def _touching(a,b,edges,n):
    m=np.zeros(n,np.int8);m[a]=1;m[b]=2
    return bool(np.any(m[edges[:,0]]+m[edges[:,1]]==3))


def _normal_valid(field,ids,n):
    return bool(len(ids) and np.all(field[ids]@n>=FRAME_DOT))


def group_domains(pairs,n,edges,compatible):
    """Merge only complete masks with a compatible existing canonical anchor.

    Partial incompatible domains remain separate. No arbitrary composite name
    is passed into a named-side generator.
    """
    groups=[Domain(str(name),(str(name),),ids_array(ids,n),np.empty(0,np.intp)) for name,ids in pairs if len(ids)]
    changed=True
    while changed:
        changed=False
        for i,a in enumerate(groups):
            for j in range(i+1,len(groups)):
                b=groups[j]
                if not _touching(a.ids,b.ids,edges,n):continue
                combined=union([a.ids,b.ids]);sources=tuple(sorted(set(a.sources+b.sources)))
                anchor=next((k for k in (a.anchor,b.anchor) if compatible(k,combined)),None)
                if anchor is not None:
                    groups[i]=Domain(anchor,sources,combined,np.empty(0,np.intp));groups.pop(j);changed=True;break
            if changed:break
    return groups


def plan_named_domains(mesh,pairs,up,excluded=(),*,allow_returns=True,cancel=lambda:False):
    from app.path.adaptive_refinement import (
        FirstSurface,
        adaptive_surface_basis,
        exterior_normals,
        exterior_side_candidates,
        visible_coverage_faces,
    )
    from app.path.face_grid_generator import _resolve_face_map
    nfaces=len(mesh.faces)
    pairs=[(name,ids_array(ids,nfaces)) for name,ids in pairs]
    blocked=ids_array(excluded,nfaces)
    pairs=[(name,np.setdiff1d(ids,blocked)) for name,ids in pairs]
    initial=[Domain(name,(name,),ids,np.empty(0,np.intp)) for name,ids in pairs]
    if nfaces>MAX_FACES or not len(pairs) or any(name not in _resolve_face_map(up) for name,_ in pairs):return initial
    if not len(mesh.face_adjacency):return initial
    if cancel():raise InterruptedError('Cancelled')
    field=exterior_normals(mesh);raw=mesh.face_normals;edges=np.asarray(mesh.face_adjacency,dtype=np.intp)
    def compatible(anchor,ids):
        if cancel():raise InterruptedError('Cancelled')
        side=exterior_side_candidates(mesh,anchor,ids,up)
        if not np.array_equal(side,ids):return False
        normal,_,_=adaptive_surface_basis(anchor,side,mesh,up)
        return _normal_valid(field,ids,normal)
    groups=group_domains(pairs,nfaces,edges,compatible) if len(pairs)>1 else initial
    if not allow_returns or mesh.metadata.get('_smartgrid_preserve_indexed_obj',False):return groups
    closed=closed_outward_faces(mesh)
    if not np.any(closed):return groups
    reserved=np.zeros(nfaces,bool);reserved[union([ids for _,ids in pairs]+[blocked])]=True
    # Edges across abrupt turns cannot grow a compatible exterior return.
    angular=np.einsum('ij,ij->i',raw[edges[:,0]],raw[edges[:,1]])>=LOCAL_DOT
    grow_edges=edges[angular]
    candidates=[];locator=None
    for group in groups:
        if cancel():raise InterruptedError('Cancelled')
        anchor,seed=group.anchor,group.ids
        side=exterior_side_candidates(mesh,anchor,seed,up)
        if not len(side):candidates.append(group);continue
        frame=adaptive_surface_basis(anchor,side,mesh,up);normal=frame[0]
        axis,sign=_resolve_face_map(up)[anchor]
        # Trust only unchanged outward winding on a closed component; keep
        # the existing named half-space even for a mixed closed/open mesh.
        ok=closed&~reserved&(mesh.area_faces>1e-12)&(raw@normal>=FRAME_DOT)&(raw[:,axis]*sign>1e-8)
        ok&=np.einsum('ij,ij->i',raw,field)>.999
        if not mesh.is_watertight:
            ok&=(mesh.triangles_center[:,axis]-mesh.bounds[:,axis].mean())*sign>=-1e-7
        available=np.flatnonzero(ok)
        if not len(available):candidates.append(group);continue
        visible_seed=visible_coverage_faces(mesh,[(anchor,seed)],up)
        if not len(visible_seed):candidates.append(group);continue
        allowed=ok.copy();allowed[visible_seed]=True
        nearby=np.setdiff1d(connected_allowed(nfaces,grow_edges,allowed,visible_seed),seed)
        if not len(nearby) or len(nearby)>MAX_ADDITIONS:candidates.append(group);continue
        # First whole-mesh hit; no nearest-distance-only or component-only claim.
        if locator is None:locator=FirstSurface(mesh)
        centers=mesh.triangles_center;visible=[]
        for i,fid in enumerate(nearby):
            if i%512==0 and cancel():raise InterruptedError('Cancelled')
            q=centers[fid];hit,actual=locator.hit(q-float(q@normal)*normal,normal,float(q@normal))
            if actual>=0 and np.linalg.norm(hit-q)<=max(1e-6,locator.radius*1e-8):visible.append(fid)
        if not visible:candidates.append(group);continue
        mask=np.zeros(nfaces,bool);mask[visible_seed]=True;mask[np.asarray(visible,dtype=np.intp)]=True
        added=np.setdiff1d(connected_allowed(nfaces,grow_edges,mask,visible_seed),seed)
        if not len(added):candidates.append(group);continue
        expanded=union([seed,added]);new_side=exterior_side_candidates(mesh,anchor,expanded,up)
        # Freeze the original compatible frame. Re-averaging newly added
        # triangles can shift the original face visibility/spacing, even
        # though every addition was compatible with that original frame.
        if not np.isin(added,new_side).all():candidates.append(group);continue
        expanded_group=Domain(anchor,group.sources,expanded,added,new_side,
                              tuple(np.asarray(x,float).copy() for x in frame))
        with frame_scope(mesh,domain_frames([expanded_group])):
            after=visible_coverage_faces(mesh,[(anchor,expanded)],up)
        if not np.isin(visible_seed,after).all() or not np.isin(added,after).all():
            candidates.append(group);continue
        reserved[added]=True
        candidates.append(expanded_group)
    return candidates


def changed(groups,pairs):
    return len(groups)!=len(pairs) or any(len(g.sources)>1 or len(g.added) for g in groups)


def domain_pairs(groups):return [(g.anchor,g.ids) for g in groups]


def accepted_pairs(routes):
    out=[]
    for r in routes:
        out.extend(getattr(r,'_v7522_domains',()))
    return out


def propagate_domains(original,merged):
    domains=accepted_pairs(original)
    if domains:merged._v7522_domains=domains
    frames=accepted_frames(original)
    if frames:merged._v7522_frames=frames
    return merged


def _report_choice(mode,groups,accepted,reason):
    info=[dict(anchor=g.anchor,regions=g.sources,faces=len(g.ids),added=len(g.added)) for g in groups]
    print(f'V7.5.0-preview.2.2 {mode} domains: accepted={accepted}; {reason}; {info}',flush=True)


def guarded_named_candidate(mesh,pairs,up,mode,pitch,h,excluded,reference,generate,extract,*,allow_returns=True,cancel=lambda:False):
    """One alternative domain plan; all original eligible witnesses retained."""
    if h<=0 or len(mesh.faces)>MAX_FACES:return reference
    from app.path.adaptive_refinement import exterior_normals, visible_coverage_faces
    from app.path.face_grid_coverage import estimate_coverage
    from app.path.surface_hybrid import compare_reports, lane_policy
    try:
        groups=plan_named_domains(mesh,pairs,up,excluded,allow_returns=allow_returns,cancel=cancel)
        if not changed(groups,pairs):return reference
        if cancel():raise InterruptedError('Cancelled')
        plan=domain_pairs(groups)
        original=visible_coverage_faces(mesh,pairs,up)
        with frame_scope(mesh,domain_frames(groups)):
            eligible=visible_coverage_faces(mesh,plan,up)
        if not np.isin(original,eligible).all():
            _report_choice(mode,groups,False,'eligible source faces lost');return reference
        if not len(original):return reference
        # On a single expanded region the frozen frame makes its accepted
        # original lane coordinates meaningful. Retain those stations and add
        # only metric-needed stations. A genuinely merged region gets a new
        # coordinated family. The global gate replaces nested full trials.
        old=extract(reference)
        mandatory={}
        for g in groups:
            if g.frame is not None and len(g.sources)==1:
                original_route=next((r for r in old if r.region_id==g.anchor),None)
                if original_route is not None:
                    mandatory[g.anchor]=np.unique([p.slice_position for p in original_route.passes])
        with frame_scope(mesh,domain_frames(groups)),lane_policy(mode,'candidate',mandatory=mandatory):
            candidate=generate(plan)
        new=extract(candidate)
        if not new or any(not r.passes for r in new):return reference
        field=exterior_normals(mesh)
        before=estimate_coverage(mesh,original,old,pitch,h,normal_field=field,return_sample_hits=True)
        after=estimate_coverage(mesh,original,new,pitch,h,normal_field=field,return_sample_hits=True)
        if not compare_reports(before,after):
            _report_choice(mode,groups,False,'reference coverage witnesses lost');return reference
        added=union([g.added for g in groups]);added=np.intersect1d(added,eligible)
        if len(added):
            recovered=estimate_coverage(mesh,added,new,pitch,h,normal_field=field)
            if recovered['percent']<=0:
                _report_choice(mode,groups,False,'no new gun-on footprint evidence');return reference
        # Independently check changed TCP edges against the complete source
        # geometry, using the existing nozzle clearance and motion guard.
        # Existing connector publication checks remain authoritative.
        from types import SimpleNamespace

        from app.path.generation_service import active_generation_profile
        from app.path.r5_conform_planner import NewMotionGuard
        profile=active_generation_profile();clearance=profile.nozzle_radius_mm if profile else 0.
        guard=NewMotionGuard(SimpleNamespace(passes=[p for r in old for p in r.passes],
            connections=[c for r in old for c in r.connections]),mesh,clearance)
        for r in new:
            for p in r.passes:
                if cancel():raise InterruptedError('Cancelled')
                state=getattr(p,'process_state',None)
                if state is not None and not state.gun_on:continue
                if not all(guard.clear(a,b) for a,b in zip(p.points[:-1],p.points[1:])):
                    _report_choice(mode,groups,False,'changed painting edge failed clearance');return reference
        # Keep original canonical names on the route and store added domain
        # masks separately for Standard/Factory coverage accounting.
        byname={g.anchor:g for g in groups}
        for r in new:
            g=byname[r.region_id];r._v7522_domains=[(g.anchor,g.ids.copy())]
            r._v7522_frames=domain_frames([g])
        _report_choice(mode,groups,True,'original sampled coverage retained')
        return candidate
    except (ValueError,TimeoutError) as exc:
        print(f'V7.5.0-preview.2.2 {mode}: reference retained ({exc})',flush=True)
        return reference


def plan_meshflow_groups(data,regions):
    """Only merge selected masks fitting one existing named directional mask.
    No automatic winding-independent expansion beyond the selected mask union.
    """
    from app.meshflow.region_manager import build_regions
    mesh=data.trimesh_mesh;n=len(mesh.faces)
    if n>MAX_FACES or len(regions)<2 or not all(getattr(r,'_meshflow_named_region',False) for r in regions):return regions
    lookup={r.region_id:r for r in regions}
    allowed={}
    def compatible(name,ids):
        if name not in allowed:
            full=build_regions(data,[name]);allowed[name]=full[0].face_indices if full else np.empty(0,np.intp)
        return bool(np.isin(ids,allowed[name]).all())
    groups=group_domains([(r.region_id,r.face_indices) for r in regions],n,np.asarray(mesh.face_adjacency),compatible)
    if len(groups)==len(regions):return regions
    out=[]
    for g in groups:
        r=copy(lookup[g.anchor]);r.face_indices=g.ids.copy()
        r.confidence_reasons=list(r.confidence_reasons)+['Compatible selected domain: '+', '.join(g.sources)]
        out.append(r)
    return out


def guarded_meshflow_candidate(data,regions,reference,pitch,h,generate,cancel=lambda:False):
    from app.path.face_grid_coverage import estimate_meshflow_coverage
    from app.path.region_partition import split_disconnected_regions
    from app.path.surface_hybrid import compare_reports
    if h<=0 or len(data.trimesh_mesh.faces)>MAX_FACES:return reference
    try:
        groups=plan_meshflow_groups(data,regions)
        # Preview.6A safely proposes separate islands only after legacy
        # compatible-domain grouping. The candidate is never mandatory.
        proposal,partition=split_disconnected_regions(data.trimesh_mesh,groups)
        if len(proposal)==len(regions) and len(groups)==len(regions):return reference
        if cancel():raise InterruptedError('Cancelled')
        candidate=generate(proposal)
        before=estimate_meshflow_coverage(data.trimesh_mesh,[reference],pitch,h,return_sample_hits=True)
        after=estimate_meshflow_coverage(data.trimesh_mesh,[candidate],pitch,h,return_sample_hits=True)
        if np.array_equal(before['face_ids'],after['face_ids']) and compare_reports(before,after):
            candidate._meshflow_diagnostics['v7522_unified_domains']=len(groups)
            candidate._meshflow_diagnostics['v756_partitioned_regions']=partition.proposed_regions
            candidate._meshflow_diagnostics['v756_split_sources']=list(partition.split_regions)
            print('V7.5 Preview.6A: verified unified/partitioned regional candidate',flush=True)
            return candidate
        print('V7.5 Preview.6A: original owned coverage retained',flush=True)
    except (ValueError,TimeoutError) as exc:
        print(f'V7.5 Preview.6A: reference retained ({exc})',flush=True)
    return reference
