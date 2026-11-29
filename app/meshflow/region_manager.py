"""Mesh Flow-only named-side classification, independent of triangle winding.
Named sides select bounding-box directions in SmartGrid. Directly supplied
MeshFlowRegion face masks remain authoritative in core_generator.
"""
from __future__ import annotations
import numpy as np
from app.mesh.preprocessor import MeshData
from app.mesh import regions as _host_regions
from app.meshflow.open_decisions import OpenDecisionBlocked,RegionBoundaryPolicy
from app.path.path_model import MeshFlowRegion,RegionConfidence


def side_vectors(up_axis):
    """Reuse host direction mapping if present; fallback matches the supplied
    SmartGrid source snapshot exactly (not an automotive semantic convention).
    """
    if isinstance(up_axis,str):
        up_axis={'X':0,'Y':1,'Z':2}.get(up_axis.upper(),-1)
    if up_axis not in (0,1,2):raise ValueError('Mesh Flow: invalid SmartGrid up_axis')
    helper=getattr(_host_regions,'_region_vectors',None)
    if callable(helper):return helper(int(up_axis))
    up,fwd,right=np.eye(3)[[up_axis,(up_axis+1)%3,(up_axis+2)%3]]
    return {'TOP':up,'BOTTOM':-up,'FRONT':fwd,'REAR':-fwd,'RIGHT':right,'LEFT':-right}


def build_regions(mesh_data:MeshData,selected_region_ids:list[str],
                  boundary_policy:RegionBoundaryPolicy=RegionBoundaryPolicy.EXPLICIT_FACE_SELECTION,
                  classification_threshold:float=.42)->list[MeshFlowRegion]:
    if boundary_policy is not RegionBoundaryPolicy.EXPLICIT_FACE_SELECTION:
        raise OpenDecisionBlocked(2,f'region boundary policy {boundary_policy.value!r} not implemented')
    if not np.isfinite(classification_threshold) or not 0<=classification_threshold<=1:
        raise ValueError('Mesh Flow: invalid region classification threshold')
    mesh=mesh_data.trimesh_mesh
    mapping=side_vectors(mesh_data.up_axis)
    normals=np.abs(np.asarray(mesh.face_normals,float)); centers=np.asarray(mesh.triangles_center,float)
    half=np.asarray(mesh.extents,float)*.5; mid=mesh.bounds.mean(axis=0)
    # Named regions are directional workspaces, not arbitrary triangle masks.
    # A face must have sufficient unsigned projected normal and lie in the
    # selected side half-space. First-hit visibility removes rear layers.
    # Curved adjacent regions can overlap; final coating coverage is unverified.
    output=[]
    for name in dict.fromkeys(selected_region_ids):
        key=str(name).upper()
        if key not in mapping:
            # Non-standard/custom names retain the host mask without widening.
            classify=getattr(_host_regions,'classify_regions_with_confidence',None)
            if not callable(classify):raise ValueError(f'Mesh Flow: unsupported custom region {name!r}')
            faces,scores=classify(mesh_data,classification_threshold); ids=np.asarray(faces.get(name,[]),dtype=int)
            output.append(MeshFlowRegion(region_id=name,face_indices=ids,
                confidence=RegionConfidence.FLAGGED if len(ids) else RegionConfidence.REJECTED,
                confidence_reasons=['custom host face mask retained']));continue
        n=np.asarray(mapping[key],float);axis=int(np.argmax(np.abs(n)));sign=float(np.sign(n[axis]))
        # Directional half-space blocks far/opposite-side targets seen through
        # openings. Small tolerance prevents a seam at the centre plane. Very
        # thin sheets remain selectable from either side, by explicit direction.
        margin=max(1e-6,half[axis]*.04)
        spatial=(centers[:,axis]-mid[axis])*sign>=-margin
        eligible=spatial&(normals[:,axis]>=max(.25,classification_threshold))
        ids=np.flatnonzero(eligible)
        region=MeshFlowRegion(region_id=name,face_indices=ids,
            confidence=RegionConfidence.FLAGGED if len(ids) else RegionConfidence.REJECTED,
            confidence_reasons=[f'V3 named bounding-box side {key}; winding-independent candidate mask; first-visible geometry checked during planning',
                                f'{len(ids)} candidate faces; selected-side half-space; overlap at curved region boundaries requires coverage review'])
        region._meshflow_side_normal=n
        region._meshflow_named_region=True
        region._meshflow_side_floor=float(mid@n-margin)
        output.append(region)
    # Resolve competing named-side ownership over the selected set only.
    # Preserve custom masks; never widen explicit triangle selection.
    # Score by projected normal and signed spatial location; stable canonical
    # tie break independent of UI selection order. This is geometric ownership,
    # not calibrated deposition overlap control.
    named=[r for r in output if getattr(r,'_meshflow_named_region',False)]
    if len(named)>1:
        best=np.full(len(mesh.faces),-np.inf); owner=np.full(len(mesh.faces),-1,int)
        for k,r in sorted(enumerate(named),key=lambda t:str(t[1].region_id).upper()):
            ids=r.face_indices; n=r._meshflow_side_normal; axis=int(np.argmax(np.abs(n)))
            position=np.clip((centers[ids]-mid)@n/max(half[axis],1e-9),-1.,1.)
            score=.75*normals[ids,axis]+.25*position
            better=score>best[ids]+1e-12
            best[ids[better]]=score[better];owner[ids[better]]=k
        for k,r in enumerate(named):
            old=len(r.face_indices);r.face_indices=np.flatnonzero(owner==k)
            r._meshflow_exclusive_ownership=True
            r.confidence_reasons.append(f'V4 exclusive ownership: {old} candidates -> {len(r.face_indices)} owned faces')
            if not len(r.face_indices):r.confidence=RegionConfidence.REJECTED
        # Empty overlapping named regions are redundant, not paintable groups.
        # Do not silently hide wholly empty user selection.
        if any(len(r.face_indices) for r in output):
            output=[r for r in output if len(r.face_indices) or not getattr(r,'_meshflow_named_region',False)]
    return output
