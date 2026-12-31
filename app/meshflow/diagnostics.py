"""Viewer diagnostics. Sampled geometric reach is NOT coating coverage."""
from dataclasses import asdict, dataclass, field

import numpy as np


@dataclass
class GenerationDiagnostics:
    region:str
    triangles:int
    selected_triangles:int
    requested_pitch:float
    standoff:float
    actual_pitch:float=0.
    selection_policy:str='explicit_face_mask'
    sequence_policy:str='serpentine'
    direct_air_distance_baseline:float=0.
    direct_air_distance_selected:float=0.
    numeric_seams_merged:int=0
    normal:list=field(default_factory=list)
    direction:list=field(default_factory=list)
    candidate_lanes:int=0
    visible_lanes:int=0
    empty_lanes:int=0
    visible_intervals:int=0
    rejected_intervals:int=0
    rejection_examples:list=field(default_factory=list)
    fit_tolerance:float=0.
    clearance:float=0.
    paint_passes:int=0
    paint_waypoints:int=0
    connectors:int=0
    connector_waypoints:int=0
    paint_distance:float=0.
    air_distance:float=0.
    sampled_reach:dict=field(default_factory=dict)
    timings:dict=field(default_factory=dict)
    def as_dict(self):return asdict(self)


def estimate_sampled_reach(mesh,ids,passes,n,d,s,pitch,geom):
    """Area-weighted centroid sample projected onto planned strokes. The first
    hit must be the sample's surface, and its distance to a projected lane
    must be <= pitch/2. Occluded and unrepresented samples remain in denominator.
    Does not model a real spray footprint, paint thickness, or incidence.
    """
    weights=mesh.area_faces[ids];total=weights.sum()
    if total<=0:return {'status':'unavailable'}
    count=min(128,len(ids));cum=np.cumsum(weights)
    samples=np.searchsorted(cum,(np.arange(count)+.5)*total/count).clip(0,len(ids)-1)
    selected=np.zeros(len(mesh.faces),dtype=bool);selected[ids]=True;faces=ids[samples];centers=mesh.triangles_center[faces]
    segments=np.concatenate([np.stack([p.points[:-1],p.points[1:]],axis=1) for p in passes])
    a=np.stack([segments[:,0]@d,segments[:,0]@s],axis=1);b=np.stack([segments[:,1]@d,segments[:,1]@s],axis=1)
    v=b-a;vv=np.sum(v*v,axis=1);visible=reach=0;top=geom.upper_bound(n)+1.
    # Area-weighted sampling may select the same triangle repeatedly.
    # Preserve its multiplicity in the denominator, but reuse identical rays.
    hits={}
    for face,p in zip(faces,centers):
        h=top-p@n
        key=int(face)
        if key not in hits:hits[key]=geom.first_hit(p+n*h,-n)
        hit=hits[key]
        if hit is None or not selected[hit[1]] or abs(hit[0]-h)>geom.eps*20:continue
        visible+=1
        q=np.array([p@d,p@s]);f=np.clip(np.divide(np.sum((q-a)*v,axis=1),vv,out=np.zeros_like(vv),where=vv>0),0,1)
        dist=np.linalg.norm(q-a-f[:,None]*v,axis=1)
        if np.any(dist<=pitch*.5+geom.eps):reach+=1
    return {'status':'sampled_projection_only','samples':int(count),'visible_fraction':visible/count,
            'projected_lane_reach_fraction':reach/count,
            'projected_reach_of_visible_samples':reach/visible if visible else None,
            'not_coating_coverage':True}
