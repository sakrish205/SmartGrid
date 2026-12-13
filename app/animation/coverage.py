"""Bounded, independent geometric footprint preview (not official coverage)."""
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp

BARY=np.array([[1/3,1/3,1/3],[.8,.1,.1],[.1,.8,.1],[.1,.1,.8],[.45,.45,.1],[.45,.1,.45],[.1,.45,.45]])


def first_hits(mesh, transform, states, timeline, owner, budget=2_000_000, *, unsigned=True, sided=False, cancel=lambda:False, face_only=False, optimized=False, partial=None, metrics=None):
    # Use only previously credited candidate faces, so no new coverage authorization.
    ids=np.flatnonzero(np.asarray(states)>=2)
    if len(ids)*7>budget: raise ValueError('Surface preview sample budget exceeded')
    r,t=transform[:3,:3],transform[:3,3]
    local_xyz=np.einsum('ij,fjk->fik',BARY,mesh.triangles[ids]).reshape(-1,3)
    xyz=local_xyz@r.T+t
    def check():
        if cancel(): raise InterruptedError('Preparation cancelled')
    check()
    hits=np.full((2,len(xyz)),np.inf)
    face_hits=np.full((2,len(ids)),np.inf) if face_only else None
    def result(): return (ids,hits.reshape(2,-1,7)) if sided else (ids,hits.min(axis=0).reshape(-1,7))
    if not len(xyz): return result()
    from .occlusion import SurfaceLocator
    locator=SurfaceLocator(mesh); rays=0
    if optimized and hasattr(locator, "reuse_outputs"): locator.reuse_outputs()
    previous_pose=None
    skipped=0
    def finish(reason=None):
        if metrics is not None: metrics.update(rays=rays, candidates=candidates, queries=queries, duplicate_poses=skipped)
        if reason:
            if partial is None: raise ValueError(reason)
            partial.append(reason)
        return result()
    normals=np.asarray(mesh.face_normals)[ids]@r.T
    tree=cKDTree(xyz); queries=0; candidates=0
    for seg,start in zip(timeline.segments,timeline.starts):
        if not seg.on or seg.owner!=owner or seg.standoff<=0: continue
        allowed=None if seg.face_ids is None else np.isin(ids,seg.face_ids)
        q=seg.points+seg.standoff*seg.matrices[:,:,2]
        elapsed=float(start)
        for j,(a,b) in enumerate(zip(q[:-1],q[1:])):
            dt=np.linalg.norm(seg.points[j+1]-seg.points[j])/seg.speed
            if dt<=1e-12: continue
            rotations=Rotation.from_matrix(seg.matrices[j:j+2])
            angular=(rotations[0].inv()*rotations[1]).magnitude()
            bound=np.linalg.norm(seg.points[j+1]-seg.points[j])+seg.standoff*angular
            count=max(1,int(np.ceil(bound/(seg.width/12))))
            queries+=count+1
            if queries>budget: return finish('Surface preview track budget exceeded')
            fractions=np.linspace(0,1,count+1)
            axes=Slerp([0.,1.],rotations)(fractions).as_matrix()[:,:,2]
            for u,axis in zip(fractions,axes):
                check()
                target=seg.points[j]+u*(seg.points[j+1]-seg.points[j])+seg.standoff*axis
                if optimized:
                    pose=(target.tobytes(), axis.tobytes(), (seg.points[j]+u*(seg.points[j+1]-seg.points[j])).tobytes(), seg.width, seg.standoff, id(seg.face_ids))
                    if pose==previous_pose:
                        skipped+=1; continue
                    previous_pose=pose
                aim=-axis
                ix=np.asarray(tree.query_ball_point(target,seg.width/2),dtype=np.int64)
                candidates+=len(ix)
                if candidates>20*budget: return finish('Surface preview neighborhood budget exceeded')
                if len(ix):
                    alignment=np.einsum('ij,j->i',normals[ix//7],aim) if optimized else normals[ix//7]@aim
                    if optimized:
                        near=np.abs(np.abs(alignment)-.5)<1e-12
                        if np.any(near): alignment[near]=normals[ix[near]//7]@aim
                    good=(np.abs(alignment) if unsigned else alignment)>.5
                    if allowed is not None: good &= allowed[ix//7]
                    ix=ix[good]
                    tcp=seg.points[j]+u*(seg.points[j+1]-seg.points[j])
                    tcp_local=(tcp-t)@r
                    sides=(np.einsum('ij,ij->i',normals[ix//7],tcp-xyz[ix])<0).astype(np.int8)
                    pending=~np.isfinite(hits[sides,ix] if face_hits is None else face_hits[sides,ix//7])
                    for k,side in zip(ix[pending],sides[pending]):
                        if face_hits is not None and np.isfinite(face_hits[side,k//7]): continue
                        if rays%256==0: check()
                        if rays>=budget: return finish('Surface visibility ray budget exceeded')
                        rays+=1
                        if locator.visible(tcp_local,local_xyz[k],ids[k//7]):
                            hits[side,k]=elapsed+u*dt
                            if face_hits is not None: face_hits[side,k//7]=hits[side,k]
            elapsed+=dt
    return finish()
