"""Stable region frames. Selected-face location anchors the exterior sign.
Never switch to the opposite side solely to obtain more visible triangles.
Named-axis mapping is supplied by the host face mask, not guessed from names.
"""
from __future__ import annotations

import numpy as np

from .geometry import unit


def _region_mean_normal(region, mesh):
    ids=np.asarray(region.face_indices,dtype=int)
    if not len(ids): raise ValueError(f'Mesh Flow: {region.region_id}: empty selected region')
    if ids.min()<0 or ids.max()>=len(mesh.faces): raise ValueError('Mesh Flow: invalid selected face indices')
    explicit=getattr(region,'_meshflow_side_normal',None)
    if explicit is not None:return unit(explicit)
    areas=mesh.area_faces[ids]; normals=mesh.face_normals[ids]
    if areas.sum()<=0: raise ValueError('Mesh Flow: degenerate selected region')
    tensor=(normals*areas[:,None]).T@normals
    values,axes=np.linalg.eigh(tensor)
    if values[-1]<=0: raise ValueError('Mesh Flow: degenerate selected normal')
    n=axes[:,-1]
    # Optional explicit side vector for hosts that can supply one. Existing
    # SmartGrid callers need no changes. Never infer LEFT/RIGHT axis names.
    signed=np.einsum('ij,i->j',normals,areas)
    center=np.average(mesh.triangles_center[ids],axis=0,weights=areas)
    mid=mesh.bounds.mean(axis=0)
    extent=float(np.linalg.norm(mesh.extents))
    displacement=float((center-mid)@n)
    alignment=float(signed@n)/float(areas.sum())
    # For named sides, spatial location is more reliable than winding of an open
    # shell. Near-planar sheets have no positional sign, so preserve winding.
    named=str(region.region_id).upper() in {'TOP','BOTTOM','LEFT','RIGHT','FRONT','REAR','BACK'}
    if named and abs(displacement)>max(extent*.015,1e-6):
        if displacement<0: n=-n
    elif abs(alignment)>.10:
        if alignment<0: n=-n
    elif abs(displacement)>max(extent*.015,1e-6):
        if displacement<0:n=-n
    else:
        raise ValueError(f'Mesh Flow: {region.region_id}: exterior side ambiguous; select a coherent side or face region')
    if named and abs(n[np.argmax(np.abs(n))])>.90:
        axis=int(np.argmax(np.abs(n))); n=np.eye(3)[axis]*np.sign(n[axis])
    return unit(n)


def _pca_principal_axis(region, mesh):
    ids=np.asarray(region.face_indices,dtype=int)
    # Area-weighted second moments in bounded chunks: avoid allocating a
    # second full triangle/vertex cloud on multi-million-face inputs.
    weights=mesh.area_faces[ids]
    center=np.average(mesh.triangles_center[ids],axis=0,weights=weights)
    cov=np.zeros((3,3),float)
    for offset in range(0,len(ids),65536):
        sub=ids[offset:offset+65536]
        tri=mesh.vertices[mesh.faces[sub]]-center
        cov+=np.einsum('fvi,fvj,f->ij',tri,tri,weights[offset:offset+len(sub)]/3.,optimize=True)
    _, axes=np.linalg.eigh(cov)
    return axes[:,-1]


def frame_for_normal(region,mesh,n,user_direction=None):
    n=unit(n)
    d0=unit(user_direction) if user_direction is not None else _pca_principal_axis(region,mesh)
    d=d0-(d0@n)*n
    if np.linalg.norm(d)<1e-7:
        d0=np.eye(3)[np.argmin(np.abs(n))]; d=d0-(d0@n)*n
    d=unit(d)
    if user_direction is None and d[np.argmax(np.abs(d))]<0:d=-d
    return d,unit(np.cross(n,d))


def local_scan_frame(region,mesh,user_direction=None):
    return frame_for_normal(region,mesh,_region_mean_normal(region,mesh),user_direction)


def estimate_primary_direction(region,mesh,user_direction=None):
    return local_scan_frame(region,mesh,user_direction)[0]
