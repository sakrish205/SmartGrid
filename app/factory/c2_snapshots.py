"""Detach review/mount workers from live geometry and renderer objects."""
from dataclasses import fields, is_dataclass, replace
from types import SimpleNamespace

import numpy as np

from .c1_state import geometry_key, immutable_array


def detached(value):
    if isinstance(value,np.ndarray): return immutable_array(value)
    if is_dataclass(value) and not isinstance(value,type): return replace(value,**{f.name:detached(getattr(value,f.name)) for f in fields(value) if f.init})
    if isinstance(value,tuple): return tuple(detached(x) for x in value)
    if isinstance(value,list): return [detached(x) for x in value]
    if isinstance(value,set): return set(detached(x) for x in value)
    if isinstance(value,dict): return {k:detached(v) for k,v in value.items()}
    if value is None or isinstance(value,(str,int,float,bool,bytes,np.generic)): return value
    from enum import Enum
    if isinstance(value,Enum): return value
    raise TypeError(f'Unsupported worker field: {type(value).__name__}')


def copy_models(models):
    import trimesh
    geometries={}; fixtures={}; output=[]
    for m in models:
        g=m.geometry; gid=id(g)
        if gid not in geometries:
            mesh=getattr(g,'trimesh_mesh',None)
            data={name:detached(getattr(g,name)) for name in ('source_path','up_axis','bbox_min','bbox_max','bbox_center','bbox_extents','face_normals','face_centroids','topology_report') if hasattr(g,name)}
            if mesh is not None:
                # Native engines own private writable mesh caches; no live mesh or VTK actor is shared.
                copy=trimesh.Trimesh(vertices=np.array(mesh.vertices,copy=True),faces=np.array(mesh.faces,copy=True),process=False)
                copy.metadata['_smartgrid_preserve_indexed_obj']=bool(mesh.metadata.get('_smartgrid_preserve_indexed_obj',False))
                data['trimesh_mesh']=copy
            new=SimpleNamespace(**data)
            if geometry_key(new)!=geometry_key(g): raise ValueError('Worker source snapshot differs from live indexed geometry')
            geometries[gid]=new
        if id(m.fixture) not in fixtures: fixtures[id(m.fixture)]=detached(m.fixture)
        output.append(replace(m,geometry=geometries[gid],transform=immutable_array(m.transform),settings=detached(m.settings),regions=set(m.regions),fixture=fixtures[id(m.fixture)]))
    return tuple(output)


def rebind_mount(workspace,result):
    proposed,transforms,plan=result
    output=[]
    for candidate in proposed:
        live=workspace.get(candidate.model_id)
        if geometry_key(live.geometry)!=geometry_key(candidate.geometry): raise ValueError('Mount snapshot source changed')
        output.append(replace(candidate,geometry=live.geometry))
    return tuple(output),transforms,plan
