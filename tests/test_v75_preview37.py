import numpy as np
import trimesh

from app.meshflow.local_recovery import patch_windows
from app.meshflow.recovery_topology import missed_components, topology_windows


def test_disconnected_projected_patches_are_separate():
    a = trimesh.Trimesh(vertices=[[0,0,0],[2,0,0],[0,2,0]], faces=[[0,1,2]], process=False)
    b = a.copy(); b.apply_translation([0,1,5])
    mesh = trimesh.util.concatenate([a,b]); ids=np.arange(2)
    points=mesh.triangles_center; w=mesh.area_faces; d=np.array([1,0,0]); s=np.array([0,1,0])
    assert len(patch_windows(points,w,d,s,10)) == 1
    assert len(topology_windows(mesh,ids,points,w,d,s,10)) == 2


def test_components_match_independent_graph_walk():
    mesh=trimesh.creation.icosphere(subdivisions=2)
    ids=np.random.default_rng(42).choice(len(mesh.faces),200,replace=False)
    labels=missed_components(mesh,ids)
    neighbors={int(i):set() for i in ids}
    for a,b in mesh.face_adjacency:
        if a in neighbors and b in neighbors:
            neighbors[a].add(b); neighbors[b].add(a)
    for i,a in enumerate(ids):
        seen={a}; stack=[a]
        while stack:
            for b in neighbors[stack.pop()]-seen:
                seen.add(b); stack.append(b)
        assert seen==set(ids[labels==labels[i]])
