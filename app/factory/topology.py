"""Conservative auxiliary topology analysis. No source file/triangle changes.

Exact-coordinate repairs can establish a closed oriented candidate without
inventing surface geometry. Small simple planar boundary caps are diagnostic
only: they never upgrade an open source component to a verified solid.
"""
import numpy as np
import trimesh
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

from .boundary_repair import diagnose_near_seams, repair_exact_seams
from .topology_report import ComponentTopology, TopologyReport


def _check(cancelled):
    if cancelled(): raise InterruptedError('Mesh topology analysis cancelled')


def _edge_data(faces):
    edges = faces[:, [[0, 1], [1, 2], [2, 0]]].reshape(-1, 2)
    unique, inverse, counts = np.unique(np.sort(edges, axis=1), axis=0, return_inverse=True, return_counts=True)
    inverse = inverse.reshape(-1)
    order = np.argsort(inverse, kind='stable')
    return edges, unique, inverse, counts, order


def _component_groups(faces, manifold_only=False):
    _, _, inverse, counts, order = _edge_data(faces)
    if not len(order): return []
    # Include non-manifold edges in connectivity; never split away a defect.
    mask = inverse[order[:-1]] == inverse[order[1:]]
    if manifold_only: mask &= counts[inverse[order[:-1]]]==2
    left, right = order[:-1][mask]//3, order[1:][mask]//3
    graph = coo_matrix((np.ones(len(left), dtype=np.uint8), (left, right)), shape=(len(faces),)*2).tocsr()
    n, labels = connected_components(graph, directed=False)
    order = np.argsort(labels, kind='stable'); cuts = np.cumsum(np.bincount(labels, minlength=n))[:-1]
    return sorted(np.split(order, cuts), key=lambda x:int(x.min()))


def _vertex_fan_labels(faces):
    """Face-corner graph connected only through two-face edges."""
    edges, _, inverse, counts, order = _edge_data(faces)
    pairs=order[counts[inverse[order]]==2].reshape(-1,2)
    def corners(rows, endpoint):
        i,j=rows//3,rows%3
        return i*3+np.where(edges[rows,0]==endpoint,j,(j+1)%3)
    lo,hi=np.sort(edges[pairs[:,0]],axis=1).T
    a=np.concatenate([corners(pairs[:,0],lo),corners(pairs[:,0],hi)])
    b=np.concatenate([corners(pairs[:,1],lo),corners(pairs[:,1],hi)])
    graph=coo_matrix((np.ones(len(a),dtype=np.uint8),(a,b)),shape=(faces.size,)*2).tocsr()
    _,labels=connected_components(graph,directed=False)
    return labels


def _vertex_link_defects(faces):
    """Count disconnected vertex fans, including open manifold surfaces."""
    labels=_vertex_fan_labels(faces)
    links=np.unique(np.column_stack((faces.ravel(),labels)),axis=0)
    _,per_vertex=np.unique(links[:,0],return_counts=True)
    return int(np.count_nonzero(per_vertex!=1))


def _split_vertex_fans(vertices,faces):
    labels=_vertex_fan_labels(faces)
    links,inv=np.unique(np.column_stack((faces.ravel(),labels)),axis=0,return_inverse=True)
    count=len(links)-len(np.unique(faces))
    if not count: return vertices,faces,0
    return vertices[links[:,0]].copy(),inv.reshape(faces.shape),int(count)


def _separate_sheet_groups(faces, groups, cancelled):
    """Separate overloaded edges only if the remaining manifold adjacency
    uniquely assigns every incident face to a two-face sheet. A loose fin or
    ambiguous odd-incidence junction is retained as a defect. Geometric
    touching remains unresolved even after this connectivity repair.
    """
    result=[]; repaired=0
    for g in groups:
        _check(cancelled)
        local=faces[g]
        _,unique,_,counts,_=_edge_data(local)
        overloaded=unique[counts>2]
        if not len(overloaded): result.append(g); continue
        sheets=_component_groups(local,manifold_only=True)
        if len(sheets)<2: result.append(g); continue
        keys={tuple(e) for e in overloaded}
        good=True
        for sheet in sheets:
            _,edges,_,n,_=_edge_data(local[sheet])
            if np.any(n>2) or any(int(c)!=2 for e,c in zip(edges,n) if tuple(e) in keys):
                good=False; break
        if good:
            result.extend(g[sheet] for sheet in sheets); repaired+=len(overloaded)
        else: result.append(g)
    return sorted(result,key=lambda g:int(g.min())),repaired


def _boundary_clusters(vertices, faces):
    edges, unique, inverse, counts, _ = _edge_data(faces)
    boundary = unique[counts==1]
    if not len(boundary): return [], 0, int(np.count_nonzero(counts>2))
    ids, compact = np.unique(boundary,return_inverse=True); compact=compact.reshape(-1,2)
    graph = coo_matrix((np.ones(len(boundary),dtype=np.uint8),(compact[:,0],compact[:,1])),shape=(len(ids),)*2).tocsr()
    n, labels = connected_components(graph,directed=False)
    # Oriented boundary incidence is used for cap winding.
    oriented = edges[counts[inverse]==1]
    lookup = {tuple(sorted(map(int,e))):tuple(map(int,e)) for e in oriented}
    result=[]
    for k in range(n):
        es=boundary[labels[compact[:,0]]==k]
        vv, degree=np.unique(es,return_counts=True)
        diameter=float(np.linalg.norm(np.ptp(vertices[vv],axis=0)))
        result.append((es,vv,degree,diameter,lookup))
    return result, len(boundary), int(np.count_nonzero(counts>2))


def _small_caps(vertices,faces,clusters,limit,cancelled):
    """Only 3–32-corner, simple, tiny planar convex loops; no broad hole filling.

    An AABB obstruction screen is deliberately conservative. These caps are
    still inferred and used for diagnostic topology only, never definitive
    source containment. They are not added to paint or contact triangles.
    """
    triangles=vertices[faces]; tlo=triangles.min(axis=1); thi=triangles.max(axis=1)
    caps=[]; loops=0
    for es,ids,degree,diameter,lookup in clusters:
        _check(cancelled)
        if not 3<=len(ids)<=32 or len(es)!=len(ids) or np.any(degree!=2) or diameter>limit: continue
        # Follow the original oriented boundary; reverse it for cap faces.
        directed=[lookup[tuple(sorted(map(int,e)))] for e in es]
        forward={a:b for a,b in directed}
        if len(forward)!=len(ids) or len(set(forward.values()))!=len(ids): continue
        cycle=[int(ids.min())]
        for _ in range(len(ids)-1):
            nxt=forward.get(cycle[-1]);
            if nxt is None or nxt in cycle: break
            cycle.append(nxt)
        if len(cycle)!=len(ids) or forward.get(cycle[-1])!=cycle[0]: continue
        cycle=cycle[::-1]; p=vertices[cycle]
        n=np.cross(p[1]-p[0],p[2]-p[0]); norm=np.linalg.norm(n)
        if norm<=1e-15: continue
        n=n/norm; eps=max(1e-10,diameter*1e-8)
        if np.max(np.abs((p-p[0])@n))>eps: continue
        edge=np.roll(p,-1,axis=0)-p
        if np.any(np.cross(edge,np.roll(edge,-1,axis=0))@n<=eps**2): continue
        # Every non-edge vertex must lie on the interior side of each edge.
        # Local turning alone cannot reject self-intersecting star polygons.
        sides=np.cross(edge[:,None,:],p[None,:,:]-p[:,None,:])@n
        if np.any(sides < -eps**2): continue
        lo,hi=p.min(axis=0),p.max(axis=0)
        hit=np.all(tlo<=hi+eps,axis=1)&np.all(thi>=lo-eps,axis=1)
        shared=np.isin(faces,ids).any(axis=1)
        if np.any(hit&~shared): continue
        caps.extend([(cycle[0],cycle[i],cycle[i+1]) for i in range(1,len(cycle)-1)])
        loops+=1
    return np.array(caps,dtype=np.int64).reshape(-1,3),loops


def analyze_mesh(mesh, repair=True, cancelled=lambda:False):
    _check(cancelled)
    source_v=np.asarray(mesh.vertices,dtype=float); source_f=np.asarray(mesh.faces,dtype=np.int64)
    if (source_v.ndim!=2 or source_v.shape[1]!=3 or source_f.ndim!=2 or source_f.shape[1]!=3
            or not len(source_f) or not np.isfinite(source_v).all() or np.any(source_f<0) or np.any(source_f>=len(source_v))):
        raise ValueError('Invalid source mesh topology: expected finite indexed triangles')
    source_closed=bool(mesh.is_watertight); source_winding=bool(mesh.is_winding_consistent)
    v=source_v.copy(); f=source_f.copy(); source_ids=np.arange(len(f),dtype=np.int64)
    merged=duplicates=degenerate=rewound=seams=sheet_edges=fan_splits=0
    preserve_indexed=bool(mesh.metadata.get('_smartgrid_preserve_indexed_obj',False))
    # Do not merge, reorient, cap or otherwise reconstruct an explicitly
    # indexed closed OBJ. Geometric coincidence is still an ambiguity, not
    # evidence of a verified solid. Keep its actual signed shell orientation.
    repair_geometry=repair and not preserve_indexed
    if repair_geometry:
        v,inverse=np.unique(v,axis=0,return_inverse=True); f=inverse.reshape(-1)[f]; merged=len(source_v)-len(v)
        tri=v[f]; cross=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]); keep=np.any(cross!=0.,axis=1)
        degenerate=int(np.count_nonzero(~keep)); f=f[keep]; source_ids=source_ids[keep]
        _,ids=np.unique(np.sort(f,axis=1),axis=0,return_index=True)
        duplicates=len(f)-len(ids); ids=np.sort(ids); f=f[ids]; source_ids=source_ids[ids]
        if len(f): f,source_ids,seams=repair_exact_seams(v,f,source_ids,cancelled)
    _check(cancelled)
    diag=float(np.linalg.norm(np.ptp(source_v,axis=0))); cap_limit=min(1.,diag*.001)
    near_pairs,near_gap=diagnose_near_seams(v,f,min(.05,diag*1e-4),cancelled) if repair else (0,0.)
    groups=_component_groups(f); components=[]
    if repair_geometry: groups,sheet_edges=_separate_sheet_groups(f,groups,cancelled)
    # Edge-disconnected components sharing vertices cannot be assumed to be separate manifold solids.
    used=[np.unique(f[g]) for g in groups]
    shared_count=np.bincount(np.concatenate(used),minlength=len(v)) if used else np.zeros(len(v),dtype=int)
    coincident=np.zeros(len(v),dtype=bool)
    if preserve_indexed:
        referenced=np.unique(f)
        _, inverse, counts=np.unique(v[referenced],axis=0,return_inverse=True,return_counts=True)
        coincident[referenced]=counts[inverse.reshape(-1)]>1
    total_area=float(np.sum(mesh.area_faces))
    for index,(g,vids) in enumerate(zip(groups,used),1):
        _check(cancelled)
        cv=v[vids].copy(); cf=np.searchsorted(vids,f[g]); provenance=source_ids[g].copy(); orig_count=len(np.unique(provenance))
        c=trimesh.Trimesh(vertices=cv,faces=cf,process=False); notes=[]
        cluster,boundary,nonmanifold=_boundary_clusters(cv,cf)
        singular=int(np.count_nonzero(shared_count[vids]>1)); original_boundary=boundary
        local_defects=0
        if cluster:
            simple=[x for x in cluster if len(x[0])==len(x[1]) and np.all(x[2]==2)]
            notes.append(f"Source boundary clusters: {len(cluster)}; simple cycles: {len(simple)}; "
                         f"branched/ambiguous: {len(cluster)-len(simple)}; "
                         f"cycles exceeding diagnostic cap diameter: {sum(x[3]>cap_limit for x in simple)}")
        if singular:
            notes.append(f"{singular} vertex contacts with other edge-connected components; "
                         "component-local copies already separate their connectivity, but geometric touching remains ambiguous")
        if preserve_indexed:
            # Count distinct vertex identities at coincident coordinates, even
            # within a single edge-connected component. Do not weld them.
            contacts=int(np.count_nonzero(coincident[vids]))
            if contacts:
                singular=int(np.count_nonzero((shared_count[vids]>1)|coincident[vids]))
                notes.append(f'{contacts} indexed vertices at repeated geometric coordinates; '
                             'connectivity retained; geometric coincidence remains ambiguous')
        if nonmanifold:
            notes.append(f"{nonmanifold} edges with more than two incident faces; "
                         "automatic edge splitting would require an ambiguous sheet assignment and is not applied")
        if not nonmanifold:
            defects=_vertex_link_defects(cf)
            local_defects=defects
            singular+=defects
            if repair_geometry and defects:
                cv,cf,splits=_split_vertex_fans(cv,cf); fan_splits+=splits
                c=trimesh.Trimesh(vertices=cv,faces=cf,process=False)
                cluster,boundary,nonmanifold=_boundary_clusters(cv,cf)
                notes.append(f'{splits} independent vertex fan index split(s); exact coordinates retained; geometric touching remains ambiguous')
        if repair_geometry and not nonmanifold and not c.is_winding_consistent:
            trimesh.repair.fix_winding(c); rewound+=1
            cf=np.asarray(c.faces).copy(); cluster,boundary,nonmanifold=_boundary_clusters(cv,cf)
        caps=loops=0
        if repair_geometry and orig_count>=3 and boundary and not nonmanifold and not singular and c.is_winding_consistent and cap_limit>0:
            new,loops=_small_caps(cv,cf,cluster,cap_limit,cancelled)
            if len(new):
                trial=np.vstack((cf,new)); tc=trimesh.Trimesh(vertices=cv,faces=trial,process=False)
                tcluster,tboundary,tnonmanifold=_boundary_clusters(cv,trial)
                if tboundary<boundary and not tnonmanifold and tc.is_winding_consistent:
                    cf=trial; c=tc; cluster,boundary,nonmanifold=tcluster,tboundary,tnonmanifold; caps=len(new)
                    provenance=np.concatenate([provenance,np.full(caps,-1,dtype=np.int64)])
                    if not boundary: singular+=_vertex_link_defects(cf)
                    notes.append(f'{caps} inferred triangle(s) in auxiliary copy; source had {original_boundary} boundary edges; not a verified source solid')
                else: loops=0
        winding=bool(c.is_winding_consistent)
        volume=None
        if (not boundary and not nonmanifold and winding
                and (not singular or (preserve_indexed and not local_defects))):
            tri=cv[cf]-cv.mean(axis=0)
            vol=float(np.einsum('ij,ij->i',tri[:,0],np.cross(tri[:,1],tri[:,2])).sum()/6.)
            scale=float(np.linalg.norm(np.ptp(cv,axis=0)))
            floor=max(1e-15,np.finfo(float).eps*scale**3*32.)
            if repair_geometry and vol < -floor:
                cf=cf[:,[0,2,1]].copy(); vol=-vol; rewound+=1
            if vol>floor: volume=vol
            elif preserve_indexed and vol < -floor:
                volume=vol
                notes.append('Negative signed shell volume preserved; cavity containment not certified')
            else: notes.append('No positive enclosed volume established')
        area=float(c.area)
        # Tiny disconnected pieces are retained in source collision checks.
        # A fragment is never discarded as a repair; the reviewer may scope
        # containment to the fixture when all its bounding boxes are disjoint.
        fragment=(orig_count<=4 and boundary>0 and nonmanifold==0 and not singular
                  and area<=max(1e-12,total_area*1e-5)
                  and float(np.linalg.norm(np.ptp(cv,axis=0)))<=max(1e-9,diag*.01))
        cv.setflags(write=False); cf=np.ascontiguousarray(cf); cf.setflags(write=False); provenance.setflags(write=False)
        components.append(ComponentTopology(index,cv,cf,orig_count,boundary,nonmanifold,singular,winding,volume,caps,loops,
                           max((x[3] for x in cluster),default=0.),area,fragment,tuple(notes),provenance))
    _check(cancelled)
    notes=(f'Small-hole diagnostic cap limit: {cap_limit:.4g} mm; simple planar convex loops of 3–32 corners only.',
           'No vertex movement, global remeshing, convex-hull replacement or large-hole filling. Exact seam retriangulation only. '
           'Closed components pass edge/vertex-link, winding and signed-volume checks; global self-intersection is not exhaustively established.')
    if preserve_indexed:
        notes+=('Indexed OBJ connectivity and signed orientation preserved; automatic geometric repairs bypassed for this closed source. '
                'Coincident coordinates and negative shells remain unresolved for solid containment.',)
    return TopologyReport(bool(repair),len(source_f),len(source_v),merged,duplicates,degenerate,rewound,tuple(components),source_closed,source_winding,notes,seams,sheet_edges,fan_splits,near_pairs,near_gap)
