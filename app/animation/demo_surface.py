"""Bounded, approximate demo painting. Never used by coverage or robot exports."""
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp


def sample_poses(seg):
    """Sample a whole pass by translation + projected rotation travel, not each edge."""
    lengths = np.linalg.norm(np.diff(seg.points, axis=0), axis=1)
    rot = Rotation.from_matrix(seg.matrices)
    angles = (rot[:-1].inv() * rot[1:]).magnitude()
    metric = lengths + seg.standoff * angles
    keep = lengths > 1e-9
    # Zero-length edges have no playback time. Keep their endpoints on adjacent edges.
    indices = np.flatnonzero(keep)
    if not len(indices):
        return
    metric = metric[indices]
    ends = np.cumsum(metric)
    time_start = np.r_[0., np.cumsum(np.where(keep, lengths, 0.))[:-1]] / seg.speed
    count = max(1, int(np.ceil(ends[-1] / (seg.width / 3.))))
    if count > 200_000:
        raise ValueError('Demo pose limit exceeded')
    for d in np.linspace(0., ends[-1], count + 1):
        k = min(int(np.searchsorted(ends, d, side='right')), len(indices)-1)
        j = indices[k]
        u = float(np.clip((d - (ends[k-1] if k else 0.)) / metric[k], 0., 1.))
        p = seg.points[j] + u * (seg.points[j+1] - seg.points[j])
        matrix = Slerp([0., 1.], rot[j:j+2])([u]).as_matrix()[0]
        yield p, matrix, time_start[j] + u * lengths[j] / seg.speed


def demo_first_hits(mesh, transform, states, timeline, owner, *, unsigned=False,
                    cancel=lambda: False, metrics=None, warnings=None):
    """One centre per face; at most nine actual first-hit rays per spray pose.

    In each footprint bin, use a representative first intersection and a local
    tangent-plane approximation. Unresolved/occluded bins are not painted.
    This is deliberately conservative and approximate on folded surfaces.
    """
    from .occlusion import SurfaceLocator
    ids = np.flatnonzero(np.asarray(states) >= 2)
    times = np.full((2, len(ids)), np.inf)
    def check():
        if cancel():
            raise InterruptedError('Preparation cancelled')
    def finish():
        if metrics is not None:
            metrics.update(poses=poses, rays=rays, candidates=candidates,
                           painted_sides=int(np.isfinite(times).sum()))
        # Preserve the established FaceColours (side, face, seven slots) API.
        out = np.full((2, len(ids), 7), np.inf)
        out[:, :, 0] = times
        return ids, out
    poses = rays = candidates = 0
    check()
    if not len(ids):
        return finish()
    triangles = np.asarray(mesh.triangles)
    if np.asarray(states).shape != (len(triangles),):
        raise ValueError('Invalid demo face states')
    normals_all = np.asarray(mesh.face_normals, dtype=float)
    centres = triangles[ids].mean(axis=1)
    normals = normals_all[ids]
    tree = cKDTree(centres)
    # Only the new curvature allowance needs topological evidence. Compute
    # shared-edge components once; disconnected layers never gain this allowance.
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    adjacency = getattr(mesh, 'face_adjacency', None)
    if adjacency is None:
        faces = np.asarray(mesh.faces, dtype=np.int64)
        edges = np.sort(faces[:, [[0,1],[1,2],[2,0]]].reshape(-1,2),axis=1)
        owners = np.repeat(np.arange(len(faces)),3)
        order = np.lexsort((edges[:,1],edges[:,0]))
        shared = np.all(edges[order[1:]]==edges[order[:-1]],axis=1)
        adjacency = np.column_stack((owners[order[:-1][shared]],owners[order[1:][shared]]))
    adjacency = np.asarray(adjacency,dtype=np.int64).reshape(-1,2)
    graph = coo_matrix((np.ones(len(adjacency),dtype=np.int8),(adjacency[:,0],adjacency[:,1])),shape=(len(triangles),len(triangles))).tocsr()
    _, components = connected_components(graph,directed=False)
    # Restrict propagation to actual shared edges, not mere component membership.
    graph = graph.maximum(graph.T).tocsr()
    locator = SurfaceLocator(mesh)
    locator.reuse_outputs()
    r, t = transform[:3,:3], transform[:3,3]
    for seg, start in zip(timeline.segments, timeline.starts):
        if not seg.on or seg.owner != owner or seg.standoff <= 0:
            continue
        allowed = None if seg.face_ids is None else np.isin(ids, seg.face_ids)
        previous = None
        for world, matrix, elapsed in sample_poses(seg):
            check()
            poses += 1
            if poses > 200_000:
                if warnings is not None:
                    warnings.append('Demo pose limit reached; verified painting retained')
                return finish()
            tcp = (world-t) @ r
            basis = r.T @ matrix
            axis = basis[:,2]
            target = tcp + seg.standoff * axis
            q0 = target if previous is None else previous
            previous = target.copy()
            d = target-q0
            ix = np.asarray(tree.query_ball_point((target+q0)/2, seg.width/2+np.linalg.norm(d)/2), dtype=np.int64)
            if len(ix):
                u = np.clip(((centres[ix]-q0)@d)/max(float(d@d),1e-12),0.,1.)
                ix = ix[np.linalg.norm(centres[ix]-q0-u[:,None]*d,axis=1)<=seg.width/2]
            candidates += len(ix)
            if not len(ix):
                continue
            delta = centres[ix]-tcp
            depth = delta @ axis
            alignment = normals[ix] @ (-axis)
            side = (np.einsum('ij,ij->i', normals[ix], -delta) < 0).astype(np.int8)
            good = ((np.abs(alignment) if unsigned else alignment) > .5) & (depth > locator.tol)
            if allowed is not None:
                good &= allowed[ix]
            # Previously painted faces still provide local support at this pose.
            if np.isfinite(times[side[good], ix[good]]).all():
                continue
            ix, side, depth = ix[good], side[good], depth[good]
            if not len(ix):
                continue
            # Bin the perspective-projected footprint, preserving nozzle ray direction.
            uv = ((centres[ix]-tcp) @ basis[:,:2]) * (seg.standoff/depth[:,None])
            bins = np.clip(np.floor((uv/(seg.width/2)+1.)*1.5),0,2).astype(int)
            codes = bins[:,0]*3 + bins[:,1]
            seeds = np.zeros(len(ix), dtype=bool)
            blocked = np.zeros(len(ix), dtype=bool)
            for code in np.unique(codes):
                members = np.flatnonzero(codes == code)
                # Frontmost candidate is a conservative representative for the bin.
                representative = ix[members[np.argmin(depth[members])]]
                rays += 1
                hit = locator.first_hit(tcp, centres[representative])
                if hit is None:
                    continue
                point, face = hit
                n = normals_all[face]
                group = ix[members]
                blocked[members] = components[ids[group]] != components[face]
                offset = centres[group]-point
                # Compare to the mean of the two local normals. On a smooth
                # curved patch the chord is approximately perpendicular to
                # this mean, unlike the single tangent plane in preview.5.
                dot = normals[group] @ n
                similarity = np.abs(dot)
                aligned = normals[group] * np.where(dot < 0., -1., 1.)[:,None]
                mean = aligned + n
                mean /= np.maximum(np.linalg.norm(mean,axis=1)[:,None],1e-12)
                slack = np.minimum(.5, .25*np.linalg.norm(offset,axis=1)*np.sqrt(np.maximum(0.,1.-similarity**2)))
                tolerance = max(locator.tol*4,.025)+slack
                residual = np.abs(np.einsum('ij,ij->i',offset,mean))
                # Retain original accepted faces; additionally accept a smooth
                # curvature chord. Parallel separated panels still fail both.
                accepted = (similarity > .8) & ((np.abs(offset @ n) <= tolerance) |
                            ((components[ids[group]] == components[face]) & (residual <= tolerance)))
                accepted |= ids[group] == face
                picked = members[accepted]
                # Never propagate evidence from a ray blocked by a different layer.
                seeds[picked] = ~blocked[picked]
            seeds = fill_swept_gaps(graph, ids[ix], centres[ix], normals[ix], side, seeds, blocked)
            chosen = np.flatnonzero(seeds)
            times[side[chosen],ix[chosen]] = np.minimum(
                times[side[chosen],ix[chosen]], float(start)+elapsed)
    return finish()


def fill_local_gaps(graph, faces, centres, normals, sides, seeds):
    """Fill small holes supported by at least two original visible edge neighbours.

    No extra rays; no propagation across disconnected layers or pass masks.
    Newly filled triangles do not authorize further filling.
    """
    if not seeds.any() or seeds.all():
        return seeds
    sub = graph[faces].tocoo()
    order = np.argsort(faces)
    sorted_faces = faces[order]
    loc = np.searchsorted(sorted_faces, sub.col)
    safe = np.minimum(loc,len(faces)-1)
    present = (loc<len(faces)) & (sorted_faces[safe]==sub.col)
    a, b = sub.row[present], order[safe[present]]
    keep = (~seeds[a]) & seeds[b] & (sides[a] == sides[b])
    a, b = a[keep], b[keep]
    if not len(a):
        return seeds
    dot = np.einsum('ij,ij->i', normals[a], normals[b])
    offset = centres[a]-centres[b]
    mean = normals[a]+normals[b]
    mean /= np.maximum(np.linalg.norm(mean,axis=1)[:,None],1e-12)
    residual = np.abs(np.einsum('ij,ij->i', offset, mean))
    good = (dot > .8) & (residual <= .025 + np.minimum(.5,.2*np.linalg.norm(offset,axis=1)))
    support = np.bincount(a[good], minlength=len(faces))
    return seeds | (support >= 2)


def fill_swept_gaps(graph, faces, centres, normals, sides, seeds, blocked):
    """Bounded shared-edge growth inside the current swept candidate set."""
    seeds = seeds & ~blocked
    if not seeds.any() or seeds.all(): return seeds
    sub = graph[faces].tocoo()
    order = np.argsort(faces); sorted_faces = faces[order]
    loc = np.searchsorted(sorted_faces, sub.col)
    safe = np.minimum(loc,len(faces)-1)
    present = (loc<len(faces)) & (sorted_faces[safe]==sub.col)
    a,b = sub.row[present],order[safe[present]]
    dot = np.einsum('ij,ij->i', normals[a], normals[b])
    offset = centres[a]-centres[b]
    mean = normals[a]+normals[b]
    mean /= np.maximum(np.linalg.norm(mean,axis=1)[:,None],1e-12)
    residual = np.abs(np.einsum('ij,ij->i',offset,mean))
    good = (dot>.8) & (sides[a]==sides[b]) & ~blocked[a] & ~blocked[b] & (residual<=.025+np.minimum(.5,.2*np.linalg.norm(offset,axis=1)))
    a,b=a[good],b[good]
    for _ in range(4):
        add=a[seeds[b] & ~seeds[a]]
        if not len(add): break
        seeds[add]=True
    return seeds
