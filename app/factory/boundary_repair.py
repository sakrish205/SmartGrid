"""Bounded exact T-junction seam reconstruction, without moving any source vertex.

The repaired triangulation partitions the same source triangle. Near seams and
missing surface patches are not welded by guesswork. Inferred caps remain
separate diagnostic/display geometry in topology.py.
"""
from collections import defaultdict
from fractions import Fraction

import numpy as np


def _edges(faces):
    directed=faces[:,[[0,1],[1,2],[2,0]]].reshape(-1,2)
    unique, inv, counts=np.unique(np.sort(directed,axis=1),axis=0,return_inverse=True,return_counts=True)
    return directed,unique,inv.reshape(-1),counts


def _exact_on_line(a,b,p):
    # Fast screen, then exact arithmetic on the binary input coordinates.
    d=b-a; u=p-a
    if np.any(np.abs(np.cross(d,u))>np.finfo(float).eps*max(float(np.linalg.norm(d)*np.linalg.norm(u)),1.)*16):
        return False
    d=[Fraction(float(y))-Fraction(float(x)) for x,y in zip(a,b)]
    u=[Fraction(float(y))-Fraction(float(x)) for x,y in zip(a,p)]
    return all(d[i]*u[j]==d[j]*u[i] for i,j in ((0,1),(1,2),(2,0)))


def repair_exact_seams(vertices, faces, source_ids, cancelled=lambda:False):
    """Split a boundary triangle only against a unique reversed collinear chain.

    Work is bounded by 64 segments per chain. Reject competing edits and any
    batch increasing non-manifold incidence or failing to reduce boundary edges.
    Source face IDs are propagated to every resulting triangle.
    """
    directed,unique,inv,counts=_edges(faces)
    rows=np.flatnonzero(counts[inv]==1)
    if not len(rows): return faces,source_ids,0
    outgoing=defaultdict(list)
    for row in rows:
        a,b=map(int,directed[row]); outgoing[a].append((b,int(row)))
    proposals=[]
    for row in rows:
        if cancelled(): raise InterruptedError('Mesh seam reconstruction cancelled')
        a,b=map(int,directed[row]); face=int(row)//3
        # Trace from b toward a in the opposite direction of the source edge.
        origin=vertices[b]; end=vertices[a]; delta=end-origin
        axis=int(np.argmax(np.abs(delta)))
        if delta[axis]==0.: continue
        chain=[b]; chain_rows=[]; current=b; last=0.
        for _ in range(64):
            choices=[]
            for nxt,r in outgoing[current]:
                if r//3==face or nxt in chain: continue
                t=float((vertices[nxt,axis]-origin[axis])/delta[axis])
                if not last<t<=1.: continue
                if nxt!=a and t==1.: continue
                if not _exact_on_line(origin,end,vertices[nxt]): continue
                choices.append((nxt,r,t))
            if len(choices)!=1: break
            current,r,last=choices[0]; chain.append(current); chain_rows.append(r)
            if current==a: break
        if current!=a or len(chain)<3: continue
        # Reversal restores the source face winding. Existing points alone
        # partition the source triangle, so no geometric offset is introduced.
        path=chain[::-1]; third=int(faces[face,(int(row)%3+2)%3])
        new=np.array([(x,y,third) for x,y in zip(path,path[1:])],dtype=np.int64)
        if any(len(set(t))!=3 for t in new): continue
        affected={face,*[r//3 for r in chain_rows]}
        proposals.append((face,new,affected))
    # Only disjoint proposals are eligible; no first-wins ambiguous weld.
    usage=defaultdict(int)
    for _,_,affected in proposals:
        for i in affected: usage[i]+=1
    replacements={face:new for face,new,affected in proposals if all(usage[i]==1 for i in affected)}
    if not replacements: return faces,source_ids,0
    keep=np.ones(len(faces),dtype=bool); keep[list(replacements)]=False
    trial=np.vstack([faces[keep],*replacements.values()])
    ids=np.concatenate([source_ids[keep],*[np.full(len(new),source_ids[i],dtype=np.int64) for i,new in replacements.items()]])
    _,new_edges,_,after=_edges(trial)
    previous_overloaded={tuple(edge):int(n) for edge,n in zip(unique[counts>2],counts[counts>2])}
    new_overload=any(int(n)>previous_overloaded.get(tuple(edge),2) for edge,n in zip(new_edges[after>2],after[after>2]))
    if np.count_nonzero(after==1)>=np.count_nonzero(counts==1) or new_overload:
        return faces,source_ids,0
    return trial,ids,len(replacements)


def diagnose_near_seams(vertices,faces,limit,cancelled=lambda:False):
    """Find mutually unique near-coincident reversed edge pairs for review.

    No near-coordinate weld is performed. Without CAD intent, even a very
    small gap may be deliberate. The diagnostic radius is also bounded by
    two percent of both local edge lengths; crowding is treated as ambiguity.
    """
    from scipy.spatial import cKDTree
    if not len(faces) or limit<=0.: return 0,0.
    edges,_,inv,counts=_edges(faces)
    rows=np.flatnonzero(counts[inv]==1)
    if len(rows)<2: return 0,0.
    ends=vertices[edges[rows]]; mid=ends.mean(axis=1); lengths=np.linalg.norm(ends[:,1]-ends[:,0],axis=1)
    k=min(9,len(rows)); distance,near=cKDTree(mid).query(mid,k=k,distance_upper_bound=limit)
    candidate={}; gaps={}
    for i in range(len(rows)):
        if i%128==0 and cancelled(): raise InterruptedError('Mesh seam diagnostics cancelled')
        # More neighbors than the bounded query can represent is ambiguous.
        if len(rows)>k and np.isfinite(distance[i,-1]): continue
        options=[]
        for j in near[i]:
            j=int(j)
            if j>=len(rows) or j==i or rows[i]//3==rows[j]//3: continue
            gap=float(np.linalg.norm(ends[i]-ends[j,::-1],axis=1).max())
            if 0.<gap<=min(limit,.02*lengths[i],.02*lengths[j]):
                a=ends[i,1]-ends[i,0]; b=ends[j,1]-ends[j,0]
                if float(a@b)<=-.995*lengths[i]*lengths[j]: options.append((j,gap))
        if len(options)==1: candidate[i],gaps[i]=options[0]
    matched=[gaps[i] for i,j in candidate.items() if i<j and candidate.get(j)==i]
    return len(matched),max(matched,default=0.)
