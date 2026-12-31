"""Raster-preserving sequence optimization for disconnected projected islands."""
from __future__ import annotations

import numpy as np


def order_lane_groups(lane_groups,d,pitch,*,prefer_forward=True):
    """Group adjacent-lane intervals with overlapping along-scan extents.
    Keep each island in monotonically ordered raster lanes; pick orientation
    per lane by a two-state dynamic program, then visit nearby islands.
    Return (lane position, sub-index, forward, points) records.
    """
    items=[];by_lane=[]
    for j,(position,group) in enumerate(lane_groups):
        row=[]
        for sub,pts in group:
            i=len(items);row.append(i);u=pts@d
            items.append((j,position,sub,pts,float(u.min()),float(u.max())))
        by_lane.append(row)
    parent=list(range(len(items)))
    def find(i):
        while parent[i]!=i:parent[i]=parent[parent[i]];i=parent[i]
        return i
    def union(i,j):
        i,j=find(i),find(j)
        if i!=j:parent[j]=i
    # Connect overlapping strokes in consecutive occupied lanes only when
    # their lane positions are close. Do not join distant islands across holes.
    for k in range(1,len(by_lane)):
        if abs(lane_groups[k][0]-lane_groups[k-1][0])>1.6*pitch:continue
        for a in by_lane[k-1]:
            lo,hi=items[a][4:]
            for b in by_lane[k]:
                l,h=items[b][4:]
                overlap=min(hi,h)-max(lo,l)
                # Any meaningful overlap establishes continuity in projection;
                # the actual connector is independently checked later.
                if overlap>max(1e-6,min(.10*pitch,.10*min(hi-lo,h-l))):union(a,b)
    groups={}
    for i,it in enumerate(items):groups.setdefault(find(i),{}).setdefault(it[0],[]).append(it)
    islands=[]
    for group in groups.values():
        rows=[]
        for k,entries in sorted(group.items()):
            entries=sorted(entries,key=lambda it:it[4]);variants=[]
            for forward in (True,False):
                row=[(it[1],it[2],forward,it[3] if forward else it[3][::-1].copy()) for it in (entries if forward else list(reversed(entries)))]
                inner=sum(float(np.linalg.norm(a[3][-1]-b[3][0])) for a,b in zip(row[:-1],row[1:]))
                variants.append((row,inner))
            rows.append(variants)
        def solve(initial, rows=rows):
            costs=np.array([np.inf,np.inf]);costs[initial]=rows[0][initial][1];hist=[]
            for j in range(1,len(rows)):
                new=np.full(2,np.inf);prev=np.zeros(2,int)
                for k in (0,1):
                    for p in (0,1):
                        travel=float(np.linalg.norm(rows[j-1][p][0][-1][3][-1]-rows[j][k][0][0][3][0]))
                        if p==k:continue
                        value=costs[p]+travel+rows[j][k][1]
                        if value<new[k]:new[k]=value;prev[k]=p
                costs=new;hist.append(prev)
            k=int(np.argmin(costs));total=costs[k];order=[k]
            for prev in reversed(hist):k=int(prev[k]);order.append(k)
            result=[rec for j,k in enumerate(reversed(order)) for rec in rows[j][k][0]]
            return float(total),result
        islands.append([solve(0),solve(1)])
    # Stable first island: lowest original lane, then along-scan coordinate.
    islands.sort(key=lambda v:(v[0][1][0][0],float(v[0][1][0][3][0]@d)))
    if not islands:return []
    first=islands.pop(0);ordered=list((first[0] if prefer_forward else min(first,key=lambda p:p[0]))[1])
    while islands:
        end=ordered[-1][3][-1]
        choices=[(float(np.linalg.norm(end-var[1][0][3][0]))+var[0],i,k) for i,island in enumerate(islands) for k,var in enumerate(island)]
        _,i,k=min(choices);ordered.extend(islands.pop(i)[k][1])
    return ordered
