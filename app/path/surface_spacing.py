"""Bounded supplementary raster lanes on the existing projected face domain.

Preserves nominal lane positions; uses conservative per-bin triangle slope bounds.
No changes to eligibility, orientation, clearance or original mesh resolution.
The cap limits candidate density, not a guarantee of geodesic pitch or coverage.
"""
from __future__ import annotations

import numpy as np


def supplement_lanes(positions, low, high, normals, axis, cross, pitch, *, cap, min_alignment):
    """Insert lanes only in metric gaps, including outer half-pitch gaps.

    The inputs describe the selected triangles in the existing sweep frame.
    Each bin uses the maximum cross-pass metric among overlapping triangles.
    Range maxima are computed in bounded space with a range-update segment tree.
    """
    base = np.asarray(positions, dtype=float)
    low, high = np.asarray(low, float), np.asarray(high, float)
    if not len(base) or not len(low):
        return base.copy()
    lo, hi = float(low.min()), float(high.max())
    span = hi-lo
    if not np.isfinite(span) or span <= 1e-9 or pitch <= 0:
        return base.copy()
    # No new work for a planar region with unit cross-pass metric.
    field = np.asarray(normals, float)
    alignment = field @ axis
    valid = np.isfinite(alignment) & (alignment > min_alignment)
    ratio = np.divide(field @ cross, alignment, out=np.zeros_like(alignment), where=valid)
    g = np.where(valid, np.minimum(cap, np.hypot(1.,ratio)), 1.)
    if not np.isfinite(g).all() or float(g.max()) <= 1.+1e-8:
        return base.copy()
    bins = max(1, min(4096, int(np.ceil(span/(pitch/4.)))))
    edges = np.linspace(lo, hi, bins+1)
    # Inclusive conservative bin assignment. A face at a bin boundary can
    # affect both bins, but this never changes the selected triangle mask.
    begin = np.clip(np.searchsorted(edges, low, side='left')-1,0,bins-1)
    end = np.clip(np.searchsorted(edges, high, side='right')-1,0,bins-1)
    size = 1 << (bins-1).bit_length()
    tree = np.ones(2*size)
    left, right = begin+size, end+size+1
    while len(left):
        live = left < right
        if not np.any(live): break
        left,right,g = left[live],right[live],g[live]
        take = (left & 1) != 0
        np.maximum.at(tree,left[take],g[take]); left += take
        take = (right & 1) != 0
        right -= take; np.maximum.at(tree,right[take],g[take])
        left//=2; right//=2
    for i in range(1,size):
        tree[2*i:2*i+2] = np.maximum(tree[2*i:2*i+2],tree[i])
    arc = np.r_[0., np.cumsum(np.diff(edges)*tree[size:size+bins])]
    b = np.interp(base,edges,arc)
    additions=[]
    # Retain all nominal stations; split only gaps beyond the requested pitch.
    for a,c in zip(b[:-1],b[1:]):
        n = max(1,int(np.ceil((c-a)/pitch-1e-9)))
        if n>1: additions.extend(a+(c-a)*np.arange(1,n)/n)
    for distance, reverse in ((b[0],False),(arc[-1]-b[-1],True)):
        n=max(0,int(np.ceil(distance/pitch-.5-1e-9)))
        if n:
            x=distance*(np.arange(n)+.5)/(n+.5)
            additions.extend(arc[-1]-x if reverse else x)
    if not additions: return base.copy()
    extra=np.interp(additions,arc,edges)
    # Preserve exact original coordinates, including their floating-point bits.
    extra=extra[np.min(np.abs(extra[:,None]-base[None,:]),axis=1)>1e-8] if len(extra)*len(base)<=1000000 else extra
    return np.unique(np.r_[base,extra])


def redistribute_lanes(positions, low, high, normals, axis, cross, pitch, *, cap, min_alignment):
    """Redistribute a complete family in the bounded projected metric.

    The inputs describe the selected triangles in the existing sweep frame.
    Each bin uses the maximum cross-pass metric among overlapping triangles.
    Range maxima are computed in bounded space with a range-update segment tree.
    """
    base = np.asarray(positions, dtype=float)
    low, high = np.asarray(low, float), np.asarray(high, float)
    if not len(base) or not len(low):
        return base.copy()
    lo, hi = float(low.min()), float(high.max())
    span = hi-lo
    if not np.isfinite(span) or span <= 1e-9 or pitch <= 0:
        return base.copy()
    # No new work for a planar region with unit cross-pass metric.
    field = np.asarray(normals, float)
    alignment = field @ axis
    valid = np.isfinite(alignment) & (alignment > min_alignment)
    ratio = np.divide(field @ cross, alignment, out=np.zeros_like(alignment), where=valid)
    g = np.where(valid, np.minimum(cap, np.hypot(1.,ratio)), 1.)
    if not np.isfinite(g).all() or float(g.max()) <= 1.+1e-8:
        return base.copy()
    bins = max(1, min(4096, int(np.ceil(span/(pitch/4.)))))
    edges = np.linspace(lo, hi, bins+1)
    # Inclusive conservative bin assignment. A face at a bin boundary can
    # affect both bins, but this never changes the selected triangle mask.
    begin = np.clip(np.searchsorted(edges, low, side='left')-1,0,bins-1)
    end = np.clip(np.searchsorted(edges, high, side='right')-1,0,bins-1)
    size = 1 << (bins-1).bit_length()
    tree = np.ones(2*size)
    left, right = begin+size, end+size+1
    while len(left):
        live = left < right
        if not np.any(live): break
        left,right,g = left[live],right[live],g[live]
        take = (left & 1) != 0
        np.maximum.at(tree,left[take],g[take]); left += take
        take = (right & 1) != 0
        right -= take; np.maximum.at(tree,right[take],g[take])
        left//=2; right//=2
    for i in range(1,size):
        tree[2*i:2*i+2] = np.maximum(tree[2*i:2*i+2],tree[i])
    arc = np.r_[0., np.cumsum(np.diff(edges)*tree[size:size+bins])]
    # Equal spacing in accumulated metric, with half-step boundary margins.
    count=max(len(base),int(np.ceil(arc[-1]/pitch-1e-9)))
    if count>16384: return base.copy()
    return np.interp((np.arange(count)+.5)*arc[-1]/count,arc,edges)


def meshflow_candidate_pitch(normals, axis, cross, pitch):
    """Conservative bounded uniform projected pitch for optional R5 trial.

    Winding-independent slope estimate, not a geodesic spacing guarantee.
    Existing candidate acceptance determines whether the trial is retained.
    """
    field=np.asarray(normals,float)
    if not len(field):return float(pitch)
    alignment=np.abs(field@axis)
    valid=np.isfinite(alignment)&(alignment>.5)
    if not np.any(valid):return float(pitch)
    metric=np.hypot(1.,(field[valid]@cross)/alignment[valid])
    if not np.isfinite(metric).all():return float(pitch)
    return float(pitch)/min(2.,max(1.,float(metric.max())))
