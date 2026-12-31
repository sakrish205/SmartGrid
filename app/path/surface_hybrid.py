"""V7.5 preview.2.2: bounded lane-family trials with common coverage witnesses.

Only sampled geometric coverage is compared. No paint thickness, continuous
robot feasibility or execution clearance is certified by this module.
"""
from __future__ import annotations

import inspect
from contextlib import contextmanager
from contextvars import ContextVar
from dataclasses import dataclass, field
from functools import wraps

import numpy as np

from app.path.surface_spacing import redistribute_lanes, supplement_lanes

BARY=np.array([[1/3,1/3,1/3],[.8,.1,.1],[.1,.8,.1],[.1,.1,.8],
               [.45,.45,.1],[.45,.1,.45],[.1,.45,.45]])
MAX_OPTIONAL_FACES=350_000
MAX_OPTIONAL_LANES=256


def transverse_metric(normals, spacing_axis, cap=4.):
    """Local normal-to-track metric 1/sqrt(1-(unit(m) dot unit(s))**2)."""
    m=np.asarray(normals,float);s=np.asarray(spacing_axis,float)
    if m.ndim!=2 or m.shape[1]!=3 or s.shape!=(3,) or not np.isfinite(cap) or cap<1:
        raise ValueError('Invalid transverse metric input')
    length=np.linalg.norm(m,axis=1); sl=np.linalg.norm(s)
    if not np.isfinite(sl) or sl<=1e-12:raise ValueError('Invalid spacing direction')
    valid=np.isfinite(m).all(axis=1)&(length>1e-12)
    unit=np.divide(m,length[:,None],out=np.zeros_like(m),where=valid[:,None])
    dot=np.clip(unit@(s/sl),-1.,1.)
    den=np.sqrt(np.maximum(0.,1.-dot*dot))
    out=np.full(len(m),float(cap))
    np.divide(1.,den,out=out,where=den>1./cap)
    out[~valid]=1.
    return np.clip(out,1.,cap)


def metric_arc(low, high, metric, pitch):
    """Bounded inclusive range-max integration, O(F log bins), no F*B array."""
    low,high,g=map(lambda x:np.asarray(x,float),(low,high,metric))
    if low.ndim!=1 or low.shape!=high.shape or low.shape!=g.shape or not len(low):
        raise ValueError('Invalid surface metric intervals')
    if not np.isfinite(pitch) or pitch<=0 or not np.isfinite(low).all() or not np.isfinite(high).all() or not np.isfinite(g).all() or np.any(high<low):
        raise ValueError('Nonfinite or reversed metric interval')
    lo,hi=float(low.min()),float(high.max())
    if hi-lo<=1e-9:return np.array([lo,hi]),np.array([0.,0.])
    bins=max(1,min(4096,int(np.ceil((hi-lo)/(pitch/4.)))))
    edges=np.linspace(lo,hi,bins+1)
    begin=np.clip(np.searchsorted(edges,low,side='left')-1,0,bins-1)
    end=np.clip(np.searchsorted(edges,high,side='right')-1,0,bins-1)
    size=1<<(bins-1).bit_length();tree=np.ones(2*size)
    left,right=begin+size,end+size+1
    while len(left):
        live=left<right
        if not np.any(live):break
        left,right,g=left[live],right[live],g[live]
        take=(left&1)!=0;np.maximum.at(tree,left[take],g[take]);left+=take
        take=(right&1)!=0;right-=take;np.maximum.at(tree,right[take],g[take])
        left//=2;right//=2
    for i in range(1,size):tree[2*i:2*i+2]=np.maximum(tree[2*i:2*i+2],tree[i])
    return edges,np.r_[0.,np.cumsum(np.diff(edges)*tree[size:size+bins])]


def transverse_lanes(positions,low,high,normals,axis,cross,pitch,*,cap,min_alignment):
    base=np.asarray(positions,float)
    if not len(base) or not len(low):return base.copy()
    m=np.asarray(normals,float);valid=(m@axis)>min_alignment
    g=np.where(valid,transverse_metric(m,cross,cap),1.)
    if float(g.max())<=1.+1e-8:return base.copy()
    edges,arc=metric_arc(low,high,g,pitch)
    if arc[-1]<=1e-9:return base.copy()
    count=max(len(base),int(np.ceil(arc[-1]/pitch-1e-9)))
    if count>16384:return base.copy()
    return np.interp((np.arange(count)+.5)*arc[-1]/count,arc,edges)


def meshflow_transverse_pitch(normals,axis,cross,pitch):
    """Uniform projected candidate; existing regional/global R5 gates stay in force."""
    m=np.asarray(normals,float)
    if not len(m):return float(pitch)
    # A benchmark may explicitly request the R1 Mesh Flow candidate policy.
    t=_scope.get()
    if t is not None and t.policy=='reference':
        from app.path.surface_spacing import meshflow_candidate_pitch
        return meshflow_candidate_pitch(m,axis,cross,pitch)
    valid=np.isfinite(m).all(axis=1)&(np.abs(m@axis)>.5)
    if not valid.any():return float(pitch)
    return float(pitch)/max(1.,float(transverse_metric(m[valid],cross,2.).max()))


@dataclass
class LaneTrial:
    mode:str
    policy:str='candidate'
    records:list=field(default_factory=list)
    repaired:np.ndarray|None=None
    mandatory:dict=field(default_factory=dict)

_scope=ContextVar('smartgrid_v7522_lane_trial',default=None)

@contextmanager
def lane_policy(mode,policy='candidate',mandatory=None):
    token=_scope.set(LaneTrial(mode,policy,mandatory=mandatory or {}))
    try:yield
    finally:_scope.reset(token)


def use_complete_witness():
    # Keep the preview.2 incremental proxy exactly in the reference and in
    # unchanged lane families. The independent final estimator is complete
    # in both policies. Only changed trials use the improved proxy.
    t=_scope.get()
    return t is not None and (t.policy=='repair' or (t.policy=='candidate' and bool(t.records)))



def choose_lanes(positions,low,high,normals,axis,cross,pitch,*,cap,min_alignment,region=None):
    trial=_scope.get()
    args=(positions,low,high,normals,axis,cross,pitch)
    kw=dict(cap=cap,min_alignment=min_alignment)
    if trial is None:return redistribute_lanes(*args,**kw)
    reference=supplement_lanes(*args,**kw)
    if trial.policy=='reference':return reference
    if trial.policy=='repair':return trial.repaired.copy()
    if region in trial.mandatory and len(low):
        fixed=np.asarray(trial.mandatory[region],float)
        fixed=fixed[(fixed>=float(np.min(low))-1e-8)&(fixed<=float(np.max(high))+1e-8)]
        if len(fixed):
            proposed=supplement_lanes(fixed,low,high,normals,axis,cross,pitch,**kw)
            if len(proposed)<=MAX_OPTIONAL_LANES:return proposed
            return fixed.copy()
    # Adaptive retains R1 spacing; Conform uses the correct transverse metric.
    proposal=(redistribute_lanes if trial.mode=='Adaptive' else transverse_lanes)(*args,**kw)
    if max(len(reference),len(proposal))>MAX_OPTIONAL_LANES:return reference
    if not np.array_equal(reference,proposal):
        g=np.where(np.asarray(normals)@axis>min_alignment,transverse_metric(normals,cross,cap),1.)
        edges,arc=metric_arc(low,high,g,pitch)
        trial.records.append((reference,proposal,np.asarray(cross,float).copy(),edges,arc))
    return proposal


def predicted_pitch_error(positions,edges,arc,pitch):
    """Mean absolute transverse metric gap error; includes twice edge margin.
    This is a planning surrogate, not a measured finite surface geodesic.
    """
    x=np.interp(np.asarray(positions,float),edges,arc)
    if not len(x):return float('inf')
    gaps=np.r_[2*x[0],np.diff(x),2*(arc[-1]-x[-1])]
    return float(np.mean(np.abs(gaps-pitch)))


def bounded_repair_positions(reference,proposal,cross,lost_xyz,pitch,max_add=4):
    """Vote for omitted reference stations near lost witnesses, not global union.
    These are regenerated whole lane stations; exact local interval recovery
    is intentionally not asserted. Maximum four additional stations.
    """
    ref=np.asarray(reference,float);p=np.asarray(proposal,float);q=np.asarray(lost_xyz,float)
    if not len(ref) or not len(p) or not len(q):return p.copy()
    absent=ref[np.min(np.abs(ref[:,None]-p[None,:]),axis=1)>max(1e-8,pitch*1e-5)]
    if not len(absent):return p.copy()
    pos=q@cross
    j=np.searchsorted(absent,pos);a=np.clip(j-1,0,len(absent)-1);b=np.clip(j,0,len(absent)-1)
    ix=np.where(np.abs(pos-absent[a])<=np.abs(pos-absent[b]),a,b)
    valid=np.abs(pos-absent[ix])<=pitch*.5
    votes=np.bincount(ix[valid],minlength=len(absent))
    order=sorted(np.flatnonzero(votes),key=lambda k:(-int(votes[k]),int(k)))[:max_add]
    return np.unique(np.r_[p,absent[order]])


def compare_reports(before,after):
    a,b=before['sample_hits'],after['sample_hits']
    return bool(a.shape==b.shape and not np.any(a&~b) and
                np.isfinite([before['percent'],after['percent']]).all() and
                after['percent']+1e-9>=before['percent'])


def _paint_routes(result,mode):return [result[0] if mode=='Adaptive' else result]


def _annotate(result,mode,decision,**extra):
    route=_paint_routes(result,mode)[0]
    route._v7522_hybrid=dict(decision=decision,**extra)
    print('V7.5.0-preview.2.2 hybrid:',route._v7522_hybrid,flush=True)
    return result


def hybrid_guard(mode):
    """Protect pre-redistribution preview.2 coverage at the public generator.
    Explicit lower-level trial stations and existing R5 gates are unchanged.
    """
    def decorate(fn):
        sig=inspect.signature(fn)
        @wraps(fn)
        def wrapped(*args,**kwargs):
            if _scope.get() is not None:return fn(*args,**kwargs)
            b=sig.bind(*args,**kwargs);b.apply_defaults();v=b.arguments
            mesh=v['mesh'];h=float(v['standoff_mm']);pitch=float(v['spray_width_mm'])
            def run(trial):
                tok=_scope.set(trial)
                try:return fn(*args,**kwargs)
                finally:_scope.reset(tok)
            # Optional work is bounded; never downsample the source mesh.
            if len(mesh.faces)>MAX_OPTIONAL_FACES or h<=0:
                return run(LaneTrial(mode,'reference'))
            trial=LaneTrial(mode)
            try: proposed=run(trial)
            except ValueError:
                return _annotate(run(LaneTrial(mode,'reference')),mode,'reference: candidate rejected')
            if not trial.records:return proposed
            reference=run(LaneTrial(mode,'reference'))
            # Both generations used the same requested mask and actual source mesh.
            from app.path.adaptive_refinement import (
                exterior_normals,
                visible_coverage_faces,
            )
            from app.path.face_grid_coverage import estimate_coverage
            ids=visible_coverage_faces(mesh,[(v['region'],v['face_indices'])],v['up_axis'])
            ids=np.unique(np.asarray(ids,dtype=np.intp));ids=ids[mesh.area_faces[ids]>1e-12]
            if not len(ids) or len(trial.records)!=1:
                return _annotate(reference,mode,'reference: unresolved comparison domain')
            field=exterior_normals(mesh)
            def report(r):return estimate_coverage(mesh,ids,_paint_routes(r,mode),pitch,h,
                normal_field=field,return_sample_hits=True)
            ref,prop,cross,edges,arc=trial.records[0]
            ref_err=predicted_pitch_error(ref,edges,arc,pitch)
            prop_err=predicted_pitch_error(prop,edges,arc,pitch)
            reference_pitch=measure_target_pitch(_paint_routes(reference,mode)[0],h,pitch,cross)
            proposed_pitch=measure_target_pitch(_paint_routes(proposed,mode)[0],h,pitch,cross)
            diagnostics=dict(reference_pitch=reference_pitch,candidate_pitch=proposed_pitch)
            try:
                before=report(reference);after=report(proposed)
                # Reference is independently compared on identical face IDs and barycentric samples.
                if compare_reports(before,after) and (mode=='Adaptive' or prop_err<=ref_err+1e-8):
                    return _annotate(proposed,mode,'candidate',reference_percent=before['percent'],
                        candidate_percent=after['percent'],predicted_pitch_error_mm=prop_err,**diagnostics)
                a,c=before['sample_hits'],after['sample_hits']
                if a.shape==c.shape and a.shape==(len(ids),len(BARY)):
                    lost=a&~c; row,col=np.nonzero(lost)
                    if len(row):
                        # Bounded station voting; no all-pairs sample/stroke matrix.
                        q=np.einsum('ij,ijk->ik',BARY[col],mesh.triangles[ids[row]])
                        repair=bounded_repair_positions(ref,prop,cross,q,pitch)
                        if len(repair)>len(prop) and len(repair)<=MAX_OPTIONAL_LANES:
                            err=predicted_pitch_error(repair,edges,arc,pitch)
                            if err<=ref_err+1e-8:
                                fixed=run(LaneTrial(mode,'repair',repaired=repair));fixed_report=report(fixed)
                                if compare_reports(before,fixed_report):
                                    return _annotate(fixed,mode,'repaired candidate',reference_percent=before['percent'],
                                        candidate_percent=fixed_report['percent'],recovered_stations=len(repair)-len(prop),predicted_pitch_error_mm=err,
                                        reference_pitch=reference_pitch,candidate_pitch=measure_target_pitch(_paint_routes(fixed,mode)[0],h,pitch,cross))
                return _annotate(reference,mode,'reference: coverage or pitch gate',reference_percent=before['percent'],candidate_percent=after['percent'],predicted_pitch_error_mm=ref_err,**diagnostics)
            except ValueError:
                return _annotate(reference,mode,'reference: optional coverage evaluation unavailable')
        return wrapped
    return decorate


def measure_target_pitch(route,h,pitch,cross):
    """Bounded transverse chord diagnostic at overlapping along-track stations.

    This is not a geodesic or actual ray-target measurement. Nominal-offset
    target tracks and their local tangents are used. Skip nonmonotone tracks,
    holes and ambiguous multiple intervals rather than invent correspondences.
    """
    passes=getattr(route,'passes',())
    n=np.asarray(getattr(route,'spray_normal',np.zeros(3)),float)
    d=np.cross(n,np.asarray(cross,float));mag=np.linalg.norm(d)
    empty=dict(samples=0,scope='nominal target transverse chord proxy')
    if mag<=1e-12 or not np.isfinite(mag) or len(passes)>512:return empty
    d/=mag;families={};skipped=0
    for p in passes:
        state=getattr(p,'process_state',None)
        if state is not None and not state.gun_on:continue
        pts=np.asarray(p.points,float);normals=np.asarray(p.normals if p.normals is not None else np.broadcast_to(n,pts.shape),float)
        if len(pts)<2 or not np.isfinite(pts).all() or not np.isfinite(normals).all():continue
        norms=np.linalg.norm(normals,axis=1,keepdims=True)
        if np.any(norms<=1e-12):continue
        normals=normals/norms;q=pts-h*normals;u=q@d
        if u[-1]<u[0]:u,q,normals=u[::-1],q[::-1],normals[::-1]
        # A multi-valued projection cannot be sampled unambiguously.
        if np.any(np.diff(u)<=1e-8):skipped+=1;continue
        tangent=np.diff(q,axis=0)/np.maximum(np.linalg.norm(np.diff(q,axis=0),axis=1,keepdims=True),1e-12)
        families.setdefault(float(p.slice_position),[]).append((u,q,normals,tangent))
    if len(families)<2:return dict(empty,skipped_tracks=skipped)
    stations=sorted(families);values=[];ambiguous=0
    for a,b in zip(stations[:-1],stations[1:]):
        x,y=families[a],families[b]
        lo=max(min(t[0][0] for t in x),min(t[0][0] for t in y));hi=min(max(t[0][-1] for t in x),max(t[0][-1] for t in y))
        if hi<=lo+1e-8:continue
        count=max(2,min(128,int(np.ceil((hi-lo)/max(pitch/4,1e-8)))+1))
        for u in np.linspace(lo,hi,count):
            left=[t for t in x if t[0][0]<=u<=t[0][-1]];right=[t for t in y if t[0][0]<=u<=t[0][-1]]
            if len(left)!=1 or len(right)!=1:ambiguous+=1;continue
            def at(track, u=u):
                grid,q,norm,tan=track;i=int(np.clip(np.searchsorted(grid,u,side='right')-1,0,len(grid)-2));f=(u-grid[i])/(grid[i+1]-grid[i]);return q[i]+f*(q[i+1]-q[i]),norm[i]+f*(norm[i+1]-norm[i]),tan[i]
            q1,n1,t1=at(left[0]);q2,n2,t2=at(right[0])
            if n1@n2<.5:ambiguous+=1;continue
            t=t1+t2;length=np.linalg.norm(t)
            if length<1e-9:ambiguous+=1;continue
            t/=length;delta=q2-q1;distance=float(np.linalg.norm(delta-(delta@t)*t))
            if np.isfinite(distance):values.append(distance)
    if not values:return dict(empty,skipped_tracks=skipped,ambiguous_stations=ambiguous)
    a=np.asarray(values);error=np.abs(a-pitch)
    return dict(samples=len(a),minimum_mm=float(a.min()),maximum_mm=float(a.max()),mean_mm=float(a.mean()),
        median_mm=float(np.median(a)),p95_absolute_error_mm=float(np.percentile(error,95)),
        skipped_tracks=skipped,ambiguous_stations=ambiguous,scope=empty['scope'])
