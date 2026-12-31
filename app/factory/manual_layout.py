"""Deterministic planar layout operations. No GUI or renderer dependencies."""
import heapq
import itertools
from dataclasses import replace

import numpy as np

from .layout import clearance_violations, group_bounds, validate_floor


def grid_reference(models, config):
    if validate_floor(config):
        return (-config.floor_x/2,config.floor_x/2,-config.floor_y/2,config.floor_y/2,config.floor_x/12,config.floor_y/12)
    if config.manual_grid is not None:
        grid=tuple(config.manual_grid)
        if len(grid)!=6 or not np.isfinite(grid).all() or min(grid[4:])<=0 or grid[1]<=grid[0] or grid[3]<=grid[2]:raise ValueError('Invalid manual floor grid')
        return grid
    bounds=[group_bounds(m) for m in models]
    if not bounds:return (-500.,500.,-500.,500.,1000./12,1000./12)
    lo=np.min([b[0] for b in bounds],axis=0); hi=np.max([b[1] for b in bounds],axis=0)
    pad=max(float(np.max((hi-lo)[:2])),1.)*.08
    x0,x1,y0,y1=float(lo[0]-pad),float(hi[0]+pad),float(lo[1]-pad),float(hi[1]+pad)
    return (x0,x1,y0,y1,(x1-x0)/12,(y1-y0)/12)


def grid_shape(grid):
    x0,x1,y0,y1,gx,gy=grid
    return int(round((x1-x0)/gx)),int(round((y1-y0)/gy))


def grid_centres(grid,pad=0):
    x0,x1,y0,y1,gx,gy=grid
    nx,ny=grid_shape(grid)
    # Limit candidate generation even for unusually large imported layouts.
    if nx+2*pad>256 or ny+2*pad>256:raise ValueError('Custom grid exceeds bounded search size; use Automatic to rebase the grid')
    return np.array([(x0+(i+.5)*gx,y0+(j+.5)*gy) for i in range(-pad,nx+pad) for j in range(-pad,ny+pad)])


def expanded_grid(models,config):
    """Automatic floor grows by whole cells only; existing lattice is unchanged."""
    grid=grid_reference(models,config)
    if validate_floor(config) or not models:return grid
    x0,x1,y0,y1,gx,gy=grid
    bounds=[group_bounds(m) for m in models]
    lo=np.min([b[0] for b in bounds],axis=0);hi=np.max([b[1] for b in bounds],axis=0)
    left=max(0,int(np.ceil((x0-lo[0]-1e-7)/gx)));right=max(0,int(np.ceil((hi[0]-x1-1e-7)/gx)))
    bottom=max(0,int(np.ceil((y0-lo[1]-1e-7)/gy)));top=max(0,int(np.ceil((hi[1]-y1-1e-7)/gy)))
    result=(x0-left*gx,x1+right*gx,y0-bottom*gy,y1+top*gy,gx,gy)
    if max(grid_shape(result))>256:raise ValueError('Assembly exceeds manual floor grid capacity; use Automatic to rebase the grid')
    return result


def snap_centre(point,grid,*,clamp=True):
    x0,x1,y0,y1,gx,gy=grid
    origin=np.array([x0,y0]);spacing=np.array([gx,gy]);point=np.asarray(point,float)
    if point.shape!=(2,) or not np.isfinite(point).all() or not np.isfinite(grid).all() or min(gx,gy)<=0:
        raise ValueError('Invalid grid placement')
    # At an exact grid line choose the lower-index cell deterministically.
    index=np.ceil((point-origin)/spacing)-1
    if clamp:index=np.clip(index,0,np.asarray(grid_shape(grid))-1)
    return origin+(index+.5)*spacing


def drag_cell(centre,start,point,grid):
    """Keep the initial grab offset; snap the footprint centre, never the cursor."""
    desired=np.asarray(centre)+np.asarray(point)[:2]-np.asarray(start)[:2]
    return snap_centre(desired,grid,clamp=False)


def translated(model,xy):
    lo,hi=group_bounds(model); T=model.transform.copy()
    T[:2,3]+=np.asarray(xy)-(lo[:2]+hi[:2])/2
    candidate=replace(model,transform=T)
    if hasattr(model,'_layout_bounds_cache'):candidate._layout_bounds_cache=model._layout_bounds_cache
    return candidate


def rotation_z(steps):
    angle=(int(steps)%8)*np.pi/4
    c,s=np.cos(angle),np.sin(angle)
    return np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])


def _readonly(a):
    a=np.asarray(a).copy(); a.setflags(write=False); return a


def rotated_parts(parts, steps):
    R=rotation_z(steps)
    if steps%8==0: return parts
    # Contact footprint proof stays in its original assembly-local frame.
    return tuple(replace(p,vertices=_readonly(p.vertices@R.T),centre=_readonly(R@p.centre),
                         rotation=_readonly(R@p.rotation)) for p in parts)


def pivot_for(model):
    if model.fixture is not None:return model.transform[:3,:3]@model.fixture.contact+model.transform[:3,3]
    centre=(np.asarray(model.geometry.bbox_min)+np.asarray(model.geometry.bbox_max))/2
    return model.transform[:3,:3]@centre+model.transform[:3,3]


def rotated(model, steps):
    """Rotate around the projected mount contact (body centre if unmounted)."""
    steps=int(steps)%8
    if not steps: return model
    T=model.transform.copy(); f=model.fixture; R=rotation_z(steps)
    if f is not None:
        pivot=pivot_for(model)
        original=f.canonical_rotation if f.canonical_rotation is not None else T[:3,:3].copy()
        parts=f.canonical_parts if f.canonical_parts is not None else f.parts
        yaw=(f.yaw_steps+steps)%8
        T[:3,:3]=rotation_z(yaw)@original
        T[:3,3]=pivot-T[:3,:3]@f.contact
        f=replace(f,parts=rotated_parts(parts,yaw),yaw_steps=yaw,
                  canonical_parts=parts if yaw else None,
                  canonical_rotation=_readonly(original) if yaw else None)
    else:
        pivot=pivot_for(model)
        T[:3,:3]=R@T[:3,:3]; T[:3,3]=pivot+R@(T[:3,3]-pivot)
    candidate=replace(model,transform=T,fixture=f)
    # Cache only the rotation-dependent source bounds, never full vertex copies.
    cache=getattr(model,'_manual_rotation_bounds',{})
    key=T[:3,:3].tobytes();saved=cache.get(key)
    if saved is not None:candidate._layout_bounds_cache=saved
    else:
        group_bounds(candidate)
        if hasattr(candidate,'_layout_bounds_cache'):
            if len(cache)>=8:cache={}
            cache[key]=candidate._layout_bounds_cache;model._manual_rotation_bounds=cache
    return candidate


def layout_problems(models,config):
    bounds=[(m.model_id,*group_bounds(m)) for m in models]
    if not bounds: return set()
    span=max(max(float((hi-lo)[:2].max()),1e-6) for _,lo,hi in bounds)
    gaps=tuple(span*.15 if g is None else g for g in (config.gap_x,config.gap_y))
    if not np.isfinite(gaps).all() or min(gaps)<0: raise ValueError('Invalid clearances')
    bad=set(itertools.chain.from_iterable(clearance_violations(bounds,gaps)))
    if validate_floor(config):
        limit=np.array([config.floor_x,config.floor_y])/2-config.edge
        bad.update(mid for mid,lo,hi in bounds if np.any(lo[:2]<-limit-1e-7) or np.any(hi[:2]>limit+1e-7))
    bad.update(mid for mid,lo,hi in bounds if lo[2]<-1e-7)
    return bad


def resolve_local_layout(models,config,*,allow_adjust=True,cancelled=lambda:False):
    """Search conflict participants only, preserving all unrelated transforms.

    Bounded best-first search, lexicographic moved count then displacement.
    Reject rather than silently packing the entire cell when search exhausts.
    """
    models=tuple(models)
    if not layout_problems(models,config):
        expanded_grid(models,config)
        return {m.model_id:m.transform.copy() for m in models},None
    if not allow_adjust: raise ValueError('Placement conflicts with spacing or floor boundary')
    bounds=[group_bounds(m) for m in models]
    grid=grid_reference(models,config)
    # In Automatic Floor, search a bounded extra margin of whole cells so
    # a new mount can grow the floor locally without changing the lattice.
    pad=0 if validate_floor(config) else min(12,max(2,int(np.ceil(max(max(float((hi-lo)[0])/grid[4],float((hi-lo)[1])/grid[5]) for lo,hi in bounds)/2))))
    pad=max(0,min(pad,(256-max(grid_shape(grid)))//2))
    cells=grid_centres(grid,pad)
    centres=np.array([(lo[:2]+hi[:2])/2 for lo,hi in bounds]); half=np.array([(hi[:2]-lo[:2])/2 for lo,hi in bounds])
    span=max(float((2*half).max()),1e-6); gaps=np.array([span*.15 if g is None else g for g in (config.gap_x,config.gap_y)])
    fixed=validate_floor(config); limit=np.array([config.floor_x,config.floor_y])/2-config.edge if fixed else None
    ids=[m.model_id for m in models]; serial=itertools.count(); start=tuple([-1]*len(models)); seen={start}
    queue=[((0,0.,0.),next(serial),start)]; visited=0
    while queue and visited<1500:
        if cancelled(): raise InterruptedError('Local layout cancelled')
        _,_,state=heapq.heappop(queue); visited+=1
        xy=np.array([centres[i] if j<0 else cells[j] for i,j in enumerate(state)])
        bad=set(itertools.chain.from_iterable(clearance_violations([(mid,xy[i]-half[i],xy[i]+half[i]) for i,mid in enumerate(ids)],gaps)))
        if fixed: bad.update(ids[i] for i in range(len(ids)) if np.any(np.abs(xy[i])+half[i]>limit+1e-7))
        if not bad:
            result={m.model_id:translated(m,xy[i]).transform if state[i]>=0 else m.transform.copy() for i,m in enumerate(models)}
            proposed=[translated(m,xy[i]) if state[i]>=0 else m for i,m in enumerate(models)]
            if not layout_problems(proposed,config):
                try:expanded_grid(proposed,config)
                except ValueError:continue
                return result,None
            continue
        for i,mid in enumerate(ids):
            if mid not in bad or state[i]>=0: continue
            order=np.argsort(np.sum((cells-centres[i])**2,axis=1),kind='stable')
            for j in order:
                if len(seen)>=20000:break
                if np.linalg.norm(cells[j]-centres[i])<=1e-7:continue
                if fixed and np.any(np.abs(cells[j])+half[i]>limit+1e-7): continue
                # Avoid generating states which collide with already moved models.
                if any(k>=0 and np.all(np.abs(cells[j]-xy[h])<half[i]+half[h]+gaps-1e-7) for h,k in enumerate(state) if h!=i): continue
                new=list(state); new[i]=int(j); new=tuple(new)
                if new in seen: continue
                seen.add(new)
                distances=[float(np.linalg.norm(cells[k]-centres[h])) for h,k in enumerate(new) if k>=0]
                heapq.heappush(queue,((len(distances),sum(distances),max(distances)),next(serial),new))
                if len(seen)>=20000: break
            if len(seen)>=20000: break
    raise ValueError('No valid local arrangement found; previous layout retained. Move workpieces manually or explicitly rearrange.')
