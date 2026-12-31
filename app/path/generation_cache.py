"""Exact, bounded, generation-local memoization; no geometric tolerance changes."""
from collections import Counter, OrderedDict
from contextvars import ContextVar
from functools import wraps
from time import perf_counter

import numpy as np

_state=ContextVar('smartgrid_v7522r1_cache',default=None)

class Cache:
    def __init__(self):
        self.items=OrderedDict(); self.bytes=0; self.hits=0; self.misses=0
        self.limit=32*1024*1024; self.count=65536; self.locators={}
    def get(self,key,compute,size=256,result_size=None):
        if key in self.items:
            self.hits+=1; self.items.move_to_end(key); return self.items[key][0]
        self.misses+=1; result=compute()
        cost=size+(result_size(result) if result_size is not None else result.nbytes if isinstance(result,np.ndarray) else 64)
        if cost>self.limit:return result
        while self.items and (self.bytes+cost>self.limit or len(self.items)>=self.count):
            _,(_,old)=self.items.popitem(last=False);self.bytes-=old
        self.items[key]=(result,cost);self.bytes+=cost
        return result

def generation_cache(fn):
    @wraps(fn)
    def wrapped(*a,**kw):
        if _state.get() is not None:return fn(*a,**kw)
        state=Cache(); token=_state.set(state); start=perf_counter()
        try:return fn(*a,**kw)
        finally:
            _state.reset(token)
            print(f'Conform exact-query cache: hits={state.hits}, misses={state.misses}, elapsed={perf_counter()-start:.2f}s',flush=True)
    return wrapped

def array_key(value):
    a=np.asarray(value)
    return a.dtype.str,a.shape,a.tobytes()

def cached_query(fn):
    """Only for pure scalar/bool queries on one immutable FirstSurface locator."""
    @wraps(fn)
    def wrapped(locator,*a,**kw):
        cache=_state.get()
        if cache is None or kw or locator is None:return fn(locator,*a,**kw)
        try:hash(locator)
        except TypeError:return fn(locator,*a,**kw)
        parts=tuple(array_key(v) for v in a)
        key=(fn,locator,parts)
        return cache.get(key,lambda:fn(locator,*a),256+sum(len(p[2]) for p in parts))
    return wrapped

def cached_visible_faces(fn):
    @wraps(fn)
    def wrapped(mesh,regions,up_axis):
        cache=_state.get()
        if cache is None:return fn(mesh,regions,up_axis)
        from app.path.surface_domains import _frame_scope
        pairs=tuple((name,array_key(ids)) for name,ids in regions)
        frames=tuple((name,array_key(ids),tuple(array_key(x) for x in frame))
                     for owner,name,ids,frame in _frame_scope.get() if owner is mesh)
        # Keep mesh identity, not geometry equality; mesh is immutable in generation.
        key=(fn,id(mesh),up_axis,pairs,frames)
        size=512+sum(len(x[1][2]) for x in pairs)+sum(len(x[1][2])+sum(len(p[2]) for p in x[2]) for x in frames)
        result=cache.get(key,lambda:fn(mesh,regions,up_axis).copy(),size)
        return result.copy()
    return wrapped


def scoped_first_surface(mesh, factory):
    """Share one immutable source index during a sequential generation only."""
    cache=_state.get()
    if cache is None:return factory(mesh)
    key=(id(mesh),factory)
    if key not in cache.locators:
        if len(cache.locators)>=2:return factory(mesh)
        cache.locators[key]=(mesh,factory(mesh))
    return cache.locators[key][1]


def cached_validated_runs(fn):
    """Reuse only exactly identical validated chains and replay their evidence.

    The original fitter still runs for every new input. Cached arrays are copied
    before publication, and diagnostic counts/ranges are replayed unchanged.
    """
    @wraps(fn)
    def wrapped(surface,normals,spacing,h,locator,probe,diagnostics,max_angle,*,ranges_out=None):
        cache=_state.get()
        if cache is None or locator is None or type(diagnostics) is not Counter:
            return fn(surface,normals,spacing,h,locator,probe,diagnostics,max_angle,ranges_out=ranges_out)
        try:hash(locator)
        except TypeError:return fn(surface,normals,spacing,h,locator,probe,diagnostics,max_angle,ranges_out=ranges_out)
        parts=tuple(array_key(v) for v in (surface,normals,spacing,h,probe,max_angle))
        key=(fn,locator,parts)
        def compute():
            counts=Counter();ranges=[]
            result=fn(surface,normals,spacing,h,locator,probe,counts,max_angle,ranges_out=ranges)
            return ([(p.copy(),n.copy(),dev) for p,n,dev in result],counts,tuple(ranges))
        def cost(value):
            runs,counts,ranges=value
            return 512+sum(p.nbytes+n.nbytes+128 for p,n,_ in runs)+len(counts)*128+len(ranges)*128
        runs,counts,ranges=cache.get(key,compute,512+sum(len(p[2]) for p in parts),result_size=cost)
        diagnostics.update(counts)
        if ranges_out is not None:ranges_out.extend(ranges)
        return [(p.copy(),n.copy(),dev) for p,n,dev in runs]
    return wrapped
