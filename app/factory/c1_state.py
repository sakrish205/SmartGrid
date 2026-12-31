"""Factory C1 state authority. GUI-thread owned; no generator or export authority."""
import math
import struct
from dataclasses import dataclass, fields, is_dataclass
from enum import Enum
from hashlib import sha256
from uuid import uuid4

import numpy as np


def fingerprint(value):
    """Typed, length-framed encoding; never reorder indexed geometry."""
    h = sha256()
    def frame(tag, data=b''):
        h.update(tag); h.update(struct.pack('>Q', len(data))); h.update(data)
    def visit(x):
        if isinstance(x, Enum):
            frame(b'E', type(x).__name__.encode()); visit(x.value)
        elif x is None: frame(b'N')
        elif isinstance(x, (bool, np.bool_)): frame(b'B', bytes([bool(x)]))
        elif isinstance(x, (int, np.integer)): frame(b'I', str(int(x)).encode())
        elif isinstance(x, (float, np.floating)):
            if not math.isfinite(x): raise ValueError('Nonfinite state')
            frame(b'F', struct.pack('>d', float(x)))
        elif isinstance(x, str): frame(b'S', x.encode('utf-8'))
        elif isinstance(x, bytes): frame(b'Y', x)
        elif isinstance(x, np.ndarray):
            if x.dtype.kind not in 'biuf' or not np.isfinite(x).all(): raise ValueError('Invalid numeric array')
            a = np.ascontiguousarray(x, dtype=x.dtype.newbyteorder('<'))
            frame(b'A', a.dtype.str.encode()); visit(tuple(a.shape)); frame(b'D', a.tobytes())
        elif is_dataclass(x) and not isinstance(x, type):
            frame(b'C', type(x).__name__.encode()); visit({f.name:getattr(x,f.name) for f in fields(x)})
        elif isinstance(x, dict):
            if not all(isinstance(k,str) for k in x): raise TypeError('Expected string keys')
            frame(b'M', struct.pack('>Q',len(x)))
            for k in sorted(x): visit(k); visit(x[k])
        elif isinstance(x, (tuple,list)):
            frame(b'T', struct.pack('>Q',len(x)))
            for v in x: visit(v)
        elif isinstance(x, (set,frozenset)): visit(tuple(sorted(fingerprint(v) for v in x)))
        else: raise TypeError(f'Unsupported state value: {type(x).__name__}')
    visit(value)
    return h.hexdigest()


def immutable_array(x):
    a=np.ascontiguousarray(x)
    if a.dtype.kind not in 'biuf' or not np.isfinite(a).all(): raise ValueError('Invalid snapshot array')
    return np.frombuffer(a.tobytes(),dtype=a.dtype).reshape(a.shape)


def geometry_key(g):
    mesh=getattr(g,'trimesh_mesh',None)
    if mesh is None: return fingerprint(('legacy',g.bbox_min,g.bbox_max,int(g.up_axis)))
    return fingerprint((np.asarray(mesh.vertices),np.asarray(mesh.faces),int(g.up_axis),
        bool(mesh.metadata.get('_smartgrid_preserve_indexed_obj',False)),getattr(g,'topology_report',None)))


def keys(models,config,locked):
    cache={}; physical={}; paths={}
    for m in models:
        gid=id(m.geometry)
        if gid not in cache: cache[gid]=geometry_key(m.geometry)
        physical[m.model_id]=fingerprint((cache[gid],m.transform,m.fixture,m.source_unit,m.surface_intent))
        paths[m.model_id]=fingerprint((m.settings,m.regions,m.individual_path))
    cell=fingerprint((physical,config,locked,tuple(m.model_id for m in models),
                      () if locked else tuple(m.model_id for m in models if m.visible)))
    return physical,paths,cell


def review_key(models,config,locked): return keys(tuple(models),config,locked)[2]

class RouteState(str,Enum):
    EMPTY='EMPTY'; GENERATING='GENERATING'; READY='READY'; STALE='STALE'; FAILED='FAILED'; CANCELLED='CANCELLED'
class TrajectoryState(str,Enum):
    EMPTY='EMPTY'; PLANNING='PLANNING'; VERIFYING='VERIFYING'; READY='READY'; RESTRICTED='RESTRICTED'; STALE='STALE'; FAILED='FAILED'; CANCELLED='CANCELLED'

@dataclass(frozen=True)
class Ticket:
    workspace: str
    operation: str
    revision: int
    signature: str
    kind: str
    model_id: str | None = None

@dataclass(frozen=True)
class Snapshot:
    model_id: str
    vertices: np.ndarray
    faces: np.ndarray
    transform: np.ndarray
    signature: str
    settings_key: str

class StateManager:
    def __init__(self,workspace):
        self.workspace=workspace; self.identity=uuid4().hex; self.revision=0
        self.physical={}; self.paths={}; self.cell=None; self.profile=None
        self.model_revisions={}; self.route_states={}; self.trajectory=TrajectoryState.EMPTY
        self.active=None; self.cancelled=False; self.review=None; self.error=None
    def sync(self):
        w=self.workspace
        try:
            p,s,c=keys(w.ordered_models(),w.layout_config,w.layout_locked)
        except (TypeError,ValueError,OverflowError) as exc:
            if self.error is None: self.revision+=1
            self.error=str(exc); self.review=None; self.cancelled=True
            for mid in self.route_states:
                if self.route_states[mid] != RouteState.EMPTY: self.route_states[mid]=RouteState.STALE
            if self.trajectory != TrajectoryState.EMPTY: self.trajectory=TrajectoryState.STALE
            return False
        changed={mid for mid in set(p)|set(self.physical) if p.get(mid)!=self.physical.get(mid) or s.get(mid)!=self.paths.get(mid)}
        cell_changed=c!=self.cell
        if changed or cell_changed or self.error is not None:
            self.revision+=1
            if self.trajectory != TrajectoryState.EMPTY: self.trajectory=TrajectoryState.STALE
            if cell_changed: self.review=None
            for mid in changed:
                self.model_revisions[mid]=self.model_revisions.get(mid,0)+1
                if mid in p:
                    if self.route_states.get(mid,RouteState.EMPTY)!=RouteState.EMPTY: self.route_states[mid]=RouteState.STALE
                    else: self.route_states[mid]=RouteState.EMPTY
                else: self.route_states.pop(mid,None)
        self.physical,self.paths,self.cell=p,s,c; self.error=None
        return True
    def set_profile(self,profile):
        key=fingerprint(profile)
        if key!=self.profile:
            self.profile=key; self.revision+=1
            for mid in self.route_states:
                self.model_revisions[mid]=self.model_revisions.get(mid,0)+1
                if self.route_states[mid]!=RouteState.EMPTY: self.route_states[mid]=RouteState.STALE
            if self.trajectory!=TrajectoryState.EMPTY: self.trajectory=TrajectoryState.STALE
    def signature(self):
        if not self.sync(): raise ValueError(self.error)
        return fingerprint((self.cell,self.paths,self.profile))
    def begin(self,kind,model_id=None):
        if self.active is not None: raise ValueError('Operation already active')
        signature=self.signature()
        if model_id is not None and model_id not in self.paths: raise KeyError(model_id)
        self.active=Ticket(self.identity,uuid4().hex,self.revision,signature,kind,model_id); self.cancelled=False
        return self.active
    def cancel(self):
        if self.active is not None: self.cancelled=True
    def finish(self,ticket,closing=False,interrupted=False):
        if self.active is None or ticket is not self.active: return False
        try:
            return not (closing or interrupted or self.cancelled) and self.signature()==ticket.signature and self.revision==ticket.revision
        except (ValueError,TypeError): return False
        finally: self.active=None; self.cancelled=False
    def snapshot(self,mid):
        sig=self.signature(); m=self.workspace.get(mid); mesh=m.geometry.trimesh_mesh
        return Snapshot(mid,immutable_array(mesh.vertices),immutable_array(mesh.faces),immutable_array(m.transform),sig,self.paths[mid])
    def bind_review(self,report):
        self.review=None
        if self.sync() and getattr(report,'input_fingerprint',None)==self.cell and report.revision==self.workspace.revision:
            self.review=(report,self.cell)
    def review_current(self,report):
        return self.sync() and self.review is not None and self.review[0] is report and self.review[1]==self.cell

    def begin_route(self,mid):
        allowed,reason=self.workspace.generation_eligibility()
        if not allowed: raise ValueError(reason)
        ticket=self.begin('route',mid)
        self.route_states[mid]=RouteState.GENERATING
        return ticket

    def finish_route(self,ticket,success,closing=False,interrupted=False):
        if ticket is not self.active or ticket.kind!='route': return False
        cancelled=self.cancelled or interrupted or closing
        current=self.finish(ticket,closing,interrupted)
        mid=ticket.model_id
        if mid in self.route_states:
            self.route_states[mid]=(RouteState.CANCELLED if cancelled else RouteState.STALE if not current else RouteState.READY if success else RouteState.FAILED)
        if self.trajectory!=TrajectoryState.EMPTY: self.trajectory=TrajectoryState.STALE
        return current and success
