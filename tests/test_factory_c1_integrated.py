from dataclasses import dataclass, field
from types import SimpleNamespace as NS

import numpy as np
import pytest

from app.factory.c1_state import (
    RouteState,
    StateManager,
    fingerprint,
    immutable_array,
    review_key,
)


@dataclass
class Settings:
    pitch: float=100.

def model(mid):
    mesh=NS(vertices=np.array([[0.,0,0],[1,0,0],[0,1,0]]),faces=np.array([[0,1,2]]),metadata={})
    return NS(model_id=mid,geometry=NS(trimesh_mesh=mesh,up_axis=2),transform=np.eye(4),fixture=None,source_unit='mm',surface_intent='AUTO',settings=Settings(),regions=set(),individual_path=False,visible=True)
class Workspace:
    def __init__(self): self.models=[model('a'),model('b')]; self.layout_config={'gap':100}; self.layout_locked=True; self.revision=1
    def ordered_models(self): return tuple(self.models)
    def get(self,mid): return next(m for m in self.models if m.model_id==mid)
@pytest.fixture
def state():
    s=StateManager(Workspace()); assert s.sync(); return s

def test_canonical(): assert fingerprint({'a':1,'b':2})==fingerprint({'b':2,'a':1})
@pytest.mark.parametrize('x',[float('nan'),float('inf'),np.array([np.nan]),np.array([object()])])
def test_invalid(x):
    with pytest.raises(ValueError): fingerprint(x)
def test_winding(state):
    a=state.workspace.models[0]; old=state.cell; a.geometry.trimesh_mesh.faces[:]=[[0,2,1]]; state.sync(); assert old!=state.cell

def test_bytes():
    x=np.arange(6); a=immutable_array(x); x[:]=0; assert a[-1]==5
    with pytest.raises(ValueError): a.setflags(write=True)
def test_endian(): assert fingerprint(np.array([1,2],dtype='<i4'))==fingerprint(np.array([1,2],dtype='>i4'))
def test_shape(): assert fingerprint(np.arange(4))!=fingerprint(np.arange(4).reshape(2,2))
def test_independent(state):
    a,b=state.workspace.models; state.route_states={'a':RouteState.READY,'b':RouteState.READY}; a.settings.pitch=50; state.sync(); assert state.route_states=={'a':RouteState.STALE,'b':RouteState.READY}
def test_locked_visibility(state):
    r=state.revision; state.workspace.models[0].visible=False; state.sync(); assert state.revision==r

def test_unlocked_visibility(state):
    state.workspace.layout_locked=False; state.sync(); r=state.revision; state.workspace.models[0].visible=False; state.sync(); assert state.revision>r

def test_aba(state):
    t=state.begin('review'); a=state.workspace.models[0]; a.settings.pitch=20; state.sync(); a.settings.pitch=100; state.sync(); assert not state.finish(t)
@pytest.mark.parametrize('closing,interrupted,cancelled',[ (a,b,c) for a in (False,True) for b in (False,True) for c in (False,True)])
def test_finish(state,closing,interrupted,cancelled):
    t=state.begin('review');
    if cancelled: state.cancel()
    assert state.finish(t,closing,interrupted)==(not any((closing,interrupted,cancelled))); assert not state.finish(t)
def test_foreign(state):
    t=state.begin('review'); other=StateManager(state.workspace); u=other.begin('review'); assert not state.finish(u); assert state.finish(t)
def test_review(state):
    r=NS(input_fingerprint=state.cell,revision=1); state.bind_review(r); assert state.review_current(r); state.workspace.models[0].transform[0,3]=2; assert not state.review_current(r)
def test_unbound_review(state):
    r=NS(revision=1); state.bind_review(r); assert not state.review_current(r)
def test_snapshot(state):
    a=state.snapshot('a'); state.workspace.models[0].geometry.trimesh_mesh.vertices[:]=10; assert a.vertices[0,0]==0

def test_profile(state):
    t=state.begin('review'); state.set_profile({'speed':450}); assert not state.finish(t)
def test_remove_readd(state):
    a=state.workspace.models.pop(0); t=state.begin('mount'); state.workspace.models.insert(0,a); assert not state.finish(t)
