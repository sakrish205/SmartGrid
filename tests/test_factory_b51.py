"""B5.1: provisional B4 Apply, atomic async handoff and authoritative Review."""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
import pytest
import trimesh

from app.factory import mount_search, validation
from app.factory.mounting import MountSpec, box_part, propose_mount
from app.factory.validation import Status, validate_layout
from tests.test_factory_b3_shutdown import method
from tests.test_factory_layout import configure, workspace


def selected_workspace(n=2,mesh=None):
    w=workspace(n,mesh); configure(w)
    ids=tuple(m.model_id for m in w.ordered_models()); w.select(ids)
    return w,ids


def preview(w,ids,spec=MountSpec()):
    return mount_search.prepare_preview_mounts(w.ordered_models(),ids,spec,w.layout_config)


@pytest.mark.parametrize('stand',['Pedestal','Dual post','Frame'])
def test_fast_preview_matches_b4_and_reuses_shared_source(monkeypatch,stand):
    w,ids=selected_workspace(3)
    spec=MountSpec(side='RIGHT',stand=stand,angles=(30.,15.,0.))
    expected=[]
    for m in w.ordered_models():
        expected.append(propose_mount(m,spec))
    original=mount_search.propose_mount; calls=[]
    def count(*a,**k):
        calls.append(a[0].model_id); return original(*a,**k)
    monkeypatch.setattr(mount_search,'propose_mount',count)
    monkeypatch.setattr(validation,'validate_model',Mock(side_effect=AssertionError('Review must not run during Apply')))
    result=preview(w,ids,spec)
    assert len(calls)==1
    assert all(m.fixture is None for m in w.ordered_models())
    proposals,_,_=result
    assert all(m.fixture is proposals[0].fixture for m in proposals)
    for m,(T,fixture) in zip(proposals,expected):
        np.testing.assert_allclose(m.transform,T,atol=1e-9)
        np.testing.assert_allclose(m.fixture.contact,fixture.contact,atol=1e-9)
        assert m.fixture.face_ids==fixture.face_ids
        for a,b in zip(m.fixture.parts,fixture.parts):
            np.testing.assert_allclose(a.vertices,b.vertices,atol=1e-9)
    w.commit_preview_mounts(result,ids,w.revision)
    assert w.layout_report.status==Status.NOT_CHECKED
    assert all(m.fixture is not None for m in w.ordered_models())


def test_cancelled_preview_keeps_previous_fixture(monkeypatch):
    w,ids=selected_workspace(2)
    w.commit_preview_mounts(preview(w,ids),ids,w.revision)
    before=tuple((m.fixture,m.transform.copy()) for m in w.ordered_models())
    real=mount_search.propose_mount; flag=[False]
    def cancel_after(*args,**kwargs):
        result=real(*args,**kwargs); flag[0]=True; return result
    monkeypatch.setattr(mount_search,'propose_mount',cancel_after)
    with pytest.raises(InterruptedError):
        mount_search.prepare_preview_mounts(w.ordered_models(),ids,MountSpec(stand='Frame'),w.layout_config,lambda:flag[0])
    for m,(fixture,T) in zip(w.ordered_models(),before):
        assert m.fixture is fixture; np.testing.assert_array_equal(m.transform,T)


def test_cancelled_search_does_not_start_geometry():
    w,_=selected_workspace(1)
    with pytest.raises(InterruptedError): propose_mount(w.active,MountSpec(),cancelled=lambda:True)


@pytest.mark.parametrize('change',['selection','revision','locked','visibility'])
def test_stale_preview_never_commits(change):
    w,ids=selected_workspace(2); revision=w.revision
    # Workers receive independent records, not live mutable instances.
    snapshot=tuple(replace(m,transform=m.transform.copy(),settings=replace(m.settings)) for m in w.ordered_models())
    result=mount_search.prepare_preview_mounts(snapshot,ids,MountSpec(),w.layout_config)
    if change=='selection': w.select(ids[:1])
    elif change=='revision': w.revision+=1
    elif change=='locked': w.layout_locked=True
    else: w.get(ids[0]).visible=False
    before=tuple(m.transform.copy() for m in w.ordered_models())
    with pytest.raises(ValueError): w.commit_preview_mounts(result,ids,revision)
    assert all(m.fixture is None for m in w.ordered_models())
    for m,T in zip(w.ordered_models(),before): np.testing.assert_array_equal(m.transform,T)


def test_review_reuses_exact_duplicate_check_and_remaps_each_finding(monkeypatch):
    w,ids=selected_workspace(2); w.commit_preview_mounts(preview(w,ids),ids,w.revision)
    # Deliberately create a penetrative shared support; Review must reject BOTH.
    f=w.active.fixture; p=next(x for x in f.parts if x.name=='pad')
    bad=box_part('pad',p.centre-2*p.rotation[:,2],2*p.half,p.rotation)
    fixture=replace(f,parts=tuple(bad if x is p else x for x in f.parts))
    for m in w.ordered_models(): m.fixture=fixture
    w.configure_layout(w.layout_config,True)
    real=validation.validate_model; calls=[]
    def count(model,*a): calls.append(model.model_id); return real(model,*a)
    monkeypatch.setattr(validation,'validate_model',count)
    r=validate_layout(w.ordered_models(),w.layout_config,True,w.revision)
    assert r.status==Status.INVALID and len(calls)==1
    for m in w.ordered_models():
        own=[x for x in r.findings if x.model_id==m.model_id and x.status==Status.INVALID]
        assert own and all(x.message.startswith(m.name+': ') for x in own)


def test_review_checks_group_clearance_even_with_shared_fixture(monkeypatch):
    w,ids=selected_workspace(2); w.commit_preview_mounts(preview(w,ids),ids,w.revision)
    w.configure_layout(w.layout_config,True)
    # Force an overlapping pose in a pure-state test; normal UI cannot edit locked poses.
    w.get(ids[1]).transform=w.get(ids[0]).transform.copy()
    r=validate_layout(w.ordered_models(),w.layout_config,True,w.revision)
    assert r.status==Status.INVALID and any('clearance violation' in f.message for f in r.findings)


def test_review_different_pose_or_fixture_not_reused(monkeypatch):
    w,ids=selected_workspace(2); w.commit_preview_mounts(preview(w,ids),ids,w.revision)
    w.configure_layout(w.layout_config,True)
    w.get(ids[1]).transform[2,3]+=1.
    real=validation.validate_model; calls=[]
    def count(model,*a): calls.append(model.model_id); return real(model,*a)
    monkeypatch.setattr(validation,'validate_model',count)
    r=validate_layout(w.ordered_models(),w.layout_config,True,w.revision)
    assert len(calls)==2 and r.status==Status.INVALID


def test_open_shell_stays_uncertain():
    mesh=trimesh.creation.box(extents=[1800.,500.,600.]); mesh.update_faces(np.arange(len(mesh.faces))!=0)
    w,ids=selected_workspace(2,mesh); w.commit_preview_mounts(preview(w,ids,MountSpec(side='TOP')),ids,w.revision)
    w.configure_layout(w.layout_config,True)
    r=validate_layout(w.ordered_models(),w.layout_config,True,w.revision)
    assert r.status in (Status.UNCERTAIN,Status.INVALID)
    assert {f.model_id for f in r.findings if 'containment cannot be certified' in f.message}==set(ids)


def test_cancelled_review_does_not_return_valid():
    w,ids=selected_workspace(2); w.commit_preview_mounts(preview(w,ids),ids,w.revision)
    w.configure_layout(w.layout_config,True)
    with pytest.raises(InterruptedError):
        validate_layout(w.ordered_models(),w.layout_config,True,cancelled=lambda:True)


def test_cancelled_controller_review_clears_even_queued_success():
    panel=NS(sync=Mock(),_show_message=Mock())
    w=NS(invalidate_layout=Mock())
    c=NS(validation_worker=NS(isInterruptionRequested=lambda:True,deleteLater=Mock()),validation_dialog=None,closing=False,workspace=w,refresh=Mock(),setup_panel=panel)
    method('app/factory/controller.py','FactoryController','_validation_finished')(c)
    assert c.validation_worker is None
    w.invalidate_layout.assert_called_once(); panel._show_message.assert_called_once()


def test_worker_cancelled_commit_does_not_write():
    job=NS(isInterruptionRequested=lambda:True,deleteLater=Mock(),ids=('x',),revision=1)
    c=NS(mount_worker=job,_mount_result=object(),_mount_error=None,_mount_next=False,closing=False,
         workspace=NS(commit_preview_mounts=Mock()),setup_panel=NS(mount_completed=Mock()),refresh=Mock(),fit_all=Mock())
    method('app/factory/controller.py','FactoryController','_mount_finished')(c)
    c.workspace.commit_preview_mounts.assert_not_called(); c.fit_all.assert_not_called()
    c.setup_panel.mount_completed.assert_called_once()


def test_no_modal_candidate_or_review_popup():
    import ast
    root=Path(__file__).resolve().parents[1]
    tree=ast.parse((root/'app/factory/controller.py').read_text(encoding='utf-8'))
    cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='FactoryController')
    for name in ('apply_mount','start_validation','_validation_finished'):
        fn=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name==name)
        text=ast.unparse(fn)
        assert 'QProgressDialog' not in text and 'show_validation_report(' not in text
    source=(root/'app/factory/layout_ui.py').read_text(encoding='utf-8')
    assert 'self.tabs.setEnabled(not self.controller.busy)' in source and 'self.cancel_operation.setEnabled(not stopping)' in source
    assert 'self.setEnabled(not self.controller.busy)' not in source
