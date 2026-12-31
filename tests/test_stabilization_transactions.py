"""Regression for stabilization boundaries; no native GUI dependency."""
import os
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from app import standard_state
from app.export.transactions import transactional_export
from app.factory.d_export_ui import request_identity
from app.factory.region_edits import apply_region_edits, selection_token
from app.recent_models import path_status
from tests.test_factory_b3_shutdown import method
from tests.test_factory_c2_routes import repo
from tests.test_plan_d_export_ui import controller
from tests.test_state_audit_guards import window


def test_stage_keeps_destination_on_writer_failure(tmp_path):
    path = tmp_path/'Existing.mod'; path.write_text('original')
    @transactional_export()
    def writer(routes, filepath):
        assert Path(filepath).name == path.name
        Path(filepath).write_text('partial')
        raise OSError('write failure')
    with pytest.raises(OSError, match='write failure'): writer([], filepath=path)
    assert path.read_text() == 'original'
    assert list(tmp_path.iterdir()) == [path]


def test_stage_rejects_empty_output(tmp_path):
    path = tmp_path/'new.json'
    @transactional_export()
    def writer(routes, filepath): Path(filepath).touch()
    with pytest.raises(ValueError, match='empty'): writer([], path)
    assert not path.exists() and not list(tmp_path.iterdir())


def test_stage_success_preserves_native_basename(tmp_path):
    path = tmp_path/'PART.ls'; path.write_text('old')
    @transactional_export()
    def writer(routes, filepath): Path(filepath).write_text(Path(filepath).stem)
    writer([], path)
    assert path.read_text() == 'PART'
    assert list(tmp_path.iterdir()) == [path]


@pytest.mark.parametrize('existing',[True,False])
def test_companion_second_commit_failure_rolls_back(tmp_path, monkeypatch, existing):
    a,b=tmp_path/'Part.tid',tmp_path/'Part.tip'
    if existing: a.write_text('a-old'); b.write_text('b-old')
    @transactional_export(companions=('.tid','.tip'))
    def writer(routes, filepath):
        p=Path(filepath); p.with_suffix('.tid').write_text('a-new'); p.with_suffix('.tip').write_text('b-new')
    replace=os.replace
    def inject(src,dst):
        if Path(dst)==b: raise OSError('locked companion')
        replace(src,dst)
    monkeypatch.setattr(os,'replace',inject)
    with pytest.raises(OSError,match='locked companion'): writer([],a)
    if existing: assert (a.read_text(),b.read_text())==('a-old','b-old')
    else: assert not a.exists() and not b.exists()
    assert set(tmp_path.iterdir()) == ({a,b} if existing else set())


def test_retired_worker_remains_busy_until_native_finish():
    running=[True]; w=window(); w._zombie_workers=[]
    worker=NS(isRunning=lambda:running[0],deleteLater=Mock())
    w._worker=worker; standard_state.retire(w,'_worker')
    assert w._worker is None and standard_state.busy(w)
    standard_state.reap(w); worker.deleteLater.assert_not_called()
    assert 'processing' in standard_state.export_problem(w,None)
    running[0]=False; standard_state.reap(w)
    worker.deleteLater.assert_called_once(); assert not standard_state.busy(w)


@pytest.mark.parametrize('status',[standard_state.CheckStatus.PENDING,standard_state.CheckStatus.FLAGGED,standard_state.CheckStatus.FAILED,standard_state.CheckStatus.STALE])
def test_motion_check_is_fail_closed_but_neutral_allowed(status):
    w=window(); w._clearance_status=status
    assert standard_state.export_problem(w,None,motion=True)
    assert standard_state.export_problem(w,None,motion=False) is None


def test_factory_export_request_detects_route_or_profile_change(repo):
    c=controller(repo); token=request_identity(c,'all',None)
    assert token==request_identity(c,'all',None)
    c.workspace.models[0].settings.pitch_mm+=1
    assert token!=request_identity(c,'all',None)


def test_modal_region_edit_rejects_unversioned_change_and_invalid_name():
    import numpy as np

    from app.factory.workspace import PaintSettings, Workspace
    w=Workspace(); g=NS(bbox_min=np.zeros(3),bbox_max=np.ones(3),up_axis=2)
    a,b=w.make_instances('part.stl',g,2,PaintSettings())
    for model in (a,b): w.add(model)
    w.select([b.model_id]); token=selection_token(w); before=set(b.regions)
    with pytest.raises(ValueError,match='Unknown'): apply_region_edits(w,token,regions={'INVALID'})
    assert b.regions==before
    b.settings.pitch_mm+=1
    with pytest.raises(ValueError,match='changed'): apply_region_edits(w,token,regions={'TOP'})
    assert b.regions==before


def test_recent_permission_failure_is_not_missing(tmp_path,monkeypatch):
    assert path_status(tmp_path/'missing.stl')=='missing'
    p=tmp_path/'model.stl'; p.touch(); assert path_status(p)=='available'
    def denied(*args,**kwargs): raise PermissionError('access denied')
    with monkeypatch.context() as m:
        m.setattr(os,'stat',denied)
        actual=path_status(p)
    assert actual=='unavailable'


@pytest.mark.parametrize('slot,args,handler',[('_load_ready_slot',(object(),),'_on_load_ready'),('_load_cancelled_slot',(),'_on_load_cancelled'),('_load_error_slot',('error',),'_on_load_error'),('_generation_error_slot',('error',),'_on_route_error')])
def test_old_queued_signal_does_not_release_current_owner(slot,args,handler):
    old,new=object(),object(); h=Mock(); w=NS(_closing=False,_load_worker=new,_worker=new,sender=lambda:old)
    setattr(w,handler,h)
    callback=method('app/main_window.py','MainWindow',slot)
    callback(w,*args); h.assert_not_called()
    w.sender=lambda:new; callback(w,*args); h.assert_called_once_with(*args)


def test_all_workers_includes_factory_and_retired():
    a,b,c,d=object(),object(),object(),object()
    w=NS(_worker=a,_zombie_workers=[b],_factory=NS(mount_worker=c,c2_ui=NS(worker=d)))
    assert standard_state.all_workers(w)==(a,b,c,d)


def test_companion_failed_rollback_retains_recovery(tmp_path, monkeypatch):
    a,b=tmp_path/'Part.tid',tmp_path/'Part.tip'
    a.write_text('a-old'); b.write_text('b-old')
    @transactional_export(companions=('.tid','.tip'))
    def writer(routes, filepath):
        p=Path(filepath); p.with_suffix('.tid').write_text('a-new'); p.with_suffix('.tip').write_text('b-new')
    replace=os.replace
    def inject(src,dst):
        if Path(dst)==b or Path(src).name.startswith('backup-'):
            raise OSError('locked')
        replace(src,dst)
    monkeypatch.setattr(os,'replace',inject)
    with pytest.raises(RuntimeError,match='recovery files retained'): writer([],a)
    recovery=list(tmp_path.glob('.smartgrid-stage-*'))
    assert len(recovery)==1 and (recovery[0]/'backup-0').read_text()=='a-old'
    assert b.read_text()=='b-old'
