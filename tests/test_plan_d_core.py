import json
import sqlite3
from contextlib import closing
from dataclasses import replace
from pathlib import Path
from uuid import uuid4
from zipfile import ZipFile

import numpy as np
import pytest

from app.export import factory_adapter as ex
from app.factory.c22_transfers import Transfer
from app.project import store
from app.project.actions import ActionState
from tests.test_factory_c2_routes import repo, result


def test_project_roundtrip(tmp_path):
    asset=tmp_path/'source.stl';asset.write_bytes(b'original geometry'*100)
    h=store.digest_file(asset);pid=str(uuid4());path=tmp_path/'Bumper.sgproj'
    s=store.Snapshot.capture(pid,'factory',1,{'pitch':50},[h]);store.create(path,s,{h:asset})
    assert store.read(path)==s
    asset.unlink();s2=store.Snapshot.capture(pid,'factory',2,{'pitch':75},[h]);store.save(path,s2,{},1)
    assert store.read(path)==s2
    renamed=tmp_path/'Renamed.sgproj';path.rename(renamed)
    store.extract_asset(renamed,h,asset);assert store.digest_file(asset)==h
    assert not list(tmp_path.glob('*.sgproj-journal'))


def test_failed_transaction_and_conflict(tmp_path):
    p=tmp_path/'p.sgproj';pid=str(uuid4());s=store.Snapshot.capture(pid,'standard',1,{'pitch':50});store.create(p,s,{})
    bad=store.Snapshot.capture(pid,'standard',2,{'pitch':75},['a'*64])
    with pytest.raises(store.ProjectError):store.save(p,bad,{},1)
    assert store.read(p)==s
    with pytest.raises(store.ProjectError):store.save(p,replace(s,revision=2),{},0)
    with pytest.raises(store.ProjectError):store.save(p,replace(s,mode='factory',revision=2),{},1)
    assert store.read(p)==s
    with pytest.raises(FileExistsError):store.create(p,s,{})


def test_corrupt_asset(tmp_path):
    p=tmp_path/'p.sgproj';a=tmp_path/'asset';a.write_bytes(b'1234');h=store.digest_file(a)
    s=store.Snapshot.capture(str(uuid4()),'standard',0,{},[h]);store.create(p,s,{h:a})
    with closing(sqlite3.connect(p)) as c, c:c.execute('UPDATE chunks SET payload=?',(b'0000',))
    with pytest.raises(store.ProjectError,match='integrity'):store.read(p)


def test_reject_trigger(tmp_path):
    p=tmp_path/'p.sgproj';s=store.Snapshot.capture(str(uuid4()),'standard',0,{});store.create(p,s,{})
    with closing(sqlite3.connect(p)) as c, c:c.execute('CREATE TRIGGER bad AFTER UPDATE ON project BEGIN SELECT 1; END')
    with pytest.raises(store.ProjectError,match='schema'):store.read(p)


def test_asset_cleanup(tmp_path):
    p=tmp_path/'p.sgproj';a=tmp_path/'asset';a.write_bytes(b'1234');h=store.digest_file(a)
    s=store.Snapshot.capture(str(uuid4()),'standard',0,{},[h]);store.create(p,s,{h:a})
    s2=replace(s,revision=1,assets=());store.save(p,s2,{},0);assert store.read(p)==s2
    with closing(sqlite3.connect(p)) as c, c:assert c.execute('SELECT count(*) FROM chunks').fetchone()==(0,)


def test_action_isolation_and_save_order(tmp_path):
    a=ActionState('a','standard',{'pitch':50},tmp_path/'a.sgproj')
    b=ActionState('b','factory',{'pitch':100},tmp_path/'b.sgproj')
    a.commit({'pitch':75});t=a.start_save();a.commit({'pitch':80});assert a.start_save() is None
    assert a.finish_save(t,True) and a.dirty
    t2=a.start_save();assert t2.revision==2 and t2.destination.name=='a.sgproj'
    assert not b.finish_save(t2,True) and not b.dirty
    with pytest.raises(RuntimeError):a.bind_saved_destination(tmp_path/'new.sgproj',2)
    a.finish_save(t2,True);assert not a.dirty


def test_undo_view_and_export():
    a=ActionState('a','standard',{'pitch':50,'camera':1})
    a.commit({'pitch':75,'camera':1});a.commit({'pitch':75,'camera':2},category='camera',undoable=False)
    assert not a.commit({},category='export');assert a.revision==2
    assert a.undo(lambda old,current:{**old,'camera':current['camera']})
    assert a.state=={'pitch':50,'camera':2} and a.revision==3
    assert not a.undo(lambda old,current:old)


def test_failed_undo_retains_record():
    a=ActionState('a','factory',0);a.commit(1)
    def fail(*_):raise ValueError('restore failure')
    with pytest.raises(ValueError):a.undo(fail)
    assert a.state==1 and a.undo_record is not None and a.revision==1


def ready(repo):
    w=repo.state.workspace;w.c1=repo.state
    for i,m in enumerate(w.models):m.name=m.model_id;m.transform[:3,3]=[i*100,0,0]
    w.models[1].settings.pitch_mm=75
    t,j=repo.begin(w.models,None);assert repo.finish(t,j,{x.model_id:result(x) for x in j},{})
    return w


def test_factory_neutral_and_pack(repo,tmp_path):
    w=ready(repo);t=Transfer('a','b',np.array([[1.,0,0],[100.,0,0]]),99.)
    c=ex.prepare(w,repo,['b','a'],None,current_transfers=(t,))
    assert c.routes[1].passes[0].points[0,0]==100
    assert c.workpieces[1]['pitch_mm']==75 and not c.gaps
    assert c.routes[0].connections[0].process_state.gun_on is False
    p=tmp_path/'f.json';ex.export(c,'json',p);j=json.loads(p.read_text());assert j['factory']['execution_authority'] is False
    assert j['routes'][0]['connections'][0]['to_pass_id']==c.routes[1].passes[0].id
    p=tmp_path/'f.csv';ex.export(c,'csv',p);assert 'inter_workpiece_transfer' in p.read_text()
    p=tmp_path/'f.zip';ex.export(c,'full_pack',p)
    with ZipFile(p) as z:
        m=json.loads(z.read('manifest.json'));assert set(m['exported'])=={'JSON','CSV','STL','CAD_DXF'} and len(m['blocked'])==7
    for k in ex.OLP_FORMATS:
        if k!='cad_dxf':
            with pytest.raises(ValueError):ex.export(c,k,tmp_path/'blocked')
    assert not (tmp_path/'blocked').exists()


def test_factory_gap_and_stale(repo):
    w=ready(repo);c=ex.prepare(w,repo,['a','b'],None);assert c.gaps==((0,1),)
    w.models[0].settings.pitch_mm=55
    with pytest.raises(ValueError,match='stale'):ex.prepare(w,repo,['a'],None)
