from types import SimpleNamespace

import numpy as np
import pytest

from app.factory.workspace import (
    PaintSettings,
    Workpiece,
    Workspace,
    rigid_matrix,
    world_bounds,
)


def geometry(up=2):
    return SimpleNamespace(bbox_min=np.array([-2.,-3.,-4.]),bbox_max=np.array([3.,5.,7.]),up_axis=up)

@pytest.mark.parametrize('up',[0,1,2])
def test_instances(up):
    w=Workspace(); g=geometry(up); defaults=PaintSettings(); items=w.make_instances('bumper.stl',g,3,defaults)
    for m in items: w.add(m)
    assert len({m.model_id for m in items})==3
    assert len({m.name for m in items})==3
    assert all(m.geometry is g for m in items)
    assert all(np.isclose(world_bounds(m)[0][2],0) for m in items)
    for a,b in zip(items,items[1:]): assert world_bounds(a)[1][0]<world_bounds(b)[0][0]
    assert np.allclose(items[0].transform[:3,:3] @ np.eye(3)[up], [0,0,1])
    items[0].settings.pitch_mm=42; items[0].regions.add('TOP')
    assert items[1].settings.pitch_mm==defaults.pitch_mm and not items[1].regions
    assert not np.shares_memory(items[0].transform,items[1].transform)
    extra=w.make_instances('bumper.stl',g,1,defaults)[0]
    assert extra.name not in {m.name for m in items}
    assert world_bounds(extra)[0][0]>world_bounds(items[-1])[1][0]

def test_lifecycle():
    w=Workspace(); a,b=w.make_instances('a.stl',geometry(),2,PaintSettings())
    w.add(a);w.add(b); assert w.active is a
    with pytest.raises(ValueError): w.add(a)
    w.activate(b.model_id);w.set_visible(b.model_id,False);assert w.active is b
    w.rename(b.model_id,'Panel');assert b.name=='Panel'
    with pytest.raises(ValueError): w.rename(b.model_id,' ')
    w.remove(b.model_id);assert w.active is a
    w.clear();assert w.active is None and not w.ordered_models()
    with pytest.raises(KeyError):w.activate('missing')

@pytest.mark.parametrize('bad',[np.zeros((4,4)),np.eye(3),np.full((4,4),np.nan),np.diag([-1,1,1,1]),np.diag([2,1,1,1])])
def test_invalid_transform(bad):
    with pytest.raises(ValueError):rigid_matrix(bad)

@pytest.mark.parametrize('quantity',[0,100,1.5,True])
def test_invalid_quantity(quantity):
    with pytest.raises(ValueError):Workspace().make_instances('a.stl',geometry(),quantity,PaintSettings())

def test_transform_copy():
    w=Workspace();m=w.make_instances('a.stl',geometry(),1,PaintSettings())[0];w.add(m)
    t=np.eye(4); t[0,3]=5;w.set_transform(m.model_id,t);t[0,3]=9
    assert m.transform[0,3]==5 and m.revision==1

def test_duplicate_names_rejected():
    w=Workspace(); a,b=w.make_instances('bumper.stp.stl',geometry(),2,PaintSettings()); w.add(a);w.add(b)
    assert a.name=='01 — bumper' and b.name=='02 — bumper'
    with pytest.raises(ValueError): w.rename(b.model_id,a.name.upper())
    assert b.name=='02 — bumper'

@pytest.mark.parametrize('aspect,expected',[(2,28.0),(0.5,112.0)])
def test_parallel_fit(aspect,expected):
    from app.factory.workspace import parallel_fit
    center,scale=parallel_fit([0,100,0,10,0,20],[0,-1,0],[0,0,1],aspect)
    np.testing.assert_allclose(center,[50,5,10]); assert scale==pytest.approx(expected)

@pytest.mark.parametrize('removed',[0,1,2])
def test_compact_preview_after_removal(removed):
    w=Workspace(); items=w.make_instances('a.stl',geometry(),3,PaintSettings())
    for m in items: w.add(m)
    w.remove(items[removed].model_id)
    remaining=w.ordered_models(); snapshots=[(m.model_id,m.transform.copy(),m.settings) for m in remaining]
    w.compact_preview()
    cursor=0.
    for m,(mid,t,settings) in zip(w.ordered_models(),snapshots):
        lo,hi=world_bounds(m)
        assert lo[0]-cursor==pytest.approx(max(float(np.max(hi-lo))*.15,1e-6))
        np.testing.assert_allclose(m.transform[:3,:3],t[:3,:3]); np.testing.assert_allclose(m.transform[1:3,3],t[1:3,3])
        assert m.model_id==mid and m.settings is settings
        cursor=hi[0]

def test_isolate_restore_preserves_hidden_state():
    w=Workspace(); a,b,c=w.make_instances('a.stl',geometry(),3,PaintSettings())
    for m in (a,b,c): w.add(m)
    w.set_visible(c.model_id,False); w.isolate(b.model_id)
    assert w.isolated and [m.visible for m in (a,b,c)]==[False,True,False]
    w.restore_visibility()
    assert not w.isolated and [m.visible for m in (a,b,c)]==[True,True,False]

def test_show_all_exits_isolation():
    w=Workspace(); a,b=w.make_instances('a.stl',geometry(),2,PaintSettings())
    for m in (a,b): w.add(m)
    w.isolate(a.model_id); w.show_all()
    assert not w.isolated and a.visible and b.visible

def test_remove_while_isolated_restores_remaining():
    w=Workspace(); a,b=w.make_instances('a.stl',geometry(),2,PaintSettings())
    for m in (a,b): w.add(m)
    w.isolate(a.model_id); w.remove(a.model_id)
    assert not w.isolated and b.visible and w.active is b

@pytest.mark.parametrize('hidden',[0,1,2])
def test_visibility_compaction(hidden):
    w=Workspace(); items=w.make_instances('body.stl',geometry(),3,PaintSettings())
    for m in items: w.add(m)
    snapshot=items[hidden].transform.copy()
    w.set_visible(items[hidden].model_id,False); w.compact_preview()
    visible=[m for m in items if m.visible]; cursor=0.
    for m in visible:
        lo,hi=world_bounds(m); assert lo[0]-cursor==pytest.approx(max(float(np.max(hi-lo))*.15,1e-6)); cursor=hi[0]
    np.testing.assert_array_equal(items[hidden].transform,snapshot)
    w.set_visible(items[hidden].model_id,True); w.compact_preview()
    assert all(world_bounds(a)[1][0]<world_bounds(b)[0][0] for a,b in zip(items,items[1:]))

def test_selection_and_remove():
    w=Workspace(); a,b,c=w.make_instances('body.stl',geometry(),3,PaintSettings())
    for m in (a,b,c): w.add(m)
    w.select([a.model_id,c.model_id],c.model_id); assert w.active is c
    w.remove(c.model_id); assert w.active is a and w.selected_ids=={a.model_id}
    w.clear(); assert not w.selected_ids

def test_toggle_selected_only():
    w=Workspace(); a,b,c=w.make_instances('body.stl',geometry(),3,PaintSettings())
    for m in (a,b,c): w.add(m)
    w.set_visible(c.model_id,False); w.toggle_visibility([a.model_id]); assert not a.visible and b.visible and not c.visible
    w.toggle_visibility([a.model_id]); assert a.visible and b.visible and not c.visible

def test_group_isolate_restore():
    w=Workspace(); a,b,c=w.make_instances('body.stl',geometry(),3,PaintSettings())
    for m in (a,b,c): w.add(m)
    w.set_visible(c.model_id,False); w.isolate_many([b.model_id,c.model_id]); w.compact_preview()
    assert [m.visible for m in (a,b,c)]==[False,True,True]
    w.restore_visibility(); w.compact_preview(); assert [m.visible for m in (a,b,c)]==[True,True,False]

def test_all_hidden_compact_no_change():
    w=Workspace(); a=w.make_instances('body.stl',geometry(),1,PaintSettings())[0]; w.add(a)
    w.set_visible(a.model_id,False); revision=w.revision; w.compact_preview(); assert w.revision==revision

def test_compaction_idempotent():
    w=Workspace(); items=w.make_instances('body.stl',geometry(),3,PaintSettings())
    for m in items: w.add(m)
    w.compact_preview(); revision=w.revision; w.compact_preview(); assert w.revision==revision


def test_a5_quantity_clamps_and_commits_text():
    import ast
    from pathlib import Path
    tree=ast.parse((Path(__file__).resolve().parents[1]/'app/factory/controller.py').read_text(encoding='utf-8'))
    node=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='change_quantity')
    ns={};exec(compile(ast.Module(body=[node],type_ignores=[]),'quantity','exec'),ns)
    class Spin:
        n=1
        committed=0
        def interpretText(self): self.committed+=1
        def minimum(self): return 1
        def maximum(self): return 99
        def value(self): return self.n
        def setValue(self,v): self.n=v
    q=Spin(); step=ns['change_quantity']
    step(q,-1); assert q.n==1
    step(q,1); assert q.n==2
    q.n=99;step(q,1);assert q.n==99 and q.committed==3


def test_a5_fixed_sidebar_and_shared_menu_contract():
    from pathlib import Path
    src=(Path(__file__).resolve().parents[1]/'app/factory/controller.py').read_text(encoding='utf-8')
    assert 'QDockWidget' not in src and 'addDockWidget' not in src
    assert 'self.panel.setFixedWidth(260)' not in src
    assert 'SidebarLayout(self)' in src
    assert 'self.container_layout.addWidget(self.scene,1)' not in src
    context=src.split('    def context_menu(self,menu):',1)[1].split('    def manage',1)[0]
    assert 'Show All' not in context and 'Workpiece Manager' not in context
    assert 'self.delete_action.setShortcut(\'Delete\')' in src
    assert 'self.perform_action(\'Remove\')' in src
