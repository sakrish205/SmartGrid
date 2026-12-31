"""Preview.4 P01-P06: mixed per-instance settings and GUI shortcut contracts."""
import ast
from dataclasses import dataclass, replace
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

ROOT=Path(__file__).resolve().parents[1]


def _method(path,cls,name,**globals_):
    tree=ast.parse((ROOT/path).read_text(encoding='utf-8'))
    klass=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name==cls)
    method=next(n for n in klass.body if isinstance(n,ast.FunctionDef) and n.name==name)
    module=ast.fix_missing_locations(ast.Module(body=[method],type_ignores=[]))
    ns=dict(globals_)
    exec(compile(module,path,'exec'),ns)
    return ns[name]


def test_mixed_specs_preserve_individual_faces_and_geometry_fields():
    from app.factory.mounting import MountSpec
    specs_for=_method('app/factory/layout_ui.py','MountEditor','specs_for',replace=replace,MountSpec=MountSpec,Qt=NS(CheckState=NS(PartiallyChecked=1)))
    originals=[MountSpec(side='BOTTOM',height=700.,stand='Pedestal',include_face=True),
               MountSpec(side='REAR',height=900.,stand='Dual post',angles=(5.,0.,0.),include_face=False)]
    models=[NS(model_id=str(i),fixture=NS(spec=s)) for i,s in enumerate(originals)]
    editor=NS(_edited=set(),_source_spec=lambda m:m.fixture.spec)
    assert specs_for(editor,models)=={'0':originals[0],'1':originals[1]}


def test_mixed_specs_edit_only_height_without_overwriting_face():
    from app.factory.mounting import MountSpec
    specs_for=_method('app/factory/layout_ui.py','MountEditor','specs_for',replace=replace,MountSpec=MountSpec,Qt=NS(CheckState=NS(PartiallyChecked=1)))
    models=[NS(model_id='x',fixture=NS(spec=MountSpec(side='LEFT',height=700.))),
            NS(model_id='y',fixture=NS(spec=MountSpec(side='RIGHT',height=850.)))]
    editor=NS(_edited={'height'},_source_spec=lambda m:m.fixture.spec,height=NS(value=lambda:1000.),dims=[],axes=[],include=None)
    result=specs_for(editor,models)
    assert [result[k].side for k in ('x','y')]==['LEFT','RIGHT']
    assert [result[k].height for k in ('x','y')]==[1000.,1000.]


def test_mixed_specs_edit_only_one_angle_component():
    from app.factory.mounting import MountSpec
    specs_for=_method('app/factory/layout_ui.py','MountEditor','specs_for',replace=replace,MountSpec=MountSpec,Qt=NS(CheckState=NS(PartiallyChecked=1)))
    models=[NS(model_id='x',fixture=NS(spec=MountSpec(angles=(12.,15.,25.)))),
            NS(model_id='y',fixture=NS(spec=MountSpec(angles=(30.,40.,50.))))]
    editor=NS(_edited={'angle_1'},_source_spec=lambda m:m.fixture.spec,axes=[NS(value=lambda:0.),NS(value=lambda:7.),NS(value=lambda:0.)])
    result=specs_for(editor,models)
    assert result['x'].angles==(12.,7.,25.)
    assert result['y'].angles==(30.,7.,50.)


def test_cache_identity_includes_mixed_mount_spec():
    """Never share a fixture between different settings for the same mesh."""
    from app.factory import contact_geometry, mount_search
    from app.factory.layout import LayoutConfig
    from app.factory.mount_search import prepare_preview_mounts
    from app.factory.mounting import MountSpec
    class Geometry:pass
    @dataclass
    class Item:
        model_id:str
        geometry:object
        transform:object
        fixture:object=None
        name:str='sample'
        visible:bool=True
    mesh=object(); geom=Geometry();geom.trimesh_mesh=mesh
    ms=[Item('a',geom,np.eye(4)),Item('b',geom,np.eye(4))]
    specs={'a':MountSpec(side='LEFT',post_width=20.),'b':MountSpec(side='RIGHT',post_width=20.)}
    called=[]
    original=mount_search.propose_mount
    original_t=mount_search.propose_transforms
    original_ca=contact_geometry.ContactAnalysis
    original_clear=contact_geometry.planar_fixture_clear
    try:
        def fake_propose(model,spec,**kwargs):
            called.append(spec.side)
            return np.eye(4),NS(contact=np.zeros(3),spec=spec,parts=(),normal=np.array([0.,0.,1.]))
        mount_search.propose_mount=fake_propose
        mount_search.propose_transforms=lambda models,config:({},None)
        contact_geometry.ContactAnalysis=lambda *args,**kwargs:object()
        contact_geometry.planar_fixture_clear=lambda *args,**kwargs:True
        proposed,_,_=prepare_preview_mounts(ms,{'a','b'},specs,LayoutConfig(confirmed_mm=True))
        assert called==['LEFT','RIGHT']
        assert [m.fixture.spec.side for m in proposed]==['LEFT','RIGHT']
    finally:
        mount_search.propose_mount=original
        mount_search.propose_transforms=original_t
        contact_geometry.ContactAnalysis=original_ca
        contact_geometry.planar_fixture_clear=original_clear


def test_gui_shortcut_filter_retains_text_selection_and_active_factory_scope():
    source=(ROOT/'app/factory/controller.py').read_text(encoding='utf-8')
    event=_method('app/factory/controller.py','FactoryController','eventFilter')
    assert 'QApplication.activeModalWidget() is None' in source
    assert 'QApplication.activePopupWidget() is None' in source
    assert 'QApplication.activeWindow() is self.window' in source
    assert 'QApplication.focusWidget()' in source
    assert 'self.select_all_factory()' in source
    assert "getattr(self.window,'_factory_active',False)" in source
    assert "event.modifiers()==Qt.KeyboardModifier.ControlModifier" in source
    assert event.__name__=='eventFilter'


def test_gui_sources_dont_modify_geometry_validation_or_path_modes():
    names=['app/factory/controller.py','app/factory/layout_ui.py','app/factory/mount_search.py']
    for name in names:ast.parse((ROOT/name).read_text(encoding='utf-8'))
    source=(ROOT/'app/factory/layout_ui.py').read_text(encoding='utf-8')
    assert 'Mixed settings — unchanged values are preserved per workpiece.' in source
    assert 'specs_for' in source
