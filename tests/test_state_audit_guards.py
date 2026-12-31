from types import SimpleNamespace as NS

import numpy as np
import pytest

from app.factory.region_edits import apply_region_edits, selection_token
from app.factory.workspace import PaintSettings, Workspace
from app.standard_state import export_problem, export_token, generation_key


def window():
    r = NS(get_path_target=lambda:'adaptive', get_spray_width_mm=lambda:100.,
           get_standoff_mm=lambda:150., get_direction=lambda:'horizontal',
           is_direction_flipped=lambda:False)
    w = NS(_model=NS(data=object()), _ribbon=r, _selected_regions={'TOP'},
           _current_routes=[NS(passes=[object()])], _last_params=object())
    w._route_generation_key=generation_key(w,None)
    return w

@pytest.mark.parametrize('field',['_worker','_load_worker','_coll_worker','_norm_worker'])
def test_busy_blocks_all_exports(field):
    w=window(); setattr(w,field,object()); assert 'processing' in export_problem(w,None)

@pytest.mark.parametrize('change',['pitch','standoff','region','model','profile','mode','direction','sweep'])
def test_generation_key_rejects_stale(change):
    w=window(); profile=None
    if change=='pitch': w._ribbon.get_spray_width_mm=lambda:120.
    if change=='standoff': w._ribbon.get_standoff_mm=lambda:200.
    if change=='region': w._selected_regions.add('LEFT')
    if change=='model': w._model.data=object()
    if change=='profile': profile={'radius':20}
    if change=='mode': w._ribbon.get_path_target=lambda:'conform'
    if change=='direction': w._ribbon.get_direction=lambda:'vertical'
    if change=='sweep': w._ribbon.is_direction_flipped=lambda:True
    assert 'Regenerate' in export_problem(w,profile)


def test_export_dialog_identity_and_clearance_failure():
    w=window(); token=export_token(w,None)
    assert export_problem(w,None,token) is None
    w._current_routes=[NS(passes=[object()])]
    assert 'dialog' in export_problem(w,None,token)
    w._clearance_failed=True
    assert export_problem(w,None,motion=False) is None
    assert 'Clearance' in export_problem(w,None,motion=True)


def test_empty_and_inactive():
    w=window(); w._current_routes=[NS(passes=[])]; assert 'Generate' in export_problem(w,None)
    w._factory_active=True; assert 'active' in export_problem(w,None)


def test_regions_preserve_other_settings_and_noop_revision():
    w=Workspace(); g=NS(bbox_min=np.zeros(3),bbox_max=np.ones(3),up_axis=2)
    a,b=w.make_instances('part.stl',g,2,PaintSettings())
    for m in (a,b): w.add(m)
    w.select([a.model_id,b.model_id]); a.regions={'TOP'}; b.regions={'LEFT'}
    w.set_individual_path([b.model_id],True,{'direction':'vertical','pitch_mm':200.})
    token=selection_token(w); apply_region_edits(w,token)
    assert selection_token(w)==token
    apply_region_edits(w,token,sweep='CCW')
    assert (a.regions,b.regions)==({'TOP'},{'LEFT'})
    assert (a.settings.direction,b.settings.direction)==('horizontal','vertical')
    assert b.settings.pitch_mm==200.
    with pytest.raises(ValueError): apply_region_edits(w,token,regions={'REAR'})
