"""V7.5 Preview.5: position-only force lock, strict readiness, stale review and safety gates."""
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from app.factory.layout import LayoutConfig
from app.factory.validation import Finding, Report, Status
from app.factory.workspace import Workspace
from tests.test_factory_layout import configure
from tests.test_factory_layout import workspace as make_workspace


def ready_workspace(n=3):
    w=make_workspace(n)
    configure(w)
    return w


def test_5a_readiness_includes_hidden_models():
    w=ready_workspace(2)
    w.ordered_models()[1].visible=False
    eligible,reasons=w.lock_readiness()
    assert not eligible and len(reasons)>=2
    assert any('mounting fixture' in x for x in reasons)


def test_5a_readiness_empty_workspace():
    ok,reasons=Workspace().lock_readiness()
    assert not ok and any('No workpieces' in s for s in reasons)


def test_5b_force_lock_preserves_all_instance_positions_and_selection():
    w=ready_workspace(3)
    w.select([w.ordered_models()[0].model_id]); before=[m.transform.copy() for m in w.ordered_models()]
    selected=w.selected_ids.copy(); rev=w.revision
    w.configure_layout(w.layout_config, True, force_positions=True)
    assert w.layout_locked and w.revision==rev+1 and w.selected_ids==selected
    for m,t in zip(w.ordered_models(),before): np.testing.assert_array_equal(m.transform,t)
    assert w.layout_report.status==Status.NOT_CHECKED
    assert w.preview_eligibility()[0] is False


def test_5b_cannot_force_lock_without_units_or_models():
    w=Workspace()
    with pytest.raises(ValueError,match='millimetre'):
        w.configure_layout(w.layout_config,True,force_positions=True)
    w=ready_workspace(1)
    cfg=replace(w.layout_config,confirmed_mm=False)
    with pytest.raises(ValueError,match='cannot change layout'):
        w.configure_layout(cfg,True,force_positions=True)
    assert not w.layout_locked


def test_5b_force_lock_rejects_invalid_matrix_without_partial_lock():
    w=ready_workspace(2)
    original=w.revision
    w.ordered_models()[1].transform[0,0]=float('nan')
    with pytest.raises(ValueError,match='proper rigid transform'):
        w.configure_layout(w.layout_config, True, force_positions=True)
    assert not w.layout_locked and w.revision==original


def test_5b_force_lock_never_changes_configuration():
    w=ready_workspace(2)
    wrong=replace(w.layout_config,columns=1)
    with pytest.raises(ValueError,match='cannot change layout'):
        w.configure_layout(wrong,True,force_positions=True)
    assert not w.layout_locked


def test_5c_force_lock_rejects_export_and_unmounted_preview():
    w=ready_workspace(1)
    w.configure_layout(w.layout_config,True,force_positions=True)
    assert w.preview_eligibility()[0] is False
    assert w.generation_eligibility()[0] is False


def test_5c_force_lock_review_cannot_confer_validity_without_fixture():
    from app.factory.validation import validate_layout
    w=ready_workspace(1)
    w.configure_layout(w.layout_config,True,force_positions=True)
    report=validate_layout(w.ordered_models(),w.layout_config,True,w.revision)
    assert report.status!=Status.VALID
    assert any(f.code=='MNT-003' for f in report.findings)
    assert w.preview_eligibility()[0] is False


def test_5c_repeated_force_lock_does_not_invalidate_review():
    w=ready_workspace(1)
    w.configure_layout(w.layout_config,True,force_positions=True)
    rev=w.revision
    w.configure_layout(w.layout_config,True,force_positions=True)
    assert w.revision==rev


def test_5d_force_lock_unlocked_then_editable():
    w=ready_workspace(1)
    w.configure_layout(w.layout_config,True,force_positions=True)
    w.configure_layout(w.layout_config,False)
    assert not w.layout_locked


def test_5d_force_flag_rejected_for_unlock():
    w=ready_workspace(1)
    with pytest.raises(ValueError,match='only supports locking'):
        w.configure_layout(w.layout_config,False,force_positions=True)
    assert not w.layout_locked


def test_5d_legacy_review_without_checkbox_locks_for_review():
    from types import SimpleNamespace as NS
    from unittest.mock import Mock

    from app.factory.unit_detector import UnitDetection, resolve_import_unit
    from tests.test_factory_b3_shutdown import method
    from tests.test_factory_c26 import cell
    w=cell(positions=((0.,0.),))
    w.active.unit_resolution=resolve_import_unit(UnitDetection(None,'UNKNOWN','Missing',None))
    controller=NS(apply_arrangement=w.configure_layout,start_validation=Mock())
    panel=NS(workspace=w,controller=controller,_perform=lambda action:(action(),True)[1])
    method('app/factory/layout_ui.py','FactorySetupPanel','_review')(panel)
    assert w.layout_locked and not w.generation_eligibility()[0]
    controller.start_validation.assert_called_once()


def test_5d_normal_review_with_checkbox_unmounted_works():
    from types import SimpleNamespace as NS
    from unittest.mock import Mock

    from tests.test_factory_b3_shutdown import method
    from tests.test_factory_c26 import cell
    w=cell(positions=((0.,0.),))
    controller=NS(apply_arrangement=w.configure_layout,start_validation=Mock())
    panel=NS(workspace=w,controller=controller,force_positions=NS(isChecked=lambda:False),
             _perform=lambda action:(action(),True)[1])
    method('app/factory/layout_ui.py','FactorySetupPanel','_review')(panel)
    assert w.layout_locked and not w.preview_eligibility()[0]
    controller.start_validation.assert_called_once()


def test_5d_normal_review_preserves_current_positions():
    from types import SimpleNamespace as NS
    from unittest.mock import Mock

    from tests.test_factory_b3_shutdown import method
    w=ready_workspace(3)
    before=[m.transform.copy() for m in w.ordered_models()]
    before_revision=w.revision
    controller=NS(apply_arrangement=w.configure_layout,start_validation=Mock())
    panel=NS(workspace=w,controller=controller,_perform=lambda action:(action(),True)[1])
    method('app/factory/layout_ui.py','FactorySetupPanel','_review')(panel)
    assert w.layout_locked and w.revision==before_revision+1
    for model,expected in zip(w.ordered_models(),before):
        np.testing.assert_array_equal(model.transform,expected)
    assert w.layout_report.status==Status.NOT_CHECKED
    controller.start_validation.assert_called_once()


def test_5d_gui_single_lock_action_no_force_checkbox():
    from pathlib import Path
    text=(Path(__file__).resolve().parents[1]/'app/factory/layout_ui.py').read_text(encoding='utf-8')
    assert "self.force_positions=" not in text
    assert "Force Lock & Validate" not in text
    assert "self.review_button.setText('Validate again' if locked else 'Lock & Validate')" in text
