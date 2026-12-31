"""Apply only explicitly edited fields, after checking the original selection."""
from dataclasses import dataclass

from .c1_state import fingerprint


@dataclass(frozen=True)
class SelectionToken:
    workspace: str
    models: tuple


def selection_token(workspace):
    return SelectionToken(workspace.c1.identity, tuple(
        (m.model_id, id(m), m.revision, fingerprint((m.settings, m.regions, m.individual_path)))
        for m in workspace.ordered_models() if m.model_id in workspace.selected_ids))


def apply_region_edits(workspace, token, *, regions=None, direction=None, sweep=None):
    if not token.models or token != selection_token(workspace):
        raise ValueError('Workpiece selection or settings changed. Reopen the dialog.')
    values = {k:v for k,v in (('direction', direction), ('sweep', sweep)) if v is not None}
    workspace._check_path_values(values)
    if regions is not None:
        regions = set(regions)
        if regions - {'TOP','BOTTOM','FRONT','REAR','LEFT','RIGHT'}:
            raise ValueError('Unknown paint region.')
    for mid, _, _, _ in token.models:
        model = workspace.get(mid)
        if regions is not None and model.regions != regions:
            model.regions = set(regions)
            model.revision += 1
        changed = {k:v for k,v in values.items() if getattr(model.settings,k) != v}
        if changed:
            workspace.set_individual_path([mid], True, changed)
    workspace.c1.sync()
