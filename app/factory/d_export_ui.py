"""Plan D preview: Factory-only geometric export controls.

No robot execution authority. Existing Standard exports remain unchanged.
"""
import re
from pathlib import Path
from tempfile import TemporaryDirectory
from uuid import uuid4

from app.export import factory_adapter as adapter

FORMATS = {
    'json': ('JSON', 'JSON (*.json)', '.json'),
    'csv': ('CSV', 'CSV (*.csv)', '.csv'),
    'stl': ('Mesh', 'STL (*.stl)', '.stl'),
    'cad_dxf': ('CAD 3D Curve', 'AutoCAD DXF (*.dxf)', '.dxf'),
    'full_pack': ('Full Pack', 'ZIP (*.zip)', '.zip'),
}


def selected_ids(workspace, scope):
    models = workspace.ordered_models()
    if scope == 'active':
        ids = [workspace.active_id] if workspace.active_id else []
    elif scope == 'selected':
        ids = [m.model_id for m in models if m.model_id in workspace.selected_ids]
    elif scope == 'all':
        ids = [m.model_id for m in models]
    else:
        raise ValueError('Unknown export scope')
    if not ids:
        raise ValueError('No workpieces in the chosen scope.')
    return tuple(ids)


def prepare_contexts(controller, scope, separate, profile):
    if controller.busy or controller.closing:
        raise ValueError('Wait until the Factory operation finishes.')
    w = controller.workspace
    ui = controller.c2_ui
    # Reject a changed profile rather than modifying the generation state during export.
    from app.factory.c1_state import fingerprint
    if w.c1.profile != fingerprint(profile):
        raise ValueError('Robot profile changed. Regenerate the Factory paths first.')
    if not w.c1.sync():
        raise ValueError('Factory state is invalid.')
    eligible, reason = w.generation_eligibility()
    if not eligible:
        raise ValueError(reason)
    ids = selected_ids(w, scope)
    transfers = ui.transfers if ui.transfer_key is not None and ui.transfer_key == ui.current_transfer_key() else ()
    groups = [(mid,) for mid in ids] if separate else [ids]
    return tuple(adapter.prepare(w, ui.repo, group, profile, current_transfers=() if separate else transfers) for group in groups)


def export_separate(contexts, key, directory, *, stl_options=None):
    """Publish an entire batch together, in a fresh uniquely named folder."""
    root = Path(directory).resolve()
    if key not in FORMATS or not contexts:
        raise ValueError('Invalid export request.')
    target = root / ('SmartGrid_Factory_' + uuid4().hex[:12])
    with TemporaryDirectory(prefix='.smartgrid-export-', dir=root) as tmp:
        staging = Path(tmp) / 'output'
        staging.mkdir()
        for i, context in enumerate(contexts, 1):
            if len(context.workpieces) != 1:
                raise ValueError('Individual output requires one workpiece per context.')
            name = re.sub(r'[^\w.-]+', '_', context.workpieces[0]['name']).strip(' ._')[:72] or 'Workpiece'
            adapter.export(context, key, staging / (f'{i:03d}_{name}' + FORMATS[key][2]), stl_options=stl_options)
        # Unique destination; do not overwrite an existing directory.
        if target.exists():
            raise FileExistsError(target)
        staging.rename(target)
    return target


def request_identity(controller, scope, profile):
    from app.factory.c1_state import fingerprint
    w = controller.workspace
    if controller.busy or controller.closing or not w.c1.sync():
        raise ValueError('Factory state is unavailable.')
    ids = selected_ids(w, scope)
    ui = controller.c2_ui
    return (w.c1.identity, w.c1.revision, ids, fingerprint(profile),
            tuple(id(ui.repo.current(mid)) for mid in ids), ui.current_transfer_key(),
            tuple(id(t) for t in ui.transfers))


def run(controller, key):
    from PySide6.QtWidgets import QFileDialog, QInputDialog, QMessageBox

    from app.robot.robot_profile import get_active_profile
    from app.ui.stl_export_dialog import load_stl_export_options
    parent = controller.window
    try:
        if controller.busy or controller.closing:
            raise ValueError('Wait until the Factory operation finishes.')
        if key == 'olp':
            labels = {label + (' — available' if entry[0] == 'cad_dxf' else ' — blocked (preview only)'): entry[0]
                      for label, entry in parent._OLP_FORMATS.items()}
            label, accepted = QInputDialog.getItem(parent, 'Factory OLP / CAD', 'Format (geometric preview only)', list(labels), 0, False)
            if not accepted:
                return
            key = labels[label]
            if key != 'cad_dxf':
                QMessageBox.information(parent, 'Format unavailable', adapter.BLOCK_REASON)
                return
        scopes = {'Active workpiece': 'active', 'Selected workpieces': 'selected', 'All workpieces': 'all'}
        label, accepted = QInputDialog.getItem(parent, 'Factory export', 'Workpiece scope', list(scopes), 2, False)
        if not accepted:
            return
        scope = scopes[label]
        ids = selected_ids(controller.workspace, scope)
        identity = request_identity(controller, scope, get_active_profile())
        separate = False
        if len(ids) > 1:
            label, accepted = QInputDialog.getItem(parent, 'Factory export', 'Output organization', ['Combined file', 'Separate files'], 0, False)
            if not accepted:
                return
            separate = label == 'Separate files'
        fmt, file_filter, extension = FORMATS[key]
        if separate:
            destination = QFileDialog.getExistingDirectory(parent, f'Factory {fmt} — output folder')
        else:
            destination, _ = QFileDialog.getSaveFileName(parent, f'Factory {fmt} export', 'Factory_toolpath' + extension, file_filter)
            if destination and not destination.lower().endswith(extension):
                destination += extension
                if Path(destination).exists():
                    answer = QMessageBox.question(parent, 'Replace existing file?', f'Replace {destination}?', QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No, QMessageBox.StandardButton.No)
                    if answer != QMessageBox.StandardButton.Yes:
                        return
        if not destination:
            return
        # Capture after modal dialogs; do not export stale snapshots.
        if not getattr(parent, '_factory_active', False):
            raise ValueError('Factory Mode is no longer active.')
        if identity != request_identity(controller, scope, get_active_profile()):
            raise ValueError('Factory state changed during export. Please retry.')
        contexts = prepare_contexts(controller, scope, separate, get_active_profile())
        if ids != selected_ids(controller.workspace, scope):
            raise ValueError('Workpiece selection changed. Please retry.')
        options = load_stl_export_options() if key in ('stl', 'full_pack') else None
        parent.statusBar().showMessage('Exporting Factory geometric preview...')
        if separate:
            output = export_separate(contexts, key, destination, stl_options=options)
        else:
            adapter.export(contexts[0], key, destination, stl_options=options)
            output = destination
        parent.statusBar().showMessage(f'Factory geometric preview exported: {output}')
    except Exception as exc:
        QMessageBox.critical(parent, 'Factory export unavailable', str(exc))
        parent.statusBar().showMessage('Factory export failed.')
