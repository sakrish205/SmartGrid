"""Bundle existing exporters without changing their formats or Mesh Flow gates."""
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from zipfile import ZIP_DEFLATED, ZipFile

OLP_FORMATS = {
    'abb_rapid': ('ABB_RAPID', '.mod', 'export_abb_rapid'),
    'fanuc_ls': ('FANUC', '.ls', 'export_fanuc_ls'),
    'durr': ('Durr', '.tid', 'export_durr'),
    'cad_dxf': ('CAD_DXF', '.dxf', 'export_cad_dxf'),
    'robodk': ('RoboDK', '.csv', 'export_robodk'),
    'vc': ('Visual_Components', '.csv', 'export_vc'),
    'delmia': ('DELMIA', '.apt', 'export_delmia_apt'),
    'gcode': ('GCode', '.nc', 'export_gcode'),
}


def blocked_reason(routes, mesh, key):
    if not any(getattr(r, '_meshflow_diagnostics', None) is not None for r in routes):
        return None
    from app.meshflow.export_gate import (
        _FORMAT_EXPORT_KIND,
        ExportBlocked,
        enforce_export_gate,
    )
    from app.meshflow.open_decisions import (
        AcceptanceTolerances,
        OpenDecisionBlocked,
        ToolAxisConvention,
        tool_axis_convention_for,
    )
    if key != 'cad_dxf' and any(getattr(r, '_meshflow_pass_faces', None) is not None for r in routes):
        return 'Global Mesh Flow is preview-only until mixed-region tool and robot validation are certified.'
    controller = {'abb_rapid': 'ABB', 'fanuc_ls': 'FANUC', 'durr': 'DURR'}.get(key)
    try:
        convention = (tool_axis_convention_for(controller) if controller else
                      ToolAxisConvention(controller=key.upper(), verified=False))
        if mesh is None:
            raise ValueError('Original mesh required for Mesh Flow export validation.')
        for route in routes:
            enforce_export_gate(route, mesh, AcceptanceTolerances(), convention, _FORMAT_EXPORT_KIND[key])
    except (ExportBlocked, OpenDecisionBlocked) as exc:
        return str(exc)
    return None


def export_full_pack(routes, filepath, *, params=None, olp_params=None,
                     speeds_map=None, mesh=None, stl_options=None):
    """Write ZIP atomically; omit explicitly gated formats and report their reasons."""
    from app.export import olp_export
    from app.export.csv_export import export_route_csv
    from app.export.json_export import export_route_json
    from app.export.mesh_export import export_route_mesh
    if not routes:
        raise ValueError('Generate a path first.')
    target = Path(filepath).absolute()
    meshflow = any(getattr(r, '_meshflow_diagnostics', None) is not None for r in routes)
    if meshflow:
        olp_params, speeds_map = params, None
    elif olp_params is None:
        olp_params = params
    manifest = {'notice': 'Robot programs are review templates, not validated for execution.',
                'exported': {}, 'blocked': {}}
    with TemporaryDirectory(prefix='.smartgrid-pack-', dir=target.parent) as tmp:
        root = Path(tmp)
        content = root / 'content'
        content.mkdir()
        def write(folder, ext, exporter, **kwargs):
            directory = content / folder
            directory.mkdir()
            path = directory / ('toolpath' + ext)
            exporter(routes, str(path), **kwargs)
            expected = [path, path.with_suffix('.tip')] if ext == '.tid' else [path]
            if not all(p.is_file() and p.stat().st_size for p in expected):
                raise RuntimeError(f'{folder}: expected export missing or empty')
            manifest['exported'][folder] = [p.relative_to(content).as_posix() for p in sorted(directory.iterdir()) if p.is_file()]
        write('JSON', '.json', export_route_json, params=params)
        write('CSV', '.csv', export_route_csv, params=params)
        write('STL', '.stl', export_route_mesh, **(stl_options or {}))
        for key, (folder, ext, name) in OLP_FORMATS.items():
            reason = blocked_reason(routes, mesh, key)
            if reason:
                manifest['blocked'][folder] = reason
                continue
            write(folder, ext, getattr(olp_export, name), params=olp_params,
                  speeds_map=None if key == 'robodk' else speeds_map)
        (content / 'manifest.json').write_text(json.dumps(manifest, indent=2), encoding='utf-8')
        archive = root / 'pack.zip'
        with ZipFile(archive, 'w', ZIP_DEFLATED) as z:
            for path in sorted(content.rglob('*')):
                if path.is_file():
                    z.write(path, path.relative_to(content).as_posix())
        with ZipFile(archive) as z:
            if z.testzip() is not None:
                raise RuntimeError('ZIP integrity verification failed.')
        os.replace(archive, target)
    return manifest
