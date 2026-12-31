import json
from zipfile import ZipFile

import pytest

from app.export.full_pack import OLP_FORMATS, blocked_reason, export_full_pack
from app.path.bbox_generator import generate_bbox_route
from app.path.path_model import GenerationParams


@pytest.fixture
def inputs():
    route = generate_bbox_route('TOP', (0,100,0,80,0,60), 50., 2)
    params = GenerationParams('sample.stl','Boundary Box',['TOP'],'Z',50.,0.,0.,'horizontal','CW',27000.)
    return [route], params


def test_all_formats_and_durr_pair(tmp_path, inputs):
    routes, params = inputs
    output = tmp_path / 'all.zip'
    result = export_full_pack(routes, output, params=params)
    assert len(result['exported']) == 11 and not result['blocked']
    with ZipFile(output) as z:
        assert z.testzip() is None
        assert len(z.namelist()) == 13
        assert {'Durr/toolpath.tid','Durr/toolpath.tip','CSV/toolpath.csv','RoboDK/toolpath.csv'} <= set(z.namelist())
        assert json.loads(z.read('manifest.json')) == result


def test_global_meshflow_blocks_all_motion_formats(tmp_path, inputs, monkeypatch):
    routes, params = inputs
    routes[0]._meshflow_diagnostics = {}
    routes[0]._meshflow_pass_faces = []
    from app.meshflow import export_gate
    calls = []
    monkeypatch.setattr(export_gate, 'enforce_export_gate', lambda *a: calls.append(a[-1]))
    result = export_full_pack(routes, tmp_path/'preview.zip', params=params, mesh=object())
    assert set(result['exported']) == {'JSON','CSV','STL','CAD_DXF'}
    assert len(result['blocked']) == 7
    assert calls == [export_gate.ExportKind.GEOMETRY_ONLY]
    with ZipFile(tmp_path/'preview.zip') as z:
        assert len(z.namelist()) == 5


def test_failure_preserves_existing_zip(tmp_path, inputs, monkeypatch):
    from app.export import olp_export
    routes, params = inputs
    target = tmp_path/'pack.zip'
    target.write_bytes(b'original')
    def fail(*a, **kw):
        raise RuntimeError('injected')
    monkeypatch.setattr(olp_export, 'export_durr', fail)
    with pytest.raises(RuntimeError, match='injected'):
        export_full_pack(routes, target, params=params)
    assert target.read_bytes() == b'original'
    assert list(tmp_path.iterdir()) == [target]


def test_empty_routes(tmp_path):
    with pytest.raises(ValueError):
        export_full_pack([], tmp_path/'empty.zip')
    assert not list(tmp_path.iterdir())


def test_regional_meshflow_uses_gate_for_each_format(tmp_path, inputs, monkeypatch):
    routes, params = inputs
    routes[0]._meshflow_diagnostics = {}
    from app.meshflow import export_gate
    calls = []
    class Report:
        findings = []
    def gate(route, mesh, tol, convention, kind):
        calls.append((convention.controller, kind))
        if kind is export_gate.ExportKind.ROBOT_EXECUTABLE:
            raise export_gate.ExportBlocked(Report())
    monkeypatch.setattr(export_gate, 'enforce_export_gate', gate)
    result = export_full_pack(routes, tmp_path/'regional.zip', params=params, mesh=object())
    assert len(calls) == 8
    assert len(result['blocked']) == 7
    assert set(result['exported']) == {'JSON','CSV','STL','CAD_DXF'}


def test_olp_speed_does_not_change_neutral_exports(tmp_path, inputs):
    from dataclasses import replace
    routes, params = inputs
    export_full_pack(routes, tmp_path/'speed.zip', params=params,
                     olp_params=replace(params, paint_speed_mmpm=6000.))
    with ZipFile(tmp_path/'speed.zip') as z:
        data = json.loads(z.read('JSON/toolpath.json'))
        assert data['generation_params']['paint_speed_mmpm'] == 27000.
        assert 'sgSpeed100' in z.read('ABB_RAPID/toolpath.mod').decode()
