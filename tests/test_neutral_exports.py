"""Neutral CSV/JSON agreement without private OLP fixtures."""
import csv
import json

import numpy as np
import pytest

from app.export.csv_export import export_route_csv
from app.export.json_export import export_route_json
from app.path.bbox_generator import generate_bbox_route, merge_routes
from app.path.path_model import GenerationParams


def _params(up, mode='Boundary Box', speed=2000.0):
    return GenerationParams('sample.stl', mode, ['TOP', 'FRONT'], up,
                            60.0, 0.0, 0.0, 'horizontal', 'CW', speed)


def _export(tmp_path, routes, params):
    csv_path, json_path = tmp_path / 'route.csv', tmp_path / 'route.json'
    export_route_csv(routes, str(csv_path), params)
    export_route_json(routes, str(json_path), params)
    with csv_path.open(encoding='utf-8', newline='') as f:
        rows = list(csv.DictReader(line for line in f if not line.startswith('#') and line.strip()))
    return rows, json.loads(json_path.read_text(encoding='utf-8'))


@pytest.mark.parametrize('up', [0, 1, 2])
def test_merged_bbox_regions_normals_and_execution(tmp_path, up):
    bounds = (0, 100, 0, 100, 0, 100)
    regions = ['TOP', 'BOTTOM', 'FRONT', 'REAR', 'LEFT', 'RIGHT']
    routes = [generate_bbox_route(region, bounds, 60.0, up) for region in regions]
    expected = {r.region_id: r.spray_normal for r in routes}
    merged = merge_routes(routes)
    rows, data = _export(tmp_path, [merged], _params('XYZ'[up]))
    assert [int(row['seq_id']) for row in rows] == list(range(len(rows)))
    assert data['summary']['regions'] == sorted(regions)
    route = data['routes'][0]
    passes = {p['id']: p for p in route['passes']}
    connections = {c['id']: c for c in route['connections']}
    cursor = 0
    for entry in route['execution_sequence']:
        is_pass = entry['type'] == 'pass'
        segment = (passes if is_pass else connections)[entry['id']]
        for i, point in enumerate(segment['tcp_waypoints']):
            row = rows[cursor]
            cursor += 1
            assert row['Trigger'] == entry['Trigger'] == ('ON' if is_pass else 'OFF')
            assert row['segment_type'] == entry['type']
            assert int(row['pass_id']) == entry['id']
            assert int(row['pt_idx']) == i
            assert [float(row[k]) for k in ('X', 'Y', 'Z')] == point
            if is_pass:
                assert row['region'] == segment['region_id']
                assert np.allclose(segment['normals'][i], expected[row['region']])
                assert np.allclose([float(row[k]) for k in ('NX','NY','NZ')], expected[row['region']])
                assert float(row['speed_mmpm']) == 2000.0
            else:
                assert row['region'] == passes[segment['from_pass_id']]['region_id']
                assert row['NX'] == row['NY'] == row['NZ'] == row['speed_mmpm'] == ''
    assert cursor == len(rows)


def test_exported_lengths_match_segment_rows_and_json(tmp_path):
    bounds = (0, 100, 0, 80, 0, 60)
    route = merge_routes([generate_bbox_route(r, bounds, 50, 2) for r in ['TOP', 'FRONT']])
    rows, data = _export(tmp_path, [route], _params('Z'))
    spray = sum(float(r['length_mm']) for r in rows if r['Trigger'] == 'ON' and r['length_mm'])
    connector = sum(float(r['length_mm']) for r in rows if r['Trigger'] == 'OFF' and r['length_mm'])
    assert connector > 0
    for block in (data['summary'], data['routes'][0]):
        assert block['spray_length_mm'] == pytest.approx(spray)
        assert block['connector_length_mm'] == pytest.approx(connector)
        assert block['total_length_mm'] == pytest.approx(spray + connector)


def test_explicit_normals_and_tangents_preserved(tmp_path):
    route = generate_bbox_route('TOP', (0, 100, 0, 80, 0, 60), 50, 2)
    p = route.passes[0]
    p.normals = np.tile([0., 1., 0.], (len(p.points), 1))
    p.tangent = np.tile([1., 0., 0.], (len(p.points), 1))
    rows, data = _export(tmp_path, [route], _params('Z', 'Conform', 0.0))
    assert data['generation_params']['paint_speed_mmpm'] == 27000.0
    segment = data['routes'][0]['passes'][0]
    assert np.allclose(segment['normals'], p.normals)
    assert np.allclose(segment['tangents'], p.tangent)
    assert [float(rows[0][k]) for k in ('NX','NY','NZ','TX','TY','TZ')] == [0., 1., 0., 1., 0., 0.]
    assert float(rows[0]['speed_mmpm']) == 27000.0
