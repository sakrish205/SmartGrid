"""Nominal speed and unit propagation in controller/neutral review exports."""
import csv
import json
import re
from dataclasses import replace

import numpy as np
import pytest

from app.export.csv_export import export_route_csv
from app.export.json_export import export_route_json
from app.export.olp_export import (
    export_abb_rapid,
    export_delmia_apt,
    export_durr,
    export_fanuc_ls,
    export_gcode,
    export_robodk,
    export_vc,
)
from app.path.path_model import GenerationParams
from app.robot import robot_profile as rp
from app.spray_speed import (
    DEFAULT_SPRAY_SPEED_MMPM,
    DEFAULT_SPRAY_SPEED_MMPS,
    compute_dynamic_speeds,
    spray_speed_mmpm,
)
from tests.test_olp_export import sample_route


def _params():
    return GenerationParams('sample.stl', 'Conform', ['FRONT'], 'Z',
                            50.0, 0.0, 0.0, 'horizontal', 'CW')


def _csv_rows(path):
    with path.open(encoding='utf-8', newline='') as f:
        return list(csv.DictReader(line for line in f if not line.startswith('#') and line.strip()))


def test_nominal_speed_and_saved_profile_are_consistent(tmp_path, monkeypatch):
    assert DEFAULT_SPRAY_SPEED_MMPS == 450.0
    assert DEFAULT_SPRAY_SPEED_MMPM == 27000.0
    assert _params().paint_speed_mmpm == 27000.0
    assert spray_speed_mmpm() == 27000.0
    profile = rp.RobotProfile('Default')
    assert profile.tcp_spray_speed_mmps == 450.0
    assert profile.default_speed_mmpm == 27000.0
    monkeypatch.setattr(rp, 'PROFILES_PATH', tmp_path/'robots.json')
    # No migration/overwrite of explicit user values, including speeds outside the example range.
    rp.save_single_settings(replace(profile, tcp_spray_speed_mmps=350.0))
    original = rp.PROFILES_PATH.read_bytes()
    assert spray_speed_mmpm(rp.get_active_profile()) == 21000.0
    assert rp.PROFILES_PATH.read_bytes() == original


def test_existing_curvature_rule_is_opt_in_with_new_speed_range():
    straight = np.array([[0.,0.,0.], [1.,0.,0.], [2.,0.,0.]])
    sharp = np.array([[0.,0.,0.], [1.,0.,0.], [1.,1.,0.]])
    np.testing.assert_allclose(compute_dynamic_speeds(straight), [30000.]*3)
    np.testing.assert_allclose(compute_dynamic_speeds(sharp), [30000.,24000.,30000.])
    np.testing.assert_allclose(compute_dynamic_speeds(straight[:2]), [30000.,30000.])


@pytest.mark.parametrize('speed_mmps', [None, 400.0, 450.0, 500.0, 350.0])
def test_fixed_speed_propagates_to_every_speed_bearing_format(tmp_path, sample_route, speed_mmps):
    # None tests direct exporter fallback; other cases exercise explicit settings.
    expected_mmps = 450 if speed_mmps is None else int(speed_mmps)
    expected_mmpm = expected_mmps * 60
    params = None if speed_mmps is None else replace(_params(), paint_speed_mmpm=float(expected_mmpm))
    a, f, d, vc, apt, nc, csv, js, rdk = [tmp_path / n for n in
        ('a.mod','f.ls','d.tid','vc.csv','a.apt','a.nc','neutral.csv','neutral.json','rdk.csv')]
    for fn, path in [(export_abb_rapid,a), (export_fanuc_ls,f), (export_durr,d),
                     (export_vc,vc), (export_delmia_apt,apt), (export_gcode,nc),
                     (export_route_csv,csv), (export_robodk,rdk)]:
        fn(sample_route, str(path), params=params)
    # The existing JSON API intentionally omits generation metadata if no params are supplied.
    export_route_json(sample_route, str(js), params=params or _params())
    rapid = a.read_text(encoding='utf-8')
    assert set(re.findall(r'PaintL \w+,sgSpeed(\d+),', rapid)) == {str(expected_mmps)}
    assert f'CONST speeddata sgSpeed{expected_mmps}:=[{expected_mmps},' in rapid
    assert set(re.findall(r'MoveL \w+,sgSpeed(\d+),', rapid)) == {'1500'}
    ls = f.read_text(encoding='utf-8')
    assert len(re.findall(rf'L P\[\d+\] {expected_mmps}mm/sec', ls)) == 6
    assert len(re.findall(r'L P\[\d+\] 1500mm/sec', ls)) == 2
    tip = d.with_suffix('.tip').read_text(encoding='utf-8')
    assert tip.count(f'VEL(V{expected_mmps})') == 2
    assert 'VEL(V1000)' in tip
    for path in (vc,csv):
        rows = _csv_rows(path)
        assert {float(row['speed_mmpm']) for row in rows if row['Trigger']=='ON'} == {expected_mmpm}
        assert all(row['speed_mmpm']=='' for row in rows if row['Trigger']=='OFF')
    assert set(re.findall(r'FEDRAT/([\d.]+),MMPM', apt.read_text(encoding='utf-8'))) == {f'{expected_mmpm:.1f}'}
    assert set(re.findall(r'G1 F([\d.]+)', nc.read_text(encoding='utf-8'))) == {f'{expected_mmpm:.1f}'}
    assert json.loads(js.read_text(encoding='utf-8'))['generation_params']['paint_speed_mmpm'] == expected_mmpm
    # Geometry-only curve output has six columns, no motion feed.
    with rdk.open(encoding='utf-8', newline='') as fp:
        assert all(len(line.split(',')) == 6 for line in fp if line.strip())


def test_auto_speed_map_reaches_native_and_feed_exporters(tmp_path, sample_route):
    route = sample_route[0]
    speeds = {(id(route), p.id): np.array([30000.,24000.,27000.]) for p in route.passes}
    a, f, d, vc, apt, nc = [tmp_path / n for n in ('a.mod','f.ls','d.tid','vc.csv','a.apt','a.nc')]
    for fn, path in [(export_abb_rapid,a), (export_fanuc_ls,f), (export_durr,d),
                     (export_vc,vc), (export_delmia_apt,apt), (export_gcode,nc)]:
        fn(sample_route, str(path), params=_params(), speeds_map=speeds)
    assert set(re.findall(r'PaintL \w+,sgSpeed(\d+),', a.read_text(encoding='utf-8'))) == {'400','450','500'}
    assert set(re.findall(r'L P\[\d+\] (\d+)mm/sec', f.read_text(encoding='utf-8'))) == {'400','450','500','1500'}
    assert set(re.findall(r'VEL\(V(\d+)\)', d.with_suffix('.tip').read_text(encoding='utf-8'))) >= {'400','450','500','1000'}
    assert {float(row['speed_mmpm']) for row in _csv_rows(vc) if row['Trigger']=='ON'} == {24000.,27000.,30000.}
    assert {float(s) for s in re.findall(r'FEDRAT/([\d.]+),MMPM', apt.read_text(encoding='utf-8'))} == {24000.,27000.,30000.}
    assert {float(s) for s in re.findall(r'G1 F([\d.]+)', nc.read_text(encoding='utf-8'))} == {24000.,27000.,30000.}
