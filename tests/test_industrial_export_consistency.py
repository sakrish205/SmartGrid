"""Reference-shaped export checks; synthetic routes, no private fixtures required."""
import csv
import re
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from app.export.olp_export import (
    _get_tcp_orientation,
    export_abb_rapid,
    export_durr,
    export_fanuc_ls,
    export_robodk,
)
from app.path.bbox_generator import generate_bbox_route, merge_routes
from app.path.path_model import GenerationParams, ProcessState
from app.reference.parsers import abb_parser, durr_parser, fanuc_parser
from tests.test_olp_export import sample_route


def params(speed=6000.0, up='Z'):
    return GenerationParams('sample.stl', 'Boundary Box', ['TOP', 'FRONT'], up,
                            50., 0., 0., 'horizontal', 'CW', speed)


def test_abb_declares_all_used_speeds_and_parses(tmp_path, sample_route):
    out = tmp_path / 'program.mod'
    export_abb_rapid(sample_route, str(out), params(), {0: np.array([6000, 6060, 6120])})
    text = out.read_text(encoding='utf-8')
    declared = set(re.findall(r'CONST speeddata (sgSpeed\d+):=', text))
    used = set(re.findall(r'(?:PaintL|MoveL) \w+,(sgSpeed\d+),', text))
    assert declared == used == {'sgSpeed100', 'sgSpeed101', 'sgSpeed102', 'sgSpeed1500'}
    prog = abb_parser.parse(str(out))
    assert not prog.dead_procedures and not prog.unreferenced_source_ids and not prog.parse_warnings
    assert len(prog.motion_waypoints()) == 8
    assert 'REVIEW TEMPLATE ONLY' in text


def test_fanuc_terminator_final_gun_off_and_time_units(tmp_path, sample_route):
    out = tmp_path / '9 invalid-name!.ls'
    export_fanuc_ls(sample_route, str(out), params())
    text = out.read_text(encoding='utf-8')
    assert text.rstrip().endswith('/END')
    assert re.match(r'/PROG\s+SG_9_INVALID_NAM\b', text)
    mn = text.split('/MN\n')[1].split('/POS\n')[0]
    lines = mn.splitlines()
    assert [int(re.match(r'\s*(\d+):', line)[1]) for line in lines] == list(range(1, len(lines)+1))
    off = [int(re.match(r'\s*(\d+):', line)[1]) for line in lines if 'Gun=OFF' in line]
    assert len(off) == 2
    assert int(re.search(r'LAST_GUN_OFF_LINE\s*:\s*(\d+)', text)[1]) == off[-1]
    assert int(re.search(r'LINE_COUNT\s*=\s*(\d+)', text)[1]) == len(lines)
    assert float(re.search(r'LAST_GUN_ON_TIME\s*:\s*([\d.]+)', text)[1]) == pytest.approx(2.0)
    # 200mm spray at 100mm/s + 100mm connectors at 1500mm/s +
    # 50mm destination entry at 100mm/s. Synthetic J moves excluded.
    assert float(re.search(r'LAST_CYCLE_TIME\s*:\s*([\d.]+)', text)[1]) == pytest.approx(2.6)
    prog = fanuc_parser.parse(str(out))
    assert not prog.unreferenced_source_ids and not prog.parse_warnings
    assert len(prog.motion_waypoints()) == 10


def test_durr_variable_speed_and_trigger_pair_consistency(tmp_path, sample_route):
    out = tmp_path / 'program.tid'
    export_durr(sample_route, str(out), params(), {0: np.array([6000, 12000, 18000])})
    tip = out.with_suffix('.tip').read_text(encoding='utf-8')
    tid = out.read_text(encoding='utf-8')
    assert 'VEL(V200)\n  LIN(P2)' in tip
    assert 'VEL(V300)\n  LIN(P3)' in tip
    assert 'VEL(V1000)\n  LIN(P4)' in tip
    assert tip.rstrip().endswith('RDESELECT("R11")')
    refs = re.findall(r'PT(\d+), TR(\d+)\)', tip)
    assert all(p == t for p,t in refs)
    assert len(refs) == len(set(refs)) == 6
    assert set(p for p,t in refs) == set(re.findall(r'^PT(\d+) : POINT', tid, re.MULTILINE))
    assert set(t for p,t in refs) == set(re.findall(r'^TR(\d+) : TRIGGERFRAME', tid, re.MULTILINE))
    prog = durr_parser.parse(str(out), str(out.with_suffix('.tip')))
    assert not prog.unreferenced_source_ids and not prog.parse_warnings
    assert len(prog.motion_waypoints()) == 8


@pytest.mark.parametrize('up', [0,1,2])
def test_merged_regions_preserve_native_execution_and_orientation(tmp_path, up):
    bounds = (0,100,0,100,0,100)
    routes = [generate_bbox_route(region,bounds,60.,up) for region in ('TOP','FRONT','REAR')]
    normals = {r.region_id:r.spray_normal for r in routes}
    merged = merge_routes(routes)
    expected = []
    axes = []
    conn_by_from = {c.from_pass_id:c for c in merged.connections}
    for p in merged.passes:
        expected.extend(p.points)
        axes.extend([-normals[p.region_id]]*len(p.points))
        if p.id in conn_by_from:
            expected.extend(conn_by_from[p.id].points)
            axes.extend([-normals[p.region_id]]*len(conn_by_from[p.id].points))
    cfg = params(up='XYZ'[up])
    a,f,d = (tmp_path/'a.mod',tmp_path/'f.ls',tmp_path/'d.tid')
    export_abb_rapid([merged],str(a),cfg)
    export_fanuc_ls([merged],str(f),cfg)
    export_durr([merged],str(d),cfg)
    progs = [abb_parser.parse(str(a)),fanuc_parser.parse(str(f)),durr_parser.parse(str(d),str(d.with_suffix('.tip')))]
    for prog in progs:
        motion = prog.motion_waypoints()
        if prog.controller == 'FANUC':
            motion = motion[1:-1]  # legacy synthetic J bracketing
        np.testing.assert_allclose([x.position for x in motion],expected,atol=0.001)
        for target, axis in zip(motion,axes):
            ori=target.orientation
            rot=Rotation.from_quat([ori[1],ori[2],ori[3],ori[0]]) if prog.controller=='ABB' else Rotation.from_euler('xyz',ori,degrees=True)
            np.testing.assert_allclose(rot.as_matrix()[:,2],axis,atol=2e-5)
        assert not prog.parse_warnings and not prog.unreferenced_source_ids
    assert 'PROC mvMerged' not in a.read_text(encoding='utf-8')
    assert len(re.findall(r'Preset\[\d+\]',f.read_text(encoding='utf-8'))) == 3
    assert len(set(re.findall(r'SETBRUSH\(GUN1, (\d+)',d.with_suffix('.tip').read_text(encoding='utf-8')))) == 3


def test_route_qualified_speed_map_does_not_overwrite_same_pass_ids(tmp_path, sample_route):
    from copy import deepcopy
    a = sample_route[0]; b = deepcopy(a)
    for route in (a,b):
        route.passes = route.passes[:1]; route.connections = []
    out = tmp_path/'a.mod'
    speeds={(id(a),0):np.full(3,6000.),(id(b),0):np.full(3,12000.)}
    export_abb_rapid([a,b],str(out),params(),speeds)
    motion=abb_parser.parse(str(out)).motion_waypoints()
    assert [m.speed_ref for m in motion] == ['sgSpeed100']*3+['sgSpeed200']*3


@pytest.mark.parametrize('exporter,ext', [(export_abb_rapid,'.mod'),(export_fanuc_ls,'.ls'),(export_durr,'.tid')])
def test_native_single_point_or_spray_off_pass_not_written(tmp_path,sample_route,exporter,ext):
    out=tmp_path/('invalid'+ext)
    p=sample_route[0].passes[0]
    p.process_state=ProcessState(gun_on=False)
    with pytest.raises(ValueError,match='spray-off'):
        exporter(sample_route,str(out),params())
    assert not out.exists()
    p.process_state=None;p.points=p.points[:1]
    with pytest.raises(ValueError,match='at least two'):
        exporter(sample_route,str(out),params())
    assert not out.exists()


def test_invalid_native_speed_rejected_before_file_write(tmp_path,sample_route):
    out=tmp_path/'invalid.mod'
    for speed in (0.,float('nan'),1.):
        with pytest.raises(ValueError,match='speed'):
            export_abb_rapid(sample_route,str(out),params(speed=speed))
        assert not out.exists()


def test_robodk_standard_six_columns_and_region_normals(tmp_path):
    bounds=(0,100,0,100,0,100)
    routes=[generate_bbox_route(r,bounds,60.,2) for r in ('TOP','FRONT')]
    expected={r.region_id:r.spray_normal for r in routes}
    route=merge_routes(routes)
    out=tmp_path/'curve.csv'
    export_robodk([route],str(out),params())
    with out.open(encoding='utf-8',newline='') as f:
        rows=list(csv.reader(f))
    assert all(len(r)==6 for r in rows)
    normals=[expected[p.region_id] for p in route.passes for _ in p.points]
    np.testing.assert_allclose(np.array(rows,dtype=float)[:,3:],normals)
