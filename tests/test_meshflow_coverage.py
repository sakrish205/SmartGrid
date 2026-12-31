import ast
from pathlib import Path

import numpy as np
import pytest
import trimesh

from app.path.face_grid_coverage import estimate_meshflow_coverage
from app.path.path_model import Connection, PaintPass, PaintRoute, ProcessState


def fixture():
    mesh = trimesh.Trimesh(vertices=[[0,0,0],[0,100,0],[0,100,100],[0,0,100]],
                          faces=[[0,1,2],[0,2,3]],process=False)
    passes=[]
    for i,z in enumerate((25,75)):
        points=np.array([[20,0,z],[20,100,z]],float)
        passes.append(PaintPass(i,'FRONT','horizontal',points,True,0,z,
                                normals=np.tile([1.,0,0],(2,1)),process_state=ProcessState(gun_on=True)))
    route=PaintRoute('MESH_FLOW_GLOBAL',passes,[],'mm',50,2,200,np.array([1.,0,0]))
    route._meshflow_selected_faces=np.arange(2)
    route._meshflow_pass_faces={p.id:route._meshflow_selected_faces for p in passes}
    return mesh,route


def test_full_plate_and_exclusions():
    mesh,r=fixture()
    mesh=trimesh.util.concatenate([mesh,mesh.copy()])
    result=estimate_meshflow_coverage(mesh,[r],50,20)
    assert result['percent']==pytest.approx(100)
    assert result['covered_area']==pytest.approx(10000)
    assert result['states'].tolist()==[3,3,0,0]


def test_off_pass_and_connector_excluded():
    mesh,r=fixture();r.passes[1].process_state=ProcessState(gun_on=False)
    r.connections=[Connection(0,0,1,r.passes[1].points,False)]
    result=estimate_meshflow_coverage(mesh,[r],50,20)
    assert 0<result['percent']<100
    assert result['partial_faces']>0


def test_missing_owned_face_is_missed_not_excluded():
    mesh,r=fixture();r._meshflow_pass_faces={p.id:np.array([0]) for p in r.passes}
    result=estimate_meshflow_coverage(mesh,[r],50,20)
    assert result['percent']==pytest.approx(50)
    assert result['states'].tolist()==[3,1]


def test_winding_independent_and_waypoint_density():
    mesh,r=fixture(); mesh.invert()
    a=estimate_meshflow_coverage(mesh,[r],50,20)
    for p in r.passes:
        p.points=np.linspace(p.points[0],p.points[-1],101)
        p.normals=np.tile([1.,0,0],(101,1))
    b=estimate_meshflow_coverage(mesh,[r],50,20)
    assert a['percent']==b['percent']==100
    np.testing.assert_array_equal(a['states'],b['states'])


def test_actual_meshflow_route():
    pytest.importorskip("pyvista")
    from app.mesh.preprocessor import preprocess
    from app.meshflow.global_route_planner import generate_global_route
    from app.meshflow.open_decisions import LanePitchStrategy
    from app.meshflow.region_manager import build_regions
    mesh=trimesh.creation.box(extents=[200,300,100]).subdivide().subdivide()
    data=preprocess(mesh,'panel.stl',up_axis=2)
    r=generate_global_route(data,build_regions(data,['TOP']),LanePitchStrategy.EXPLICIT_SETTING,30.,standoff_mm=10.)
    result=estimate_meshflow_coverage(data.trimesh_mesh,[r],30.,10.)
    assert result['percent']>90
    assert np.all(result['states'][np.setdiff1d(np.arange(len(mesh.faces)),r._meshflow_selected_faces)]==0)


def test_existing_sync_viewer_path_is_used():
    root=Path(__file__).resolve().parents[1]
    source=(root/'app/main_window.py').read_text(encoding='utf-8')
    methods={n.name:ast.unparse(n) for n in ast.walk(ast.parse(source)) if isinstance(n,ast.FunctionDef)}
    assert 'estimate_route_coverage(mesh, ids, standoff, pitch, label, region_names, up_axis, self._current_routes)' in methods['_ensure_coverage']
    service = ast.parse((root / 'app/path/generation_service.py').read_text(encoding='utf-8'))
    shared = next(n for n in service.body if isinstance(n, ast.FunctionDef) and n.name == 'estimate_route_coverage')
    branch = next(n for n in ast.walk(shared) if isinstance(n, ast.If) and ast.unparse(n.test) == "label == 'Mesh Flow'")
    calls = [n for stmt in branch.body for n in ast.walk(stmt) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == 'estimate_meshflow_coverage']
    assert len(calls) == 1
    assert [ast.unparse(a) for a in calls[0].args] == ['mesh', 'routes', 'pitch', 'standoff']
    assert "'Mesh Flow'" in methods['_on_route_ready']
    assert '_meshflow_selected_faces' in methods['_on_route_ready']
    assert 'params.spray_width_mm' in methods['_on_route_ready']
    assert "self._viewer.show_coverage(self._coverage_context[0], r['states'])" in methods['_show_coverage']
