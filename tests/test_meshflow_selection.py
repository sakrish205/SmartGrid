"""Headless regression of the actual Mesh Flow selection gate."""
import ast
from pathlib import Path
from types import SimpleNamespace

import pytest

REGIONS = {"TOP", "BOTTOM", "LEFT", "RIGHT", "FRONT", "REAR"}
SOURCE = Path(__file__).resolve().parents[1] / "app" / "main_window.py"


def _method(name, namespace):
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    node = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == name)
    module = ast.Module(body=[node], type_ignores=[])
    exec(compile(module, str(SOURCE), "exec"), namespace)
    return namespace[name]


@pytest.mark.parametrize("mode,excluded,allowed", [
    ("mesh_flow", set(), True),
    ("mesh_flow", {"LEFT"}, True),
    ("mesh_flow", {"TOP", "BOTTOM"}, True),
    ("mesh_flow", REGIONS, False),
    ("adaptive", set(), False),
    ("conform", {"TOP"}, True),
    ("bbox", set(), False),
])
def test_generation_selection_gate(mode, excluded, allowed):
    calls = []
    warn = SimpleNamespace(warning=lambda *args: calls.append("warning"))
    from app import standard_state
    ns = {"_ALL_REGIONS": REGIONS, "QMessageBox": warn, "standard_state": standard_state, "get_active_profile": lambda: None}
    dispatch = lambda *args: calls.append("generate")
    obj = SimpleNamespace(
        _model=SimpleNamespace(is_loaded=True, data=object()), _worker=None, _load_worker=None, _closing=False,
        _viewer=object(), _prog_timer=None, _selected_regions=excluded,
        _ribbon=SimpleNamespace(get_spray_width_mm=lambda: 100,
                                get_path_target=lambda: mode,
                                get_standoff_mm=lambda: 20, get_direction=lambda: "horizontal", is_direction_flipped=lambda: False, get_v_width_mm=lambda: None),
        _clear_paths=lambda: calls.append("clear"),
        _build_params=lambda *args: None,
        _generate_mesh_flow=dispatch, _generate_bbox=dispatch,
        _generate_face_grid_flat=dispatch, _generate_face_grid_mesh=dispatch,
    )
    _method("_on_generate", ns)(obj)
    assert calls == (["clear", "generate"] if allowed else ["warning"])


def test_meshflow_worker_receives_complement():
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    method = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "_generate_mesh_flow")
    assignment = next(n for n in method.body if isinstance(n, ast.Assign) and any(isinstance(t, ast.Name) and t.id == "positive_regions" for t in n.targets))
    for excluded in (set(), {"LEFT"}, {"TOP", "BOTTOM"}, REGIONS):
        obj = SimpleNamespace(_selected_regions=excluded)
        result = eval(compile(ast.Expression(assignment.value), str(SOURCE), "eval"), {"_ALL_REGIONS": REGIONS, "self": obj})
        assert result == sorted(REGIONS - excluded)
