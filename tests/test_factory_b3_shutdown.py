"""Headless tests of the actual shutdown methods; native Qt/VTK acceptance is separate."""
import ast
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

ROOT = Path(__file__).resolve().parents[1]


def method(path, cls, name, **namespace):
    tree = ast.parse((ROOT / path).read_text(encoding='utf-8'))
    cls_node = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == cls)
    node = next(n for n in cls_node.body if isinstance(n, ast.FunctionDef) and n.name == name)
    # Test the actual method body without importing native GUI libraries.
    module = ast.Module(body=[node], type_ignores=[])
    env = {'isValid': lambda obj: getattr(obj, 'valid', True), **namespace}
    exec(compile(module, str(path), 'exec'), env)
    return env[name]


def test_cube_detaches_before_hide_and_only_once():
    events = []
    v = NS(removeEventFilter=lambda _: events.append('detach'))
    cube = NS(_closing=False, _active=True, _viewport=v,
              _timer=NS(stop=lambda: events.append('stop')), hide=lambda: events.append('hide'))
    shutdown = method('app/ui/view_cube.py', 'ViewCube', 'shutdown')
    shutdown(cube); shutdown(cube)
    assert events == ['stop', 'detach', 'hide']
    assert cube._viewport is None and not cube._active


def test_cube_deleted_viewport_is_not_accessed():
    v = NS(valid=False, removeEventFilter=Mock(side_effect=AssertionError))
    cube = NS(_closing=False, _active=True, _viewport=v, _timer=NS(stop=Mock()), hide=Mock())
    method('app/ui/view_cube.py', 'ViewCube', 'shutdown')(cube)
    v.removeEventFilter.assert_not_called()


@pytest.mark.parametrize('closing,valid', [(True, True), (False, False)])
def test_cube_event_filter_ignores_teardown(closing, valid):
    cube = NS(_closing=closing, viewer=NS(valid=valid))
    assert method('app/ui/view_cube.py', 'ViewCube', 'eventFilter')(cube, None, None) is False


def test_viewer_closes_after_overlay_and_observers_once():
    events = []
    viewer = NS(_closing=False, _view_cube=NS(shutdown=lambda: events.append('cube')),
                plotter=NS(removeEventFilter=lambda _: events.append('filter'), close=lambda: events.append('close')),
                _remove_vtk_observers=lambda: events.append('observers'))
    shutdown = method('app/ui/viewer.py', 'MeshViewer', 'shutdown')
    shutdown(viewer); shutdown(viewer)
    assert events == ['cube', 'filter', 'observers', 'close']


def test_controller_detaches_before_workers_and_scene():
    events = []
    worker = NS(requestInterruption=lambda: events.append('interrupt'), wait=lambda: events.append('wait'))
    c = NS(closing=False, _list_viewport=NS(removeEventFilter=lambda _: events.append('detach')),
           worker=worker, validation_worker=None, validation_dialog=None, progress_dialog=None,
           scene=NS(shutdown=lambda: events.append('scene')))
    shutdown = method('app/factory/controller.py', 'FactoryController', 'shutdown')
    shutdown(c); shutdown(c)
    assert events == ['detach', 'interrupt', 'wait', 'scene']
    assert c._list_viewport is None


@pytest.mark.parametrize('closing,valid', [(True, True), (False, False)])
def test_controller_event_filter_ignores_teardown(closing, valid):
    # The QEvent import must be after the guard so deleted objects need no Qt access.
    tree = ast.parse((ROOT / 'app/factory/controller.py').read_text(encoding='utf-8'))
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'FactoryController')
    node = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'eventFilter')
    assert isinstance(node.body[0], ast.If)
    c = NS(closing=closing, list=NS(valid=valid))
    assert method('app/factory/controller.py', 'FactoryController', 'eventFilter')(c, None, None) is False


def test_main_waits_before_closing_both_viewports():
    """Strengthened: no blocking wait, no teardown before native worker exits."""
    from app import standard_state
    events = []; running = [True]
    worker = NS(isRunning=lambda: running[0], requestInterruption=lambda: events.append('interrupt'), wait=Mock())
    timer = NS(timeout=NS(connect=lambda _:None),start=lambda _:events.append('poll-start'),stop=lambda:events.append('poll-stop'))
    w = NS(_closing=False, _state_timer=NS(stop=lambda:events.append('state-timer')),
           _prog_timer=NS(stop=lambda: events.append('timer')), _save_view_settings=lambda: events.append('settings'), _worker=worker,
           _load_worker=None, _coll_worker=None, _norm_worker=None, _import_worker=None,
           _preload_worker=None, _zombie_workers=[], _factory=NS(c2_ui=NS(worker=None),shutdown=lambda: events.append('factory')),
           _viewer=NS(removeEventFilter=lambda _: events.append('detach'), shutdown=lambda: events.append('standard')),
           centralWidget=lambda:NS(setEnabled=lambda _:None), menuBar=lambda:NS(setEnabled=lambda _:None),
           setAcceptDrops=lambda _:None, statusBar=lambda:NS(showMessage=lambda _:None),close=lambda:None)
    event = NS(accept=lambda: events.append('accept'),ignore=lambda:events.append('ignore'))
    shutdown = method('app/main_window.py', 'MainWindow', 'closeEvent', standard_state=standard_state,
                      QTimer=lambda _:timer, super=lambda: NS(closeEvent=lambda _: events.append('qt-close')))
    shutdown(w,event); shutdown(w,event)
    assert events == ['state-timer','timer','settings','interrupt','ignore','poll-start','ignore']
    worker.wait.assert_not_called()
    running[0]=False; shutdown(w,event); shutdown(w,event)
    assert events[-6:] == ['poll-stop','factory','detach','standard','qt-close','accept']
    worker.wait.assert_not_called()


def test_native_widgets_are_parented_before_creation():
    main = (ROOT / 'app/main_window.py').read_text(encoding='utf-8')
    controller = (ROOT / 'app/factory/controller.py').read_text(encoding='utf-8')
    assert 'MeshViewer(self.centralWidget())' in main
    assert 'self.container=QWidget(window.centralWidget())' in controller
    assert 'mount_pick=self.mount_triangle, parent=self.container)' in controller


@pytest.mark.parametrize('guard', [None, False, True])
def test_mesh_flow_completion_shutdown_guard(guard):
    warn = Mock()
    forward = Mock()
    w = NS(_on_route_ready=forward)
    if guard is not None:
        w._closing = guard
    callback = method('app/main_window.py', 'MainWindow', '_on_mesh_flow_route_ready',
                      PaintRoute=object, QMessageBox=NS(warning=warn))
    routes = ['route-stub']
    callback(w, (routes, ['REAR', 'LEFT']))
    if guard:
        warn.assert_not_called()
        forward.assert_not_called()
    else:
        warn.assert_called_once()
        forward.assert_called_once_with(routes)
