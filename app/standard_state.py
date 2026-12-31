"""Pure guards for Standard generation and export lifecycle."""
from enum import Enum

from app.factory.c1_state import fingerprint


class CheckStatus(str, Enum):
    NOT_REQUIRED = "NOT_REQUIRED"
    PENDING = "PENDING"
    PASSED = "PASSED"
    FLAGGED = "FLAGGED"
    FAILED = "FAILED"
    STALE = "STALE"


def busy(window):
    return (getattr(window, '_publishing_route', False) or any(getattr(window, name, None) is not None for name in
                ('_worker', '_load_worker', '_coll_worker', '_norm_worker'))
            or any(w.isRunning() for w in getattr(window, '_zombie_workers', ())))


def generation_key(window, profile):
    r = window._ribbon
    mode = r.get_path_target()
    return (id(window._model.data), mode, tuple(sorted(window._selected_regions)),
            r.get_spray_width_mm(), r.get_standoff_mm(),
            r.get_v_width_mm() if mode == 'bbox' else None,
            None if mode == 'mesh_flow' else r.get_direction(),
            None if mode == 'mesh_flow' else r.is_direction_flipped(),
            fingerprint(profile))


def export_problem(window, profile, token=None, motion=False):
    if getattr(window, '_closing', False) or getattr(window, '_factory_active', False):
        return 'Standard workspace is no longer active.'
    if busy(window):
        return 'Wait until processing finishes.'
    if not window._current_routes or not any(r.passes for r in window._current_routes):
        return 'Generate a path first.'
    if not current_generation(window, profile):
        return 'Path settings changed. Regenerate the path first.'
    if token is not None and token != export_token(window, profile):
        return 'Path changed while the export dialog was open. Retry export.'
    if motion and (getattr(window, '_clearance_failed', False) or getattr(window, '_clearance_status', None) in (CheckStatus.FAILED, CheckStatus.PENDING, CheckStatus.STALE, CheckStatus.FLAGGED)):
        return 'Clearance check is not clear. Review and regenerate before motion export.'
    return None


def export_token(window, profile):
    return (id(window._current_routes), tuple(id(r) for r in window._current_routes),
            generation_key(window, profile), id(window._last_params))


def current_generation(window, profile):
    try:
        return (getattr(window, '_route_generation_key', None) is not None
                and getattr(window, '_model', None) is not None
                and window._route_generation_key == generation_key(window, profile))
    except (AttributeError, TypeError, ValueError, OverflowError):
        return False


def retire(window, name):
    """Keep result-emitting QThreads alive until native run has returned."""
    worker = getattr(window, name, None)
    if worker is not None:
        setattr(window, name, None)
        window._zombie_workers.append(worker)


def reap(window):
    running = []
    for worker in window._zombie_workers:
        if worker.isRunning():
            running.append(worker)
        else:
            worker.deleteLater()
    window._zombie_workers = running


def all_workers(window):
    """Strong references to every running or retiring worker at shutdown."""
    workers = [getattr(window, name, None) for name in ('_worker','_load_worker','_coll_worker','_norm_worker','_import_worker','_preload_worker')]
    workers.extend(getattr(window, '_zombie_workers', ()))
    factory = getattr(window, '_factory', None)
    if factory is not None:
        workers.extend(getattr(factory, name, None) for name in ('worker','mount_worker','validation_worker'))
        workers.append(getattr(getattr(factory, 'c2_ui', None), 'worker', None))
    return tuple(w for w in workers if w is not None)
