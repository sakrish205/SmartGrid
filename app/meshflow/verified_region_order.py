"""Preview.6B: bounded comparison of fully validated inter-region transfers.

Only the caller's existing full-mesh transfer validator can propose paths.
The first successful nearest-entry transfer is preserved unless another
validated path is strictly shorter. No path geometry or safety decision is
created here; this only selects between safe routes.
"""
from __future__ import annotations

import numpy as np


def choose_verified_transfer(start, entries, compute, *, eps=1e-7, max_extra=2):
    """Choose (index, verified_transfer, diagnostics) without bypassing validation.

    ``compute(index)`` must perform the caller's complete exterior/clearance
    certification, raising ValueError for rejected transfers. A None transfer
    represents coincident endpoints (within eps). Candidates are initially
    visited in nearest-entry order, identical to the legacy planner. After
    the first safe result, at most max_extra *plausibly better* candidates
    are certified, respecting the direct-distance lower bound.
    """
    start = np.asarray(start, dtype=float)
    goals = [np.asarray(point, dtype=float) for point in entries]
    if start.shape != (3,) or not np.isfinite(start).all():
        raise ValueError('Invalid transition start')
    if not goals or any(g.shape != (3,) or not np.isfinite(g).all() for g in goals):
        raise ValueError('No valid transition destinations')
    if not np.isfinite(eps) or eps < 0 or not isinstance(max_extra, int) or max_extra < 0:
        raise ValueError('Invalid transition selection limits')
    distances = [float(np.linalg.norm(start - g)) for g in goals]
    candidates = sorted(range(len(goals)), key=lambda k: (distances[k], k))
    best = None
    attempts = 0
    alternatives = 0
    failures = 0
    first_length = None
    for k in candidates:
        # Euclidean distance is a lower bound for any piecewise linear move.
        if best is not None and distances[k] >= best[0] - eps:
            continue
        if best is not None and alternatives >= max_extra:
            break
        extra = best is not None
        if extra:
            alternatives += 1
        try:
            candidate = compute(k)
            if candidate is None:
                if distances[k] > eps:
                    raise ValueError('Missing nonzero transfer')
                length = 0.0
            else:
                points, certificates = candidate
                points = np.asarray(points, dtype=float)
                if (points.ndim != 2 or points.shape[1] != 3 or len(points) < 2
                        or not np.isfinite(points).all()
                        or np.linalg.norm(points[0] - start) > eps
                        or np.linalg.norm(points[-1] - goals[k]) > eps
                        or len(certificates) != len(points) - 1):
                    raise ValueError('Invalid certified transfer representation')
                length = float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum())
                if not np.isfinite(length) or length + eps < distances[k]:
                    raise ValueError('Invalid certified transfer length')
        except TimeoutError:
            if best is not None:
                break  # Optional comparison expired; keep already-certified legacy choice.
            raise
        except ValueError:
            attempts += 1
            failures += 1
            continue
        attempts += 1
        if best is None:
            best = (length, k, candidate)
            first_length = length
        else:
            if length < best[0] - eps:
                best = (length, k, candidate)
    if best is None:
        raise ValueError('Mesh Flow: no safe transfer to any remaining region')
    length, index, transfer = best
    info = dict(verified_attempts=attempts, rejected_attempts=failures,
                baseline_transfer_mm=float(first_length), selected_transfer_mm=float(length),
                improvement_mm=float(max(0.0, first_length - length)))
    return index, transfer, info
