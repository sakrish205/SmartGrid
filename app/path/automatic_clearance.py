"""Segment-based preview clearance for sparse automatic trajectories.

Uses the existing Mesh Flow mesh predicates without changing any mode's
connector construction. Positive standoff modes only: Boundary Box and zero
standoff intentionally place targets on the nominal surface. Not robot safety.
"""
from __future__ import annotations

import numpy as np

from app.meshflow.geometry import Geometry


def detect_automatic_clearance(routes, mesh, nozzle_radius_mm=0., *, details=None):
    if not np.isfinite(nozzle_radius_mm) or nozzle_radius_mm<0:
        raise ValueError('Invalid nozzle radius')
    geometry=Geometry(mesh)
    flags={}
    for route in routes:
        for record in [*route.passes,*route.connections]:
            is_connector = hasattr(record, 'from_pass_id')
            pid=getattr(record,'from_pass_id',record.id)
            def record_flag(kind, segment, route=route, is_connector=is_connector, record=record, pid=pid):
                if details is not None:
                    details.append({'route': route.region_id, 'kind': 'connector' if is_connector else 'spray',
                                    'id': int(record.id), 'from_pass': int(pid),
                                    'to_pass': int(record.to_pass_id) if is_connector else int(pid),
                                    'segment': int(segment), 'flag': kind})
            points=np.asarray(record.points,float)
            if len(points)<2 or not np.isfinite(points).all():
                raise ValueError('Invalid automatic motion segment')
            # An entirely inside segment may not intersect a face.
            if geometry._watertight:
                inside=geometry.inside(points[0])
                if inside is None:
                    raise ValueError('Ambiguous inside/outside in automatic clearance check')
                if inside:
                    flags[pid]='collision'
                    record_flag('collision',0)
                    continue
            for segment,(a,b) in enumerate(zip(points[:-1],points[1:])):
                # Identical connection endpoints mean no motion. Each adjacent
                # spray endpoint is already covered by its own segment check.
                if np.linalg.norm(b-a)<=geometry.eps: continue
                if geometry.segment_clear(a,b,nozzle_radius_mm): continue
                kind='collision' if not geometry.segment_clear(a,b,0.) else 'near_miss'
                if flags.get(pid)!='collision': flags[pid]=kind
                record_flag(kind,segment)
    return flags,0.
