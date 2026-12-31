"""V7.5 Preview.6C: session-only, read-only coverage comparison records.

Only measured reports are included. Distinct face eligibility or mesh samples
cannot be interpreted as a controlled coverage improvement. No generation,
robot safety or export authorization is performed here.
"""
from __future__ import annotations

import csv
import io
import math
from hashlib import sha256
from pathlib import Path
from collections.abc import Mapping

import numpy as np

MODES = ('Adaptive', 'Conform', 'Mesh Flow')
FIELDS = (
    ('coverage_percent', 'Eligible coverage (%)'),
    ('full_reference_percent', 'Full-reference coverage (%)'),
    ('time_seconds', 'Generation time (s)'),
    ('eligible_area_mm2', 'Eligible / owned area (mm²)'),
    ('excluded_area_mm2', 'Excluded / uncertain area (mm²)'),
    ('reference_area_mm2', 'Reference area (mm²)'),
    ('eligible_faces', 'Eligible faces'),
    ('missed_faces', 'Missed triangles'),
    ('partial_faces', 'Partial triangles'),
    ('spray_length_mm', 'Spray length (mm)'),
    ('connector_length_mm', 'Connector length (mm)'),
    ('total_length_mm', 'Total route length (mm)'),
    ('footprint_mm', 'Effective footprint (mm)'),
    ('standoff_mm', 'Standoff (mm)'),
)


def _number(value):
    if value is None:
        return None
    try:
        x = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return x if math.isfinite(x) else None


def _mask_id(coverage):
    # Coverage estimator may supply exactly the eligible face IDs; do not
    # replace absent IDs with a fabricated equivalence claim.
    ids = coverage.get('face_ids')
    if ids is None:
        return None
    try:
        a = np.asarray(ids, dtype=np.int64)
        if a.ndim != 1 or np.any(a < 0):
            return None
        a = np.unique(a).astype('<i8', copy=False)
        return sha256(a.tobytes()).hexdigest()
    except (ValueError, TypeError):
        return None


def make_record(coverage: Mapping, *, elapsed, source_path, face_count,
                bounds, up_axis, selected_regions, standoff):
    """Snapshot scalars only, never retain mesh / route / coverage arrays."""
    mode = str(coverage.get('algorithm', ''))
    if mode not in MODES:
        raise ValueError('Unsupported coverage mode')
    bb = tuple(round(float(x), 6) for x in np.asarray(bounds, float).reshape(-1))
    if len(bb) != 6 or not all(math.isfinite(x) for x in bb):
        raise ValueError('Invalid model bounds')
    path = str(Path(source_path).resolve()) if source_path else '<unsaved>'
    mesh_key = (path.casefold(), int(face_count), bb, str(up_axis))
    spray = _number(coverage.get('spray_length'))
    connectors = _number(coverage.get('connector_length'))
    values = dict(
        coverage_percent=_number(coverage.get('percent')),
        full_reference_percent=_number(coverage.get('reference_percent')),
        time_seconds=_number(elapsed),
        eligible_area_mm2=_number(coverage.get('selected_area')),
        excluded_area_mm2=_number(coverage.get('excluded_area')),
        reference_area_mm2=_number(coverage.get('reference_area')),
        eligible_faces=_number(coverage.get('eligible_faces')),
        missed_faces=_number(coverage.get('missed_faces')),
        partial_faces=_number(coverage.get('partial_faces')),
        spray_length_mm=spray,
        connector_length_mm=connectors,
        total_length_mm=(spray + connectors) if spray is not None and connectors is not None else None,
        footprint_mm=_number(coverage.get('width')),
        standoff_mm=_number(standoff),
    )
    return dict(mode=mode, mesh_key=mesh_key, eligible_mask_hash=_mask_id(coverage),
                selected_regions=tuple(sorted(map(str, selected_regions))), values=values)


def assess(records):
    """Return explicit comparability limitations; never imply proof."""
    records = list(records)
    if len(records) < 2:
        return ['Generate and open Coverage Report for at least two algorithms.']
    notes = []
    if len({r['mesh_key'] for r in records}) > 1:
        notes.append('Different model/source, face count, geometry bounds or up-axis: results are NOT comparable.')
    widths = {r['values']['footprint_mm'] for r in records}
    standoffs = {r['values']['standoff_mm'] for r in records}
    if len(widths) > 1 or len(standoffs) > 1:
        notes.append('Footprint or standoff differs: this is not a controlled comparison.')
    if len({r['selected_regions'] for r in records}) > 1:
        notes.append('Requested region selections differ; Mesh Flow uses exclusion semantics.')
    hashes = [r['eligible_mask_hash'] for r in records]
    if any(h is None for h in hashes):
        notes.append('Exact eligible-face identity unavailable for one or more reports; percentages are descriptive only.')
    elif len(set(hashes)) > 1:
        notes.append('Eligible face masks differ; coverage percentages and missed triangle counts cannot establish improvement on a common target.')
    refs = [r['values']['reference_area_mm2'] for r in records]
    if all(x is not None for x in refs) and max(refs) - min(refs) > max(1e-5, max(refs)*1e-6):
        notes.append('Reference areas differ; full-reference percentages have different denominators.')
    if any(r['mode'] == 'Mesh Flow' for r in records):
        notes.append('Mesh Flow uses owned-candidate coverage; Adaptive/Conform eligibility may differ.')
    notes.append('Sampled geometric footprint estimate only: not coating thickness, full occlusion, collision or robot safety certification.')
    return notes


def format_value(key, value):
    if value is None:
        return 'N/A'
    if key in ('eligible_faces', 'missed_faces', 'partial_faces'):
        return f'{value:,.0f}'
    return f'{value:,.2f}' if key in ('coverage_percent','full_reference_percent','time_seconds') else f'{value:,.1f}'


def csv_text(records):
    """Excel-compatible CSV. Rows are metrics; columns are modes."""
    record_map = {r['mode']: r for r in records}
    output = io.StringIO(newline='')
    writer = csv.writer(output, lineterminator='\r\n')
    writer.writerow(['Parameter', *MODES])
    for key, label in FIELDS:
        writer.writerow([label, *(format_value(key, record_map[mode]['values'][key]) if mode in record_map else 'N/A' for mode in MODES)])
    writer.writerow([])
    writer.writerow(['Comparison notes'])
    for note in assess(records):
        writer.writerow([note])
    return output.getvalue()
