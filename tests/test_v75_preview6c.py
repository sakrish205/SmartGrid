"""Deterministic, no-GUI regression for Preview.6C comparison semantics."""
import csv
import io

import numpy as np
import pytest

from app.path.algorithm_comparison import (
    FIELDS,
    assess,
    csv_text,
    format_value,
    make_record,
)


def item(mode='Adaptive', mask=(1,2,3), selected=('FRONT',), pitch=100., standoff=100., path='part.stl', faces=30):
    data = dict(algorithm=mode, percent=99.06, reference_percent=81.89,
        selected_area=633124.5, excluded_area=132794.2, reference_area=765918.7,
        eligible_faces=54153, missed_faces=625, partial_faces=80,
        spray_length=13848.7, connector_length=18078.9,
        width=pitch, face_ids=np.array(mask))
    return make_record(data,elapsed=13.63,source_path=path,face_count=faces,
        bounds=[0,1,0,1,0,1],up_axis=2,selected_regions=selected,standoff=standoff)


def test_record_scalar_snapshot_no_mesh_arrays():
    record=item()
    assert record['values']['total_length_mm']==pytest.approx(31927.6)
    assert record['values']['coverage_percent']==99.06
    assert record['values']['time_seconds']==13.63
    assert not any(isinstance(v,np.ndarray) for v in record.values())


def test_mode_validation():
    with pytest.raises(ValueError,match='Unsupported'):item('Unknown')


def test_matching_mask_no_identity_warning():
    notes=' '.join(assess([item('Adaptive'),item('Conform')]))
    assert 'Eligible face masks differ' not in notes
    assert 'Exact eligible-face identity unavailable' not in notes


def test_changed_mask_warns():
    notes=' '.join(assess([item(),item('Conform',(2,3,4))]))
    assert 'Eligible face masks differ' in notes


def test_selected_regions_warn():
    notes=' '.join(assess([item(),item('Conform',selected=('BACK',))]))
    assert 'selections differ' in notes


def test_settings_warn():
    notes=' '.join(assess([item(),item('Conform',standoff=200.)]))
    assert 'Footprint or standoff differs' in notes


def test_geometry_warn():
    notes=' '.join(assess([item(),item('Conform',faces=40)]))
    assert 'NOT comparable' in notes


def test_meshflow_scope_warn():
    notes=' '.join(assess([item(),item('Mesh Flow')]))
    assert 'owned-candidate coverage' in notes


def test_missing_mask_not_declared_equal():
    d=dict(algorithm='Adaptive',percent=50,width=100)
    record=make_record(d,elapsed=1,source_path='x.stl',face_count=100,
        bounds=[0,1,0,1,0,1],up_axis=2,selected_regions=[],standoff=100)
    assert record['eligible_mask_hash'] is None
    assert 'Exact eligible-face identity unavailable' in ' '.join(assess([record,item('Conform')]))


def test_csv_contains_headers_and_values():
    content=csv_text([item(),item('Conform')])
    rows=list(csv.reader(io.StringIO(content)))
    assert rows[0]==['Parameter','Adaptive','Conform','Mesh Flow']
    assert any(row[0]=='Generation time (s)' and row[1]=='13.63' for row in rows)
    assert any(row[0]=='Total route length (mm)' and row[1]=='31,927.6' for row in rows)


def test_invalid_metrics_not_leaked():
    record=item()
    data=dict(algorithm='Adaptive',percent=float('nan'),width=100)
    r=make_record(data,elapsed=float('inf'),source_path='x.stl',face_count=10,
        bounds=[0,1,0,1,0,1],up_axis=2,selected_regions=(),standoff=100)
    assert r['values']['coverage_percent'] is None
    assert r['values']['time_seconds'] is None


def test_face_id_order_independent():
    assert item(mask=(3,1,2))['eligible_mask_hash']==item(mask=(1,2,3))['eligible_mask_hash']
