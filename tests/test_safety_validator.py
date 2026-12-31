"""Fail-closed validation: distinguish invalid geometry from missing certification."""
from __future__ import annotations

import numpy as np
import trimesh

from app.meshflow.open_decisions import (
    ABB_TOOL_AXIS_CONVENTION,
    AcceptanceTolerances,
    ProcessConstraints,
    ToolAxisConvention,
)
from app.meshflow.safety_validator import validate_route_hard_gates
from app.path.path_model import PaintPass, PaintRoute, ProcessState, ValidationStatus


def _simple_route(points: np.ndarray, region_id: str = 'TOP') -> PaintRoute:
    """A positive-clearance TCP fixture, with explicit target and tool frame."""
    p = PaintPass(id=0, region_id=region_id, direction='mesh_flow', points=points,
                  is_forward=True, sub_index=0, slice_position=0.,
                  normals=np.tile([0., 0., 1.], (len(points), 1)),
                  tangent=np.tile(np.eye(3), (len(points), 1, 1)),
                  process_state=ProcessState(gun_on=True, speed_mmpm=1000.))
    route = PaintRoute(region_id=region_id, passes=[p], connections=[], unit='mm',
                       spacing_mm=30., total_passes=1,
                       total_length_mm=float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum()),
                       spray_normal=np.array([0.,0.,1.]))
    route._meshflow_nominal_standoff = 10.
    return route


def _fixture(points=None):
    mesh = trimesh.creation.box(extents=[400, 400, 400])
    if points is None:
        points = np.array([[-150.,0.,210.], [150.,0.,210.]])
    route = _simple_route(points)
    route._meshflow_selected_faces = np.flatnonzero(mesh.face_normals[:, 2] > .99)
    return route, mesh


def _configured():
    return (AcceptanceTolerances(surface_deviation_mm=1., orientation_jump_deg=5.,
                                 collision_clearance_mm=.5),
            ProcessConstraints(standoff_range_mm=(9.,11.), max_angle_limit_deg=10.,
                               max_speed_mmpm=2000.))


def test_all_none_tolerances_produce_incomplete_not_passed():
    route, mesh = _fixture()
    report = validate_route_hard_gates(route, mesh, AcceptanceTolerances(),
                                      ABB_TOOL_AXIS_CONVENTION, ProcessConstraints())
    assert report.status is ValidationStatus.INCOMPLETE
    assert not report.exportable
    assert report.findings and all(f.severity != 'hard' for f in report.findings)


def test_hard_geometric_violation_produces_blocked():
    # Directional target error, with clear, positive-standoff motion.
    route, mesh = _fixture(np.array([[-150.,0.,210.], [150.,0.,220.]]))
    report = validate_route_hard_gates(route, mesh, AcceptanceTolerances(surface_deviation_mm=5.),
                                      ABB_TOOL_AXIS_CONVENTION, ProcessConstraints())
    assert report.status is ValidationStatus.BLOCKED
    assert not report.exportable
    assert any(f.severity == 'hard' and f.rule_or_formula == 'F56' for f in report.findings)


def test_geometrically_valid_route_is_not_robot_certified():
    route, mesh = _fixture()
    tolerances, constraints = _configured()
    report = validate_route_hard_gates(route, mesh, tolerances,
                                      ABB_TOOL_AXIS_CONVENTION, constraints)
    assert report.status is ValidationStatus.INCOMPLETE
    assert not report.exportable
    assert all(f.severity != 'hard' for f in report.findings)
    assert {'F40','F47'} <= {f.rule_or_formula for f in report.findings if f.severity == 'incomplete'}


def test_unverified_tool_axis_convention_makes_orientation_checks_incomplete():
    route, mesh = _fixture()
    tolerances, constraints = _configured()
    unverified = ToolAxisConvention(controller='FANUC', verified=False)
    report = validate_route_hard_gates(route, mesh, tolerances, unverified, constraints)
    assert report.status is ValidationStatus.INCOMPLETE
    assert not report.exportable
    assert any(f.rule_or_formula == 'F59' and f.severity == 'incomplete'
               and 'not calibrated' in f.message for f in report.findings)


def test_zero_clearance_contact_remains_blocked():
    route, mesh = _fixture(np.array([[-150.,0.,200.],[150.,0.,200.]]))
    report = validate_route_hard_gates(route, mesh, AcceptanceTolerances(),
                                      ABB_TOOL_AXIS_CONVENTION, ProcessConstraints())
    assert report.status is ValidationStatus.BLOCKED
    assert not report.exportable
    assert any(f.severity == 'hard' and f.rule_or_formula == 'F58' for f in report.findings)


def test_invalid_standoff_range_remains_blocked():
    route, mesh = _fixture()
    report = validate_route_hard_gates(route, mesh, AcceptanceTolerances(),
                                      ABB_TOOL_AXIS_CONVENTION,
                                      ProcessConstraints(standoff_range_mm=(-1.,1.)))
    assert report.status is ValidationStatus.BLOCKED
    assert not report.exportable
    assert any(f.severity == 'hard' and f.rule_or_formula == 'F59' for f in report.findings)
