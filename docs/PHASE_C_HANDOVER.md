# Phase C — Multi-workpiece trajectory planning

[Mathematical reference](MATHEMATICAL_REFERENCE.md) — equations, symbols, units, tolerances and source functions.

[State machine reference](STATE_MACHINE_REFERENCE.md) — current state ownership, transitions, guards and proposed Phase C lifecycle.

[README](../README.md) · [Factory guide](FACTORY_GUIDE.md) · [Algorithm reference](ALGORITHM_REFERENCE.md) · [Release evidence](RELEASE_HISTORY.md#phase-b-scope-freeze--10-december-2026)

**Baseline:** frozen V7.2B5.5; 711 strict Windows tests passed. This document is a development plan, not a claim that Phase C is implemented.

## Contract inherited from Phase B

Each independent workpiece owns normalized source geometry, rigid pose, mounting fixture, paint settings and representation intent. The locked review must match the current physical workspace revision. Hidden objects remain obstacles. Source triangles and provenance govern paintable geometry; inferred orange closures are display-only.

Preserve all four Standard modes and existing export gates.

```mermaid
flowchart LR
 A[Locked current review] --> B{Eligible?}
 B -->|VALID or TOP-001 only| C[Per-workpiece preview]
 B -->|Other findings or stale| D[Block and correct]
 C --> E[Gun-OFF transfer planning]
 E --> F[Combined geometric preview]
```

## Proposed implementation sequence

**C1 — Individual paths.** Reuse existing Adaptive, Conform and Mesh Flow generators through an explicit per-instance input contract. Generate one workpiece at a time with inherited or individual settings; apply its rigid transform to positions and orientation; retain face provenance and paint/contact exclusions.

Never merge independent meshes or treat inferred closure triangles as paint targets. Establish explicit side/normal selection for open or ambiguous surfaces and report unresolved target regions.

**C2 — Cell-aware geometric checks.** Validate candidate paths against all physical workpieces, stands and floor, including hidden instances. Keep target standoff, nozzle orientation, contact exclusion and coverage evidence per workpiece. Reject or report unresolved obstruction and query failures; do not bridge them with an unchecked segment.

A geometric preview is not robot kinematic or swept-volume certification.

**C3 — Continuous combined trajectory.** Choose a workpiece order, preserve each accepted paint pass, and plan gun-OFF inter-workpiece transfers with validated geometric clearance and orientation transitions. Separate paint, local connector and interbody transfer segment types.

Check transition geometry throughout each segment; if no validated transfer exists, report disconnected paths rather than a falsely continuous route. Compare route cost without sacrificing coverage or eligibility.

**C4 — Review and handover.** Show per-workpiece and aggregate path/coverage metrics, segment visibility and transfer findings. Tag the preview with source hashes, revision, settings and uncertainty. Invalidate derived routes when physical geometry or effective settings change.

Maintain cooperative cancellation, deterministic ordering and atomic result publication. Factory executable exports belong to a later phase; no restricted preview can authorize them.

## Acceptance matrix

| Test area | Required evidence |
|---|---|
| Baseline | Retain 711 tests; run full strict Windows suite |
| Eligibility | Current VALID and TOP-001-only UNCERTAIN; block stale, INVALID and other uncertainty |
| Geometry | Five supplied models; synthetic closed, open, concave and disconnected cases |
| Transform | Identity and combined XYZ rotations; independent instances of identical source |
| Paint targets | No inferred caps or obstructed mounting targets; preserve source provenance |
| Transfers | Gun OFF; verified geometric clearance, failure handling, no unchecked links |
| State | Hidden obstacles, cancellation, invalidation and deterministic results |
| Standard | All existing modes and export gates unchanged |

## Explicit limits

Near seams and ambiguous touching are unresolved where reconstruction is unjustified. No robot reachability, joint limits, full tool/robot swept volume, fixture load or coating qualification is established by Phase B. Keep topology-only preview restrictions visible.

Future executable output requires additional independent validation and explicit release criteria. Phase B scope freeze does not waive those gates.
