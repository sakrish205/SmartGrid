# Phase C — Factory path planning and next-stage handover

[Home](../README.md) · [User guide](USER_GUIDE.md) · [Factory guide](FACTORY_GUIDE.md) · [Algorithms](ALGORITHM_REFERENCE.md) · [Technical reference](TECHNICAL_REFERENCE.md)

> Scope: committed V7.5 development checkpoint `6ac0204`. This is a geometric planning tool, not a production qualification. Historical results are not a fresh runtime test.

## Current checkpoint boundary

V7.5 adds bounded mounting, path and coverage optimization. The removed Preview 8 toggle is not delivered. C3 full-cell qualification, native Factory robot execution and integrated project persistence remain outside this checkpoint. Re-audit before release.

[README](../README.md) · [Factory guide](FACTORY_GUIDE.md) · [C2 closeout](C2_CLOSEOUT.md) · [Release history](RELEASE_HISTORY.md) · [State machine](STATE_MACHINE_REFERENCE.md)

**C2 accepted baseline:** V7.2 C2.6.4, 12 December 2026. Windows 445/445 targeted, 944/944 full strict; owner functional acceptance completed. The retained Plan D preview adds geometric export and simplified scoped path editing, not C3 qualification. See [Plan D release evidence](RELEASE_HISTORY.md#plan-d-retained-preview). The 500 MB import benchmark remains open.

## Delivered C1 and C2

C1 established independent source geometry, poses, fixtures, process settings, immutable snapshots, revision-bound reviews and operation tickets. C2 added shared Standard/Factory Adaptive, Conform and Mesh Flow generation, sequential worker publication, per-instance and aggregate coverage, and bounded checked gun-OFF transfers between adjacent workpieces. The original Phase C proposal predates this implementation; this handover reflects the accepted C2 scope. See [C1 foundation](C1_TECHNICAL.md), [C2 technical notes](C2_TECHNICAL.md), [C2 algorithm](C2_ALGORITHM.md) and [transfers](C22_TRANSFERS.md).

```mermaid
flowchart LR
 A[Current eligible review] --> B[Individual previews] --> C[Checked gun-OFF transfers] --> D[Geometric preview and gaps]
```

## C3 — proposed full-cell collision and clearance validation

C3 is not implemented in this documentation patch.

Extend independent validation of candidate paint and transit geometry against all physical bodies, stands and floor, including hidden objects.

Preserve source targets, mounting exclusions, standoff and orientation evidence.

Report unresolved geometry queries and explicit gaps rather than approving unchecked motion.

Retain immutable identity and cancellation guards.

Define tool envelope and continuous-segment clearance semantics before claiming swept-volume results.

Robot reachability and joint limits require a validated robot model and are not implied by nozzle/TCP checks.

## Subsequent review and handover scope

Independent aggregate review and executable trajectory qualification need explicit additional acceptance criteria and verified robot/controller conventions.

Factory geometric export is available; executable export remains blocked.

Preserve Standard gates.

Different Mesh Flow path styles and unified multi-region path planning are deferred requests, not delivered C2 functionality.

Do not treat current per-region planner internals as the requested future unified planner.

## Proposed acceptance evidence

- Baseline full regression, current review eligibility, stale/cancelled result rejection and hidden-obstacle inclusion.
- Synthetic closed/open/concave/disconnected geometry and actual mixed automotive models, independently transformed and mounted.
- Paint, local connector and inter-workpiece segment checks; explicit unresolved gaps and minimum-clearance evidence within documented query limits.
- No new unchecked bridges, no inferred caps as paint targets, no unverified executable output.
- Separate performance benchmark for a 500 MB import, including load time, peak memory, cancellation and rescaling responsiveness; no performance target or result is asserted yet.

C2 is a functional geometric preview baseline, not a mechanically engineered cell or certified robot program. Publication is a separate owner-authorized action.


## Stabilization handover

The candidate adds route/worker/export guards without restoring discontinued full project integration. Native GUI, external format qualification and remaining architecture work are recorded in STATE_AUDIT_REGISTER.md.
