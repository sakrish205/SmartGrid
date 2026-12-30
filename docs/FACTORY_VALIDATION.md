# Factory path validation

[Home](../README.md) · [User guide](USER_GUIDE.md) · [Factory guide](FACTORY_GUIDE.md) · [Algorithms](ALGORITHM_REFERENCE.md) · [Technical reference](TECHNICAL_REFERENCE.md)

> Scope: geometric planning and review, not production qualification.

**Accepted baseline:** SmartGrid shared generation · 12 December 2026 · development branch. This record describes accepted functionality, not a published Git tag or robot safety certificate.

## Supported workflow

```mermaid
flowchart LR
 A[Import and auto units] --> B[Arrange] --> C[Mount] --> D[Lock and review]
```

```mermaid
flowchart LR
 A[Eligible current review] --> B[Sequential shared generation] --> C[Checked transfers] --> D[Coverage and gap report]
```

- Independent Standard and Factory workspaces; STL/OBJ/STEP, quantity, source up-axis and automatic units. Manual single/batch mesh scale correction preserves embedded CAD normalization. No unit verification popup or confidence gate.
- Automatic and Custom arrangement with immediate edits, physical gaps, grid dragging, 45° floor rotation and independent virtual fixtures. Fixed Floor stays fixed; a corrected oversized model is editable but cannot lock an infeasible layout.
- Mount Selected/All, provisional Pedestal/Dual post/Frame, geometric locked review, grouped findings, independent paint settings and original source provenance.
- Shared Adaptive, Conform and Mesh Flow service, sequential progressive publication, bounded cache and explicit checked gun-OFF transfers. Coverage is an area-weighted estimate; missing transfers remain gaps.
- Revision-bound validation and transactional scaling/actor replacement, persistent scaling failure feedback and cancellation/shutdown guards.

## Historical acceptance evidence

| Evidence | Result |
|---|---|
| shared generation Windows full strict | 921 passed |
| shared generation Windows full strict | 935 passed |
| shared generation owner GUI | 17/19 passed; single and multi-workpiece scaling failed |
| shared generation source preflight | 195 baseline files checked; 9 edits |
| shared generation dependency check | No broken requirements |
| shared generation targeted Windows | 445 passed in 40.89 s, exit 0 |
| shared generation full strict Windows | 944 passed in 61.22 s, exit 0 |
| shared generation native async/actor bounds | Passed |
| shared generation owner scaling acceptance | 8/8 passed |

The previous 17 GUI passes covered arrangement, mouse movement/rotation, Standard scaling, Factory detection, no unit verification, mounting, locking/review, mixed generation, coverage, connectors and shutdown.

The final eight owner tests were: single ABC bumper mm→cm and cm→mm; two bumpers with one selected; both bumpers together; a different model; Custom arrangement; Fixed Floor conflict retaining corrected geometry; Standard scaling unchanged.

These close the two reported shared generation failures.

Consolidated functional acceptance is 19/19; the 17 earlier checks were not separately rerun as a complete new GUI suite on shared generation.

The final Windows regression suite passed, including the real PyVista actor-bound/asynchronous controller test.

The original exact runtime exception for the shared generation failures was not captured.

## Limits and remaining work

The 500 MB import benchmark is pending.

Full-cell paint/transit clearance validation (full-cell validation), independent full tool/robot swept volume, robot reachability, joint limits, mechanical fixture qualification, controller timing and coating quality are not certified.

Factory executable exports are unavailable; Standard export gates are unchanged.

The requested new Mesh Flow path styles and unified multi-region planner remain deferred.

Historical test results do not establish current release acceptance.

## Documentation map

- [Factory guide](FACTORY_GUIDE.md) and [user guide](USER_GUIDE.md): operating instructions.
- [Technical](TECHNICAL_REFERENCE.md), [algorithm](ALGORITHM_REFERENCE.md), [mathematical](MATHEMATICAL_REFERENCE.md), [state machine](STATE_MACHINE_REFERENCE.md): source contracts and limitations.
- [shared generation technical](FACTORY_PATH_TECHNICAL.md), [generation](FACTORY_PATH_ALGORITHMS.md), [mathematics](FACTORY_PATH_MATHEMATICS.md), [lifecycle](FACTORY_PATH_STATES.md), [transfers](TRANSFER_PLANNING.md): focused implementation notes.
- [Release history](RELEASE_HISTORY.md): historical evidence; [handover](FACTORY_ROADMAP.md): proposed next-stage work.
