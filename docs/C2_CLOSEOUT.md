# Factory C2 functional closeout

**Accepted baseline:** SmartGrid V7.2 C2.6.4 · 12 December 2026 · `feature/v7` development branch. This record describes accepted functionality, not a published Git tag or robot safety certificate.

## Delivered workflow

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

## Recorded acceptance

| Evidence | Result |
|---|---|
| C2.6.2 Windows full strict | 921 passed |
| C2.6.3 Windows full strict | 935 passed |
| C2.6.3 owner GUI | 17/19 passed; single and multi-workpiece scaling failed |
| C2.6.4 source preflight | 195 baseline files checked; 9 edits |
| C2.6.4 dependency check | No broken requirements |
| C2.6.4 targeted Windows | 445 passed in 40.89 s, exit 0 |
| C2.6.4 full strict Windows | 944 passed in 61.22 s, exit 0 |
| C2.6.4 native async/actor bounds | Passed |
| C2.6.4 owner scaling acceptance | 8/8 passed |

The previous 17 GUI passes covered arrangement, mouse movement/rotation, Standard scaling, Factory detection, no unit verification, mounting, locking/review, mixed generation, coverage, connectors and shutdown.

The final eight owner tests were: single ABC bumper mm→cm and cm→mm; two bumpers with one selected; both bumpers together; a different model; Custom arrangement; Fixed Floor conflict retaining corrected geometry; Standard scaling unchanged.

These close the two reported C2.6.3 failures.

Consolidated functional acceptance is 19/19; the 17 earlier checks were not separately rerun as a complete new GUI suite on C2.6.4.

The final Windows regression suite passed, including the real PyVista actor-bound/asynchronous controller test.

The original exact runtime exception for the C2.6.3 failures was not captured.

## Limits and remaining work

The 500 MB import benchmark is pending.

Full-cell paint/transit clearance validation (C3), independent full tool/robot swept volume, robot reachability, joint limits, mechanical fixture qualification, controller timing and coating quality are not certified.

Factory executable exports are unavailable; Standard export gates are unchanged.

The requested new Mesh Flow path styles and unified multi-region planner remain deferred.

No publication or commit is implied by this record.

## Documentation map

- [Factory guide](FACTORY_GUIDE.md) and [user guide](USER_GUIDE.md): operating instructions.
- [Technical](TECHNICAL_REFERENCE.md), [algorithm](ALGORITHM_REFERENCE.md), [mathematical](MATHEMATICAL_REFERENCE.md), [state machine](STATE_MACHINE_REFERENCE.md): source contracts and limitations.
- [C2 technical](C2_TECHNICAL.md), [generation](C2_ALGORITHM.md), [mathematics](C2_MATHEMATICAL.md), [lifecycle](C2_STATE_MACHINE.md), [transfers](C22_TRANSFERS.md): focused implementation notes.
- [Release history](RELEASE_HISTORY.md): historical evidence; [handover](PHASE_C_HANDOVER.md): proposed next-stage work.


---

## V7.5 documentation audit annotation — 24 December 2026

This historical C2 closeout is preserved. It does not close the later V7.5 audit or MeshFlow style backlog.

**Evidence and limits:** Based on the uploaded local source snapshot, not a fresh Windows runtime execution. Historical version references elsewhere in this document are retained as history. The final hidden-bug audit, local working-tree comparison, commit and push remain pending.
