# Factory C2 — integration and verification

## Shared source

- `app/path/generation_service.py`: Standard orchestration, existing Adaptive/Conform/Mesh Flow calls, shared coverage and existing connector checks.
- `app/main_window.py`: Standard workers invoke the service; existing UI, collision display, and export behavior retained.
- `app/factory/c2_routes.py`: immutable jobs and results, local-to-world transform, target mask and area accounting, explicit discontinuities, per-workpiece publication.
- `app/factory/c2_gui.py`: sequential worker, progressive results, compact manager, report and per-model coverage actors.
- `app/ui/coverage_display.py`: common source-face palette and display geometry.
- `app/factory/c21_sidebars.py`: native splitter, independently collapsible icon rails, stored widths, reset, temporary maximize. No camera refit on resizing.

Cache is batch-local and bounded to eight unique entries; keys include source geometry/order, unit identity, up axis, mode, regions, exclusions, pitch, standoff, direction, sweep and captured profile fingerprint.

Reinstance local immutable results only, transforming each mounted model independently.

No persistent cache or performance guarantee.

Cache never certifies cell clearance.

## Historical C2.1 candidate verification

The previous installed C2 archive is the preimage.

The package verifies exact C1 Git revision/branch and every touched preimage; it refuses incompatible local edits rather than resetting them.

The installer compiles all planned Python sources, checks dependencies, verifies 796 baseline tests collect, installs with backup, runs targeted and full strict regression, expects 809 collected tests, and attempts rollback on failure.

Test counts are expected counts, not a claim of Windows execution.

Existing assertions that mandated fixed widths, the old menu label, private Standard implementation location, or artificial bridges are replaced with their new behavioral contracts; all other regression tests remain.

The local build used the supplied C2 archive, exact committed GitHub anchors and isolated C1-state tests.

The container lacks PySide6/PyVista/Rtree and cannot clone the complete repository, so native generation, actual Windows installer execution, and GUI acceptance remain mandatory.

Both supplied STL fixtures and a native acceptance script are included.

The script checks the Standard shared-reference call against the Factory adapter on equivalent inputs; it is not an independent coating or collision proof.

The exact complex-geometry Mesh Flow exception has not been reproduced here.

The release remains a candidate until the native and GUI checks pass.

## Historical acceptance procedure

Import the two supplied STL files (millimetres), choose the actual up axis, arrange, mount, lock and validate.

Compare Adaptive, Conform and Mesh Flow against Standard for matching region and path settings.

Verify positive and automatic region selection, same paint passes and coverage, explicit connector discontinuities, progress and failure isolation, cancellation, cache reuse with identical instances, visibility, stale-result removal, selection, coverage report, left/right splitter drag/collapse/restore and F11, and final removal followed by import.

Check actual clearance in subsequent C3/C4 work; do not execute Factory previews.

## Accepted C2.6.4 baseline

Windows Python 3.12.10: 445 targeted and 944 full strict tests passed; both exited 0.

The native asynchronous controller and real PyVista actor-bounds test passed.

Owner acceptance: 17/19 earlier GUI checks plus 8/8 focused scaling scenarios on the final build.

Both scaling failures closed.

The full QtInteractor/actual-model functional evidence is owner-reported, not a hardware qualification.

No new dependencies.

The large-model benchmark and publication remain pending.

Source units are applied automatically, with metadata/heuristic evidence retained. Geometry correction uses the shared factor ratio, staged batch replacement and rollback; fixed-floor conflict does not undo valid physical geometry. Review remains required. See [closeout](C2_CLOSEOUT.md) for the full contract.


---

## V7.5 documentation audit annotation — 24 December 2026

The C2 technical contract is historical; V7.5 source includes additional mounting, locking and path-planning modules.

**Evidence and limits:** Based on the uploaded local source snapshot, not a fresh Windows runtime execution. Historical version references elsewhere in this document are retained as history. The final hidden-bug audit, local working-tree comparison, commit and push remain pending.
