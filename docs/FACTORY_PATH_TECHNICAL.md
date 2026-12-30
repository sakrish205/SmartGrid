# Factory shared generation — integration and verification

[Home](../README.md) · [User guide](USER_GUIDE.md) · [Factory guide](FACTORY_GUIDE.md) · [Algorithms](ALGORITHM_REFERENCE.md) · [Technical reference](TECHNICAL_REFERENCE.md)

> Scope: geometric planning and review, not production qualification.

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

## Verification approach

Compare shared generation with Standard using equivalent local inputs. Test worker cancellation, stale results and actor replacement. Historical installer details remain available in Git history.

## Acceptance procedure

Import the two supplied STL files (millimetres), choose the actual up axis, arrange, mount, lock and validate.

Compare Adaptive, Conform and Mesh Flow against Standard for matching region and path settings.

Verify positive and automatic region selection, same paint passes and coverage, explicit connector discontinuities, progress and failure isolation, cancellation, cache reuse with identical instances, visibility, stale-result removal, selection, coverage report, left/right splitter drag/collapse/restore and F11, and final removal followed by import.

Check actual clearance in subsequent future full-cell qualification work; do not execute Factory previews.

## Historical verification evidence

Windows Python 3.12.10: 445 targeted and 944 full strict tests passed; both exited 0.

The native asynchronous controller and real PyVista actor-bounds test passed.

Owner acceptance: 17/19 earlier GUI checks plus 8/8 focused scaling scenarios on the final build.

Both scaling failures closed.

The full QtInteractor/actual-model functional evidence is owner-reported, not a hardware qualification.

No new dependencies.

The large-model benchmark remains an improvement opportunity.

Source units are applied automatically, with metadata/heuristic evidence retained. Geometry correction uses the shared factor ratio, staged batch replacement and rollback; fixed-floor conflict does not undo valid physical geometry. Review remains required. See [closeout](FACTORY_VALIDATION.md) for the full contract.
