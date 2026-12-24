# State audit register

Baseline `f07bc693134127f484f6733f28d6625b82081ec5`. Stabilization test candidate; not approved for main. Implemented means source correction present, not Windows acceptance.

| Issue | Disposition | Evidence / remaining work |
|---|---|---|
| SG-001: Route freshness | Implemented | Generation key, stale UI and export guard; native parameter events required. |
| SG-002: Export busy guards | Implemented | Shared Standard export guard includes active and retiring workers. |
| SG-003: Multi-selection overwrite | Implemented | Explicit edited fields, mixed values and region identity. |
| SG-004: Coverage input identity | Implemented | Capture generation inputs; use captured coverage parameters. |
| SG-005: Authorization consolidation | Partial | Shared Standard guard and existing format gates; direct API capability matrix not unified. |
| SG-006: Modal export identity | Implemented | Standard and Factory before/after identity checks. |
| SG-007: Clearance authorization | Implemented | Fail closed on failed, flagged, pending or stale motion checks; neutral export allowed. |
| SG-008: Normals/export overlap | Implemented | Private passes and GUI-thread publication; busy guard. |
| SG-009: Repeated generation | Implemented | Active/retiring worker guard; native rapid-command stress required. |
| SG-010: Failed generation | Implemented | Clear result identity and handle worker start and result errors. |
| SG-011: Stale callbacks | Implemented | Originating-worker checks, queued completion slots; native testing required. |
| SG-012: Clear during diagnostics | Implemented | Retire threads without premature release; busy guard. |
| SG-013: Shutdown | Implemented | Deferred close and worker polling; no forced thread destruction; native shutdown verification required. |
| SG-014: Profile invalidation | Implemented | Profile fingerprint included in route identity. |
| SG-015: Path scope | Partial | Signal guards retained; additional native scope transition tests outstanding. |
| SG-016: Mixed controls | Partial | Focus-aware wheel edits and field-preserving controls; full keyboard/wheel native stress outstanding. |
| SG-017: Modal selection | Partial | Region edit, rename/remove identity protected; remaining modal transitions need review. |
| SG-018: Coverage invalidation | Partial | Standard captured context and identity; full Factory cache transition verification pending. |
| SG-019: Cancelled transfers | Implemented | Reject cancelled batch publication and reset transfer state; native stress required. |
| SG-020: Workspace ownership | Partial | Busy switching and scene creation cleanup; full scene rollback and repeated native switching unverified. |
| SG-021: Mount cancellation | Verification required | Existing C1 guards retained; native cancellation injection required. |
| SG-022: Import cancellation | Partial | Import start cleanup and existing registry guards; native failure/scene transaction tests needed. |
| SG-023: Recent model access | Implemented | Distinguish missing from unavailable; preserve unavailable pinned paths. |
| SG-024: Export transaction | Implemented | Staged standalone writes and companion rollback, preserve recovery files on rollback failure; multi-file power-loss atomicity not promised. |
| SG-025: MainWindow decomposition | Partial | Extract pure guard/identity helpers; comprehensive controller decomposition incomplete. |
| SG-026: Factory decomposition | Partial | Extract region edit helper; comprehensive controller decomposition incomplete. |
| SG-027: Worker registry | Partial | Shared worker retirement and enumeration; one authoritative operation registry incomplete. |
| SG-028: UI/backend eligibility | Partial | Shared Standard UI/handler guard; all Factory and backend API decisions not unified. |
| SG-029: Regression contracts | Partial | Keep original assertions, update fixtures for explicit callbacks and nonblocking close; broader behavioral migration incomplete. |
| SG-030: Transition coverage | Partial | New targeted tests, no exhaustive 64-domain sequence coverage. |
| SG-031: External CAD/OLP | External qualification required | Internal syntax/format regressions only; target applications and engineering approval required. |


---

## V7.5 documentation audit annotation — 24 December 2026

Open audit categories: stale UI state after mode/model changes, cancellation and revision races, cache invalidation, export/preview agreement, numerical edge cases and long-running planners. These are inspection targets, not confirmed defects.

**Evidence and limits:** Based on the uploaded local source snapshot, not a fresh Windows runtime execution. Historical version references elsewhere in this document are retained as history. The final hidden-bug audit, local working-tree comparison, commit and push remain pending.
