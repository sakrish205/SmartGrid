# SmartGrid V7.5 — Preview.3.9 checkpoint and Preview.4 engineering review

## Release boundary

- Protected source checkpoint: `V7.5.0-preview.3.9` (not the stable V7.5 release).
- Remote repository: `sakrish205/SmartGrid`; publish **only** branch `feature/v7`.
- Do not push or merge into `main`, tag a stable release, or change other branches.
- Remote `feature/v7` was observed at `c9ec9f853dfeda4911f5f85a50b339dee26d7830`, equal to `main`, on 2026-12-18.
- User-reported Windows regression for Preview.3.9: **1124 passed / 67.13 seconds**, with no broken requirements. The publisher must re-run verification locally. These tests do not certify robot-safe operation.
- GUI-reported Mesh Flow coverage: 87.53%, generation 22.87 s, uncovered area 202200.3 mm². Adaptive and Conform checks were last explicitly reported for Preview.3.8 and are not a new Preview.3.9 acceptance.
- Do not change paths, spray parameters, footprint, standoff, pitch, traversal strategy, coverage definitions, collision thresholds, tolerance values, or automatic lock/force-lock behavior in this checkpoint publish.
- Publishing is source preservation only. Preview.4 functionality is NOT implemented by this document.

## Preview.4 objective and exact scope

Optimize **existing Factory mounting and arrangement**, not create a new mounting system. Preserve immutable source meshes, correct mm units, manual/automatic modes, stand types, workpiece identity, per-instance transforms, fixture contact geometry, partial selections, hidden physical groups, revision-checked commit, full Review gates, and all Standard/Factory path algorithms. Multi-region *unified* path generation is postponed to Preview.6; intelligent Force Lock to Preview.5. Preserve `TOP-001` restricted-preview handling and executable-export prohibition.

### Hotspots found in existing source and optimization logic

| ID | Source entry points | Potential weakness / precise optimization | Invariant / review criterion |
|---|---|---|---|
| M01 | `factory/mounting.py`: `_candidate_seeds`, `select_patch`, `_direction_accessible`, `propose_mount`, `alternative_mounts` | Repeated full-mesh derived arrays and ray queries per side/candidate. Precompute immutable per-geometry normals/centres/areas; rank candidates deterministically, reject by cheap eligibility before locator and contact construction; bounded search with cancellation. | Never drop a previously valid candidate or auto-change an explicitly chosen side, angles, stand, manual seed, pad/post width, or height. Check accepted mount against full original criteria. |
| M02 | `factory/mount_search.py`: `prepare_preview_mounts`, `support_centre_offset` | Geometry identity cache currently reuses source proposal, but repeated contact analysis among alternate rotations/anchors can dominate; investigate bounded memoization keyed by geometry **and** exact rotation, anchor, height and fixture spec. Precompute area-weighted geometric centroid only once per source. | Cache must not reuse spatially invalid clearances. Source-centroid score is *not* center of mass, load capacity or structural stability. Maintain `MNT-003` failure and no mutation on failed candidates. |
| M03 | `factory/contact_geometry.py`: `ContactAnalysis.__init__`, `nearby`, `contact_at`, `cap`, `adaptive_fixture`, `planar_fixture_clear` | Triangle transforms, full orientation KD-tree grouping and exact local polygon clipping are expensive. Reuse a single `ContactAnalysis` per identical immutable pose, cache bounded local footprint queries by exact pose/point/width; use broad-phase rectangle rejection first. | Never relax downward first hit, watertight contact-column proof, hole/sheet exclusion, cap/fixture interference, 4096-face bounded analysis, existing tolerances, or failure-to-uncertain/invalid review. No approximation accepted as proof. |
| M04 | `factory/layout.py`: `grid_plan` | 3 orders × up to n column choices rebuild widths, depths, cumulative centres; benchmark batches of 1,2,8,32,128,256,>256 objects. Cache computed footprints by immutable geometry and rotation; prune column counts only using admissible lower bounds, retain deterministic tie-breaking and optimal candidate among evaluated alternatives. | Preserve configured columns, explicit floor, gaps, edge, balance/aspect, item order and stable placements. No reduction in feasible layouts. |
| M05 | `factory/layout.py`: `group_bounds`, `clearance_violations` | Source rotated bounds already cached; fixture bounds and pairwise sweep may still recalc. Reuse valid group bounds within one revision and use sweep-and-prune for broad phase. | Account for **all** model and fixture geometry, including hidden physical objects where layout/review requires them. Conservative group clearance and actual shape proof remain unchanged. |
| M06 | `factory/workspace.py`: `commit_preview_mounts`, `_apply_layout`, `revision` | Avoid stale worker results and unnecessary scene rebuilds by passing immutable snapshots, checking model revision, selected IDs, fixture, transform and workspace revision before first write. Incremental redraw only for changed groups. | Atomic commit; cancel/error/reject must leave transforms and fixtures unchanged. No background write to live workspace. |
| M07 | `factory/validation.py`: `validate_model`, `_validate_layout_c1_original`, `validate_layout`, `preview_eligibility`; `factory/c1_state.py` | Per-review cache for repeated source+fixture+rotation+Z already exists. Profile duplicate checks; reuse only within identical fingerprint and immutable evidence, not across changed XY-clearance/geometry. | Valid / Invalid / Uncertain / Not Checked decisions identical; Invalid never becomes Valid or permitted by Force Lock. Review must include all expected workpieces, full clearance and geometry evidence. |
| M08 | `factory/mount_search.py` + `factory/layout.py` + GUI worker | Improve responsiveness with staged progress and cancellation checkpoints; delay UI update until geometry, layout and Review preconditions checked. | No GUI thread blocking or stale-result display. Source mesh and other workspaces untouched. |

### Explicit non-goals / frozen parameters

- No forced decimation/remeshing, smoothing, mesh repair, vertex movement, unit inference, global scale changes or new third-party dependencies.
- No modification to Adaptive, Conform, Mesh Flow, Boundary Box path math, paint footprint, standoff, gun process state, OLP/export, coverage estimator, or multi-region routing.
- No default parameter or numeric safety tolerance changes (including angle cutoffs, support widths, search budgets, floor margins, or 4096-face cap) unless separately approved and evidence-backed in a later release.
- No changes to lock/export safety authority. Virtual mounting contact is geometric evidence **not** certified structural load or robot collision safety.

## Acceptance levels: Preview.4

| Gate | Minimum satisfactory | Strong result | Block/reject |
|---|---|---|---|
| Correctness | All existing tests pass, plus new mounting/layout unit tests on exact expected geometry; no warning suppressed. | Independent oracle checks for selected contact, collision, floor, hidden-model interference; random and fixture-based differential tests. | Any previously invalid placement becomes valid without new proof; changed transform without user approval. |
| Stability | Full revision/cancellation/rollback tests, no dead UI or stale worker apply. | Repeated cold-run and manual/cached mode-switch testing without leaks. | Crash, hang, irrecoverable state, unlocked position mutation. |
| Quality | No lost feasible mount or accepted collision; same or better deterministic centrality/packing against frozen settings. | More valid cases found with equal input constraints and independent verification. | Improved score by compromising contact or geometry. |
| Performance | p50 and p95 wall-clock not materially worse on same 1/8/32/128 model cases; report cold/warm and peak RSS. | Measurably faster expensive stages without regressions elsewhere. | Speed claim without timed before/after and identical result checks. |
| Scope | Changes confined to Factory mounting/arrangement plus dedicated tests/documentation. | Small, reviewable changes with benchmarks. | Unrelated path settings, global tolerances, main branch, or export altered. |

Metrics must come from actual repeated runs on the same model, hardware, settings, and stable source revision. Use area/transform equality and stable IDs, not visual screenshots alone. No arbitrary percentage target or unsupported confidence score.

## Confidence for technical review (evidence-based, not probability)

| Subject | Present confidence | Basis and missing verification |
|---|---|---|
| Module boundaries / entry points | **High** | Functions inspected directly in the archived source reconstructed to Preview.3.9. |
| Static preservation rules and rollback approach | **High** | Explicit guards and revision-check code inspected; local publisher checks remote and hashes before commit. |
| Mount correctness for unseen models | **Unverified** | Independent physical/geometry validation not run here; need real Factory fixtures and user GUI test. |
| Performance gains from proposed optimization | **Hypothesis only** | No controlled Preview.4 before/after benchmark yet. |
| Preview.4 ready for release | **Not ready** | Not implemented, not benchmarked, not regression tested. |

## Review sequence and decision rules

1. **Freeze baseline**: publish only verified Preview.3.9 source to `feature/v7`, verify commit and tree. Preserve `main` at V7.4.
2. **Collect baselines**: saved input models/units, manual and automatic cases, 1/8/32/128 batch arrangement, valid/invalid/uncertain fixtures, cold/warm timing and memory.
3. **Profile before modifying**: measure `_candidate_seeds`, `select_patch`, exact `ContactAnalysis.cap`, alternate search, `grid_plan`, group bounds, validation and UI transfer separately.
4. **Optimize in order**: immutable source-derived data -> candidate early filtering -> contact query reuse -> layout per-revision footprint cache -> incremental GUI render; isolate each change and retain original correctness fallback.
5. **Two validation perspectives**: (A) exact differential regression with original implementation, (B) independent geometry/clearance/review evidence on real objects. Include deterministic tie handling, cancellation and malformed inputs.
6. **Release gate**: all previous tests plus new tests, zero changed authority/tolerance/algorithm settings, documented measurements, user GUI acceptance. Build only one consolidated Preview.4 package when gates pass.

## Publication notes

The included `Publish-V7-Preview39.ps1` performs a strict preview.3.9 content check and runs local Python full pytest and pip check before committing. It stages only explicitly enumerated source/test files and this review document, not unrelated modifications or `.gitignore`. It pushes **only** `feature/v7`. On any failure it stops before commit/push, except a rejected remote push leaves the local commit in place. `-CheckOnly` makes no changes. Verify final GitHub commit manually. This package does not carry proprietary model/OLP files.


---

## V7.5 documentation audit annotation — 24 December 2026

This document describes an earlier Preview.4 planning checkpoint. The uploaded source contains later Preview.4, Preview.5 and Preview.6 tests; its original release-boundary statements must be read as historical, not current remote-branch status.

**Evidence and limits:** Based on the uploaded local source snapshot, not a fresh Windows runtime execution. Historical version references elsewhere in this document are retained as history. The final hidden-bug audit, local working-tree comparison, commit and push remain pending.
