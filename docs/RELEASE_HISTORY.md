# SmartGrid V7.1 closeout — V7.1.3 R6

[Home](../README.md) · [User guide](USER_GUIDE.md) · [Factory guide](FACTORY_GUIDE.md) · [Algorithms](ALGORITHM_REFERENCE.md) · [Technical reference](TECHNICAL_REFERENCE.md)

> Scope: committed V7.5 development checkpoint `6ac0204`. This is a geometric planning tool, not a production qualification. Historical results are not a fresh runtime test.

## V7.5 checkpoint — 24 December 2026

Source baseline `6ac0204`; previous commits `4030211` (path optimization), `512affb` (locking and validation), `6f4d597` (Factory optimization), `bcf5bad` (Preview 3.9). This documentation revision does not change the application or declare a stable release.

## V7.4B.0-preview.8.3 — animation development

**Baseline:** V7.2 Stabilization, commit `1a61eee7424ec0a59735fc162c770f77b0accd04`.

- V7.4A: initial head-only trajectory preview and playback controls.
- V7.4B previews 1–4: progressive source-surface painting, visibility and background preparation.
- Previews 5–7.1: lightweight visibility, fixed green paint, continuity improvements, compact controls and Factory transfer refinement.
- Preview 8: swept footprint and off-screen video experiment.
- Preview 8.1–8.2: restored live video capture, keyboard correction and compatible FFmpeg scaling; checked Mesh Flow connector restored in user testing.
- Preview 8.3: compare checked exterior candidate lengths; preserve validated fallback.

The latest complete Windows regression count is not recorded here. Run the release regression before publishing. Earlier test counts below are historical.

[Current animation guide](ANIMATION_GUIDE.md).

[Mathematical reference](MATHEMATICAL_REFERENCE.md) — equations, symbols, units, tolerances and source functions.

[Algorithm reference](ALGORITHM_REFERENCE.md) · [User guide](USER_GUIDE.md)

**Scope freeze:** 8 December 2026. R6 is the final planned V7.1 experiment, accepted by the project owner for closing this development stage. This is not a declaration of full robot or production qualification.

## Delivered development scope

- V7 stable application foundation: existing four path modes, single-model workflow, robot settings, neutral/native review exports, local model history and ViewCube navigation.
- V7.1.2: full-pack ZIP export and refined Home orientation; stable checkpoint `cecfa289238e5305792381ee6fca1249f2dcdac2` on `feature/v7`.
- V7.1.3 R1–R4: experimental pattern refinements; R4 reference-plane and connector-only waypoint visibility improvements retained. The sequential R1–R4 algorithm experiments are superseded by R5/R6, not additional runtime modes.
- R5: V6-derived independent Conform and Mesh Flow construction with bounded adaptation and reference fallback.
- R6: cached route scoring, exact footprint broad phase, canonical coverage eligibility check and compact ViewCube overlay. No further path-shape improvement or reliable speed gain has been demonstrated.

## Actual ABC Bumper GUI evidence

140,904 mesh triangles; Conform, 100 mm effective footprint; the final comparison uses the reported GUI values, not rounded benchmark estimates.

| Report | R4 | R5 | R6 |
|---|---:|---:|---:|
| Estimated eligible coverage | 94.36% | 94.36% | 94.36% |
| Spray length (mm) | 5,780.3 | 5,807.4 | 5,807.4 |
| Connector length (mm) | 3,485.4 | 3,473.9 | 3,473.9 |
| Uncovered eligible area (mm²) | 25,133.8 | 25,149.8 | 25,149.8 |
| Missed faces | 2,065 | 2,066 | 2,066 |
| Partial faces | 379 | 377 | 377 |
| Rejected chains | 2 | 2 | 2 |
| Unrecovered slice length (mm) | 51.938 | 51.938 | 51.938 |

R6 reported eligible area 445,575.6 mm², excluded/uncertain area 5.4 mm² and common reference area 445,581.0 mm².

Full-reference credited coverage is 94.35%.

The screenshots show connector lines toggled off while paint markers remain, with broad raster strokes and residual local fragmentation and missed lower-edge coverage.

No full-window ViewCube screenshot or measured GUI runtime is supplied with this report.

## Verification record

- V6 historical strict baseline: 357 passed at `edf6fae`.
- V7.1.2 recorded stable Windows baseline: 368 passed at `cecfa289`.
- R6 package: 31 targeted tests passed with real VTK geometry and a PyVista import stub; broader local collection blocked by missing PySide6. Installer fixture tested; live Windows acceptance and final strict suite are not established by those results.
- First Windows closeout run: 396 passed, 1 failed in 24.79 s; documentation violated the standard interface release-neutrality rule. Automatic rollback succeeded, preserving R6 hashes. The corrected closeout requires a fresh full strict run.
- The documentation closeout patch makes no algorithm, export-gate, dependency or safety-tolerance changes. Its tests validate documentation/help and patch mechanics; they are not a new motion benchmark.

Run `python -B -m pytest tests -q -rs --strict-markers --strict-config -p no:cacheprovider` using the existing local environment and `python -m pip check`. Record the actual final Windows result, do not infer it from historical counts. Keep private reference files, models, environments and archives out of Git.

## Handover to V7.2

Preserve independent generator interfaces and the four modes.

Integrate accepted changes deliberately into the separate Factory Mode worktree.

Multi-model arrangement, stands, mounting-face selection and batch paths are future V7.2 work.

Keep unresolved full-car regression, component coverage/quality, runtime and native overlay verification on the acceptance list.

No physical robot execution is authorized by this closeout. Commit/push only after explicit approval.

## V7.2A5 candidate — Factory workspace foundation

Fixed sidebar, quantity arrows, shared context styling, Ctrl+M and Factory Delete routing; documentation and mode-aware Help updated. Factory remains preview-only. Automated Windows regression and final GUI acceptance are required before Phase A closure; no physical robot qualification is implied.

## Factory Phase A acceptance (V7.2A5.1)

The project owner reported A2 GUI acceptance (30/30), A3 (16/16), A5 (31/31) and no remaining issue after the A5.1 arrow-colour patch. This is user-reported GUI evidence, not an independently captured full Windows regression log.

Final strict Windows regression: 431 passed, with zero failures or skips. Factory remains a preview workspace with one-dimensional compaction. Physical rows/columns, stands and mounting are reserved for Phase B. No robot qualification is implied.

The technical and algorithm references were refined without changing application code.

## V7.2B candidate — Factory layout and mounting

Automatic/manual variable-cell grid arrangement, independent virtual fixtures, named and picked contact patches, contact-pivot rotation, height, layout locking, floor reference and cancellable geometric review are introduced.

The Phase A regression baseline is 431; candidate targeted Factory suite: 102 passed (33 retained, 69 new) in the development environment.

The expected full Windows suite is 500; actual Windows regression and native Qt/PyVista acceptance must be recorded before release. Open shells or unresolved fixture contacts remain UNCERTAIN. No factory path generation, exports, structural or physical robot qualification are introduced.


## V7.2B2 candidate — Factory workflow and geometric corrections

Based on the owner-supplied installed V7.2B source archive.

Implements inclined convex adapter geometry and contact-centred pad-footprint review; integrated Arrange/Mount/Review setup; automatic group replan; compact stand/floor checkboxes; explicit source-unit conversion during import; fixed square target with 300 mm editable gaps; dark-grey spin arrows; global path inheritance with manager overrides; concise mounting labels and contextual errors.

Standard generation and export gates are unchanged. Development regression: 154 targeted tests passed (102 retained Factory tests, two retained mesh-loader tests, 50 new B2 tests), warnings treated as errors. Native Windows UI, real STEP import and full Windows regression remain acceptance requirements.

No production safety, structural or coating qualification is claimed.

## V7.2B3.1 — Owner-reported acceptance

The owner reported 563 strict Windows tests passed, 25/25 B2 functional checks and 12/12 native stability checks. Shutdown guards and event-filter cleanup were accepted; the font warning was not reproduced, but its original root cause was not confirmed.

Subsequent automotive bumper testing reported RIGHT-side mounting rejection and undesirable tip support on a large model. Publication remained on hold.

## V7.2B4 candidate — Centre-priority geometric mounting

B-19 through B-22: replace extreme-band-only seed selection with a bounded directional search, central region constraints and source-side point visibility; avoid automatic longitudinal end mounting on large elongated models; adapt square pad width; distribute dual-post/frame pads across proven coplanar regions where feasible.

Retain a single central shared adapter when separate pads cannot be proven. Per-pad contact-centred queries and aggregate footprint proof preserve the existing collision rules and tolerances. No geometry/path/export dependency changes or mechanical qualification.

Development targeted regression: 191 passed, including 20 new synthetic geometry tests and updated intentional fixture-part-count assertions. Actual owner bumper, Windows full regression and native GUI acceptance remain pending; no production bumper mesh was available for local testing.

## V7.2B5.1 candidate — Fast provisional mounting and inline review

The experimental B5 install passed 191 targeted and 583 full strict Windows tests, but the owner reported slow candidate checking, mounting rejection on the ABC bumper and intrusive candidate-count dialogs.

This update restores the B4 proposal algorithm, retains the non-blocking worker with cooperative cancellation and revision-checked atomic commit, reuses one preview for identical imported instances, and defers comprehensive interference checking to Lock & Validate.

Review reuses translation-equivalent own-fixture checks within a single run while checking all group envelopes independently. Progress and results are inline; no automatic mount or review-result dialog. Detailed findings remain available on request.

No collision tolerance or export gate relaxation.

Development: 208 strict targeted tests passed (191 retained, 17 new). Headless real-mesh measurements for two identical ABC bumpers: B4 preview 10.291 s, review 1.212 s; B5.1 preview 5.064 s, review 0.568 s, with identical INVALID finding counts (12).

B5.1 Automatic/Pedestal previews also generated for two front bumpers (4.888 s; review INVALID, 0.323 s) and two car bodies (4.022 s; review UNCERTAIN, 1.318 s).

These are local timings with BLAS threads limited to one, source units assumed mm and source up-axis Z, not Windows GUI timing guarantees.

Native Windows regression and UI acceptance remain pending. Actual invalid supports need correction; open-mesh containment uncertainty is retained. No mechanical or robot safety certification.

## V7.2B5.2 candidate — Local conforming fixture contacts

The owner reported 600 full strict Windows tests for B5.1, followed by repeated ABC bumper pad/post/head interference.

This candidate retains the B5.1 UI, worker, caching and separate geometric Review.

It adds a bounded, geometry-driven fallback for unproved planar footprints, using connected clipped source triangles to construct a watertight vertical contact pad and independent post below each local footprint.

Planar supports, explicit pad/post dimensions and manual pick behavior are preserved. No dependency or Standard generator/export changes.

Development strict targeted regression: 222 passed (208 retained, 14 new). Headless actual STL tests on two identical instances of each of the three owner-provided meshes returned UNCERTAIN with only open-mesh containment warnings for Automatic/Pedestal.

ABC Bumper BOTTOM/Dual post (two copies) and Automatic/Dual post and Frame (three copies) also returned UNCERTAIN solely for open-mesh containment, with no detected INVALID findings. Full Windows regression (expected 614) and native GUI testing remain outstanding.

The adaptive fallback is deliberately bounded and may reject an unsuitable closed mesh or retain an unproved open-shell preview; final Review remains authoritative. No structural or robot safety certification.

### V7.2B5.3 — Rotation-aware mounting candidate

- Spatially indexed triangle footprint queries with exact bounding-box filtering.
- Geometry-scaled candidate search, independent contact-column supports and obstruction screening in the transformed frame.
- Bounded alternative proposals; unsuccessful fitting retains the prior workspace configuration rather than committing a known unsuitable fixture.
- Existing final validation and open-shell uncertainty remain unchanged. Manual/custom configurations can be rejected if a clear fixture cannot be established.
- Targeted headless regression: 236 passed, including 14 new tests (500 index comparisons, 500 analytical contact-height comparisons, and 12 rotated cuboid configurations). Expected full Windows regression: 628. Native acceptance remains pending.
- Bounded search and geometric centrality are heuristics, not guarantees of optimal or mechanically stable fixtures.

### Factory topology processing and diagnostics

Automatic Mesh Repair in Factory Settings applies to subsequent imports. Exact-coordinate cleanup and component winding correction operate on an auxiliary containment representation. Original source files and contact, paint and interference triangles are retained.

Small inferred boundary caps are diagnostic only, not proof of a closed source solid. Closed oriented components are checked independently; detached fragments outside the reviewed fixture scope remain in surface checks. Large openings and ambiguous non-manifold geometry remain unresolved.

Global self-intersection is not exhaustively certified. Workpiece topology summaries and detailed review reports describe remaining defects and repair outcomes. Directional mounting uses bounded alternative contact seeds. Geometric review is not mechanical certification.

V7.2B5.4 candidate: expected full Windows regression 665; native acceptance pending.

### B5.5 experimental changes
Adaptive automatically sized contact-column supports use an 8 mm minimum post width and 10 mm minimum pad width, check the post volume, and prefer distributed central contact sets. These are geometric proposal constraints, not mechanical ratings; conventional and manual fixtures are unchanged.

Diagnostic small convex planar boundary caps can use 3–32 corners and are never definitive solid containment evidence.

Boundary-cycle and ambiguous connectivity details are recorded.

Non-manifold repair, seam reconstruction, independent adapter sizing, explicit surface-model designation, and grouped expandable reports are not implemented in this candidate.

Real-world and native Windows acceptance remain pending.

### V7.2B5.5 — Final correction delivery (historical installation record)

Supersedes the experimental local-test package.

B-50 through B-60 implementation areas are addressed by exact seam and sheet/fan connectivity repair, source provenance and reconstructed display, independent full-width posts and adapters, bounded support-set ranking, mixed-model/rotation verification, grouped review, representation intent and a structured Phase C preview eligibility contract.

Ambiguous touching, approximate seams and unrepresented large/curved openings are deliberately not forced closed. Source files and existing Standard generation/export behavior are unchanged.

Local verification: all 319 strict targeted tests passed (279 retained plus 40 new). All five supplied STL meshes were tested in two locked combined-workspace configurations (Automatic/Pedestal and RIGHT/Dual post, 800 mm, X/Y/Z 30°).

ABC Bumper had no local findings; the other four had TOP-001 only. No INVALID findings were reported in these configurations. Original file hashes were unchanged. Expected full Windows regression: at least 711 tests.

Full native Windows regression and GUI acceptance remain required because local PySide6/PyVista dependencies are unavailable. No commit or push performed.


## Phase B scope freeze — 10 December 2026

The project owner approved freezing the B5.5 implementation and moving development to Phase C. This is a scope freeze, not physical robot qualification or publication. The earlier candidate acceptance requirements above describe historical stages, not current regression status.

**Owner-reported native Windows installation:** exact baseline and payload verified; 19 files installed; 319 targeted tests passed in 6.62 s; 711 full strict tests passed in 17.23 s; dependency checks clean before and after installation; `git diff --check` completed with LF/CRLF conversion notices only.

No commit or push was performed. The prior local algorithm and independent package runs each passed 319 tests. The full local headless run was dependency-limited; the actual Windows run is the full-suite evidence.

| Workpiece | Closed components | Boundary edges | Native review |
|---|---:|---:|---|
| Car Body | 2/10 | 188 | TOP-001 |
| ABC Bumper | 1/4 | 10 | No local findings |
| Front Bumper | 0/1 | 1,153 | TOP-001 |
| Nissan GTR | 0/45 | 5,705 | TOP-001 |
| Part1 | 0/47 | 5,529 | TOP-001 |

The six supplied native text reports have identical SHA-256 content hashes and constitute one distinct report, not six independently verified configurations. The report confirms restricted Phase C preview eligibility, four TOP-001 findings and no reported INVALID findings.

It does not include stand parameters or prove visual acceptance. Car Body: 69 overloaded edges separated, 21 vertex-fan splits, 140 zero-area faces removed; Nissan: 877 duplicate faces removed, 19 fan splits, 684 ambiguous non-manifold edges retained; Part1: 33 fan splits.

Near-seam candidates total 156 (61, 21, 74 respectively), not automatically welded. Original files remained unchanged in local five-model tests. None of these source meshes is fully watertight.

B-50–B-60 are addressed within the conservative implementation scope: exact connectivity and seam repair, balanced support ranking, independent post/pad/adapter geometry, component-aware reconstruction, mixed workpieces and rotations, grouped diagnostics, representation intent, source preservation and locked-revision preview eligibility.

Ambiguous sheet assignments, approximate seams, large missing surfaces and exhaustive self-intersection verification remain limitations. No claim of full watertight reconstruction or complete native visual acceptance is made.

The documentation-only closeout retains Standard Mode behavior, all existing application code and dependencies. Phase C begins with independent workpiece paths and gun-off transfer planning, subject to explicit preview gates; see [Phase C handover](FACTORY_ROADMAP.md). Publication requires separate approval.

### Documentation organization

The documentation closeout separates architecture, algorithm procedures and the mathematical equation index. The [Mathematical Reference](MATHEMATICAL_REFERENCE.md) records source-linked formulas and heuristic coefficients. Existing historical evidence is preserved. No program behavior changes.

### State-machine documentation closeout

The [State Machine Reference](STATE_MACHINE_REFERENCE.md) records existing state domains, transition guards, worker lifecycle and proposed Phase C revision contracts. No application code or export policy is changed by this addition. The native Windows release regression remains the publication gate.

## V7.2B.1 — Indexed OBJ maintenance

Factory import preserves indexed connectivity and signed shell orientation for eligible closed OBJ sources. Existing STL and Standard Mode processing and validation gates remain unchanged. See [Indexed OBJ maintenance](INDEXED_OBJ_MAINTENANCE.md) for scope and limitations. Windows verification: 719 strict regression tests, including eight new tests, and the actual R5.7 source audit passed. The original v7.2B tag remains immutable; no Phase C implementation is included.

## C2 functional closeout — 12 December 2026

Accepted V7.2 C2.6.4 closes the Factory C2 functional stage. C2.6.3 passed 935 strict tests but the owner reported two Factory scaling failures (17/19 GUI checks passed). C2.6.4 corrected fixed-floor preview handling, batch/scene publication and persistent error reporting. Windows preflight checked 195 files; nine edits installed; dependency check clean; 445 targeted tests passed in 40.89 s and 944 full strict tests passed in 61.22 s, both exit 0. The new native async/real actor-bounds test passed. The owner confirmed all eight final scaling checks, including ABC bumper single/batch scaling and Fixed Floor behavior. No remaining reported C2 GUI defects; consolidated functional acceptance 19/19, not a fresh 19-case GUI rerun. The 500 MB benchmark, C3 full-cell validation and publication remain pending. See [C2 closeout](FACTORY_VALIDATION.md).

This documentation patch changes Markdown only. It does not change runtime code, dependencies, generators or export gates and does not commit or push.

## Plan D retained preview

**Version:** V7.2D.0-preview.1.1.1. **Scope:** Factory geometric export plus focused UI improvements, not executable robot output or complete project persistence.

- Preview 1: 112 targeted and 959 full strict Windows tests passed; owner manual acceptance 10/10.
- Preview 2.2: 967 full strict tests passed, but the owner discontinued this scope. Exact Preview 1 rollback verified all 234 source hashes; dependency check clean; 959 full strict tests passed in 47.39 s on 13 December 2026. Preview 2 functionality is not included.
- Preview 1.1: menu styling, Factory Path menu, grouped context menus, Global/Selected editing, Mixed values and Reset to Global. First strict run had 959 passes and one source-contract failure in Geometry Type menu construction; automatic rollback succeeded.
- Preview 1.1.1: corrected that construction while retaining styling and the existing regression assertion. The owner reported 10/10 manual UI acceptance with no issues.

**Publication gate:** dependency check and full strict Windows regression must pass with 960 tests and no failures or skips. Actual test output is captured in the publication commit message; no unobserved automated result is claimed here.

**Limitations:** no complete `.sgproj` workspace integration, Save/Open, AutoSave, GUI Undo, OBJ/STEP path export or Factory executable OLP. Factory geometric JSON/CSV/STL/DXF and Full Pack remain available under current review/route gates. No physical robot qualification or independent CAD/OLP certification is claimed.


## Stabilization test candidate

Based on published commit `f07bc693`; 333 local targeted tests passed, one skipped, four deselected. Full suite collection could not complete without native dependencies. Not published or accepted. See STATE_AUDIT_REGISTER.md.
