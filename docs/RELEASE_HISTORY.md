# SmartGrid V7.1 closeout — V7.1.3 R6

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

R6 reported eligible area 445,575.6 mm², excluded/uncertain area 5.4 mm² and common reference area 445,581.0 mm². Full-reference credited coverage is 94.35%. The screenshots show connector lines toggled off while paint markers remain, with broad raster strokes and residual local fragmentation and missed lower-edge coverage. No full-window ViewCube screenshot or measured GUI runtime is supplied with this report.

## Verification record

- V6 historical strict baseline: 357 passed at `edf6fae`.
- V7.1.2 recorded stable Windows baseline: 368 passed at `cecfa289`.
- R6 package: 31 targeted tests passed with real VTK geometry and a PyVista import stub; broader local collection blocked by missing PySide6. Installer fixture tested; live Windows acceptance and final strict suite are not established by those results.
- First Windows closeout run: 396 passed, 1 failed in 24.79 s; documentation violated the standard interface release-neutrality rule. Automatic rollback succeeded, preserving R6 hashes. The corrected closeout requires a fresh full strict run.
- The documentation closeout patch makes no algorithm, export-gate, dependency or safety-tolerance changes. Its tests validate documentation/help and patch mechanics; they are not a new motion benchmark.

Run `python -B -m pytest tests -q -rs --strict-markers --strict-config -p no:cacheprovider` using the existing local environment and `python -m pip check`. Record the actual final Windows result, do not infer it from historical counts. Keep private reference files, models, environments and archives out of Git.

## Handover to V7.2

Preserve independent generator interfaces and the four modes. Integrate accepted changes deliberately into the separate Factory Mode worktree. Multi-model arrangement, stands, mounting-face selection and batch paths are future V7.2 work. Keep unresolved full-car regression, component coverage/quality, runtime and native overlay verification on the acceptance list. No physical robot execution is authorized by this closeout. Commit/push only after explicit approval.

## V7.2A5 candidate — Factory workspace foundation

Fixed sidebar, quantity arrows, shared context styling, Ctrl+M and Factory Delete routing; documentation and mode-aware Help updated. Factory remains preview-only. Automated Windows regression and final GUI acceptance are required before Phase A closure; no physical robot qualification is implied.

## Factory Phase A acceptance (V7.2A5.1)

The project owner reported A2 GUI acceptance (30/30), A3 (16/16), A5 (31/31) and no remaining issue after the A5.1 arrow-colour patch. This is user-reported GUI evidence, not an independently captured full Windows regression log. Final strict Windows regression: 431 passed, with zero failures or skips. Factory remains a preview workspace with one-dimensional compaction. Physical rows/columns, stands and mounting are reserved for Phase B. No robot qualification is implied.

The technical and algorithm references were refined without changing application code.
