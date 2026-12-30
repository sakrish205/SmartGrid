# SmartGrid — Technical Reference

[Home](../README.md) · [User guide](USER_GUIDE.md) · [Factory guide](FACTORY_GUIDE.md) · [Algorithms](ALGORITHM_REFERENCE.md) · [Technical reference](TECHNICAL_REFERENCE.md)

> Scope: committed V7.5 development checkpoint `6ac0204`. This is a geometric planning tool, not a production qualification. Historical results are not a fresh runtime test.

## V7.5 — planning improvements

The reference route remains the comparison baseline. Optimizations are bounded, not permission to accept unchecked geometry.

- **Transverse spacing:** `surface_hybrid.py` and `surface_spacing.py` estimate cross-lane surface distance from normals, with bounded compensation. Alternative positions can supplement or redistribute lanes. A candidate must pass the applicable quality and coverage checks; fallback retains the reference where allowed.
- **Surface domains:** `surface_domains.py` groups compatible adjacent targets and evaluates a candidate against the named-region reference. `region_partition.py` separates eligible disconnected components. Neither is an unrestricted unified multi-region toggle.
- **Coverage recovery:** Mesh Flow can try additional whole lanes or local clipped passes around missed samples. Local insertion uses checked connections; failure does not authorize a straight bridge. Region ordering compares verified transfers, not just Euclidean distance.
- **Exact caching:** generation-local memoization reuses exact query results with bounded storage (32 MiB and 65,536 entries in the cache implementation). It does not relax geometry tolerances. Factory batch reuse is separate and preserves instance pose.
- **Algorithm comparison:** the read-only comparison shows recorded Adaptive, Conform and Mesh Flow metrics, including time, coverage and route lengths. Compare equivalent geometry and settings; absent results are N/A. It is not an automatic algorithm selector.

```mermaid
flowchart LR
 A[Reference route] --> B[Bounded candidate]
 B --> C{Applicable checks pass?}
 C -->|Yes| D[Candidate]
 C -->|No| E[Reference or reported failure]
```

## Source navigation by subsystem

The following inventory lists the actual Python modules in the archived application. Internal helpers are not necessarily GUI features.

### `animation`

[`actors`](../app/animation/actors.py), [`adapters`](../app/animation/adapters.py), [`controller`](../app/animation/controller.py), [`coverage`](../app/animation/coverage.py), [`demo_surface`](../app/animation/demo_surface.py), [`occlusion`](../app/animation/occlusion.py), [`preparation`](../app/animation/preparation.py), [`surface`](../app/animation/surface.py), [`timeline`](../app/animation/timeline.py), [`video`](../app/animation/video.py), [`visibility`](../app/animation/visibility.py), [`worker`](../app/animation/worker.py)

### `export`

[`csv_export`](../app/export/csv_export.py), [`factory_adapter`](../app/export/factory_adapter.py), [`full_pack`](../app/export/full_pack.py), [`json_export`](../app/export/json_export.py), [`mesh_export`](../app/export/mesh_export.py), [`neutral_geometry`](../app/export/neutral_geometry.py), [`olp_export`](../app/export/olp_export.py), [`transactions`](../app/export/transactions.py)

### `factory`

[`boundary_repair`](../app/factory/boundary_repair.py), [`c1_state`](../app/factory/c1_state.py), [`c21_sidebars`](../app/factory/c21_sidebars.py), [`c22_transfers`](../app/factory/c22_transfers.py), [`c24_support`](../app/factory/c24_support.py), [`c2_gui`](../app/factory/c2_gui.py), [`c2_routes`](../app/factory/c2_routes.py), [`c2_snapshots`](../app/factory/c2_snapshots.py), [`contact_geometry`](../app/factory/contact_geometry.py), [`controller`](../app/factory/controller.py), [`d_export_ui`](../app/factory/d_export_ui.py), [`importer`](../app/factory/importer.py), [`layout`](../app/factory/layout.py), [`layout_ui`](../app/factory/layout_ui.py), [`manual_layout`](../app/factory/manual_layout.py), [`manual_scene`](../app/factory/manual_scene.py), [`mount_search`](../app/factory/mount_search.py), [`mounting`](../app/factory/mounting.py), [`region_edits`](../app/factory/region_edits.py), [`scene`](../app/factory/scene.py), [`topology`](../app/factory/topology.py), [`topology_report`](../app/factory/topology_report.py), [`unit_controls`](../app/factory/unit_controls.py), [`unit_detector`](../app/factory/unit_detector.py), [`unit_review`](../app/factory/unit_review.py), [`units`](../app/factory/units.py), [`v74_exterior`](../app/factory/v74_exterior.py), [`v74_transfer_efficiency`](../app/factory/v74_transfer_efficiency.py), [`validation`](../app/factory/validation.py), [`workspace`](../app/factory/workspace.py)

### `mesh`

[`loader`](../app/mesh/loader.py), [`preprocessor`](../app/mesh/preprocessor.py), [`regions`](../app/mesh/regions.py)

### `meshflow`

[`comparison`](../app/meshflow/comparison.py), [`core_generator`](../app/meshflow/core_generator.py), [`coverage_recovery`](../app/meshflow/coverage_recovery.py), [`curve_conditioner`](../app/meshflow/curve_conditioner.py), [`diagnostics`](../app/meshflow/diagnostics.py), [`direction_estimator`](../app/meshflow/direction_estimator.py), [`export_gate`](../app/meshflow/export_gate.py), [`geometry`](../app/meshflow/geometry.py), [`global_route_planner`](../app/meshflow/global_route_planner.py), [`lane_planner`](../app/meshflow/lane_planner.py), [`legacy_aliases`](../app/meshflow/legacy_aliases.py), [`local_recovery`](../app/meshflow/local_recovery.py), [`open_decisions`](../app/meshflow/open_decisions.py), [`overlap_resolver`](../app/meshflow/overlap_resolver.py), [`process_state_planner`](../app/meshflow/process_state_planner.py), [`r5_support`](../app/meshflow/r5_support.py), [`recovery_stations`](../app/meshflow/recovery_stations.py), [`recovery_topology`](../app/meshflow/recovery_topology.py), [`region_manager`](../app/meshflow/region_manager.py), [`safety_validator`](../app/meshflow/safety_validator.py), [`sequence_optimizer`](../app/meshflow/sequence_optimizer.py), [`spatial_index`](../app/meshflow/spatial_index.py), [`surface_intersector`](../app/meshflow/surface_intersector.py), [`transition_planner`](../app/meshflow/transition_planner.py), [`verified_region_order`](../app/meshflow/verified_region_order.py)

### `path`

[`adaptive_refinement`](../app/path/adaptive_refinement.py), [`algorithm_comparison`](../app/path/algorithm_comparison.py), [`automatic_clearance`](../app/path/automatic_clearance.py), [`bbox_generator`](../app/path/bbox_generator.py), [`collision`](../app/path/collision.py), [`conform_queries`](../app/path/conform_queries.py), [`conform_refinement`](../app/path/conform_refinement.py), [`connector`](../app/path/connector.py), [`coverage_candidates`](../app/path/coverage_candidates.py), [`curvature_metrics`](../app/path/curvature_metrics.py), [`face_grid_coverage`](../app/path/face_grid_coverage.py), [`face_grid_generator`](../app/path/face_grid_generator.py), [`generation_cache`](../app/path/generation_cache.py), [`generation_service`](../app/path/generation_service.py), [`generator`](../app/path/generator.py), [`geodesic_generator`](../app/path/geodesic_generator.py), [`local_normals`](../app/path/local_normals.py), [`mesh_quality`](../app/path/mesh_quality.py), [`orientation_frames`](../app/path/orientation_frames.py), [`path_model`](../app/path/path_model.py), [`r5_conform`](../app/path/r5_conform.py), [`r5_conform_planner`](../app/path/r5_conform_planner.py), [`r5_coverage`](../app/path/r5_coverage.py), [`r5_math`](../app/path/r5_math.py), [`r5_pattern`](../app/path/r5_pattern.py), [`r5_witness`](../app/path/r5_witness.py), [`r5_zones`](../app/path/r5_zones.py), [`region_partition`](../app/path/region_partition.py), [`resampler`](../app/path/resampler.py), [`segment_runs`](../app/path/segment_runs.py), [`slicer`](../app/path/slicer.py), [`standoff_pass`](../app/path/standoff_pass.py), [`stitcher`](../app/path/stitcher.py), [`surface_domains`](../app/path/surface_domains.py), [`surface_hybrid`](../app/path/surface_hybrid.py), [`surface_quality`](../app/path/surface_quality.py), [`surface_safety`](../app/path/surface_safety.py), [`surface_spacing`](../app/path/surface_spacing.py), [`validator`](../app/path/validator.py)

### `project`

[`actions`](../app/project/actions.py), [`store`](../app/project/store.py)

### `reference`

[`reference_metrics`](../app/reference/reference_metrics.py), [`reference_model`](../app/reference/reference_model.py)

### `robot`

[`robot_manager_dialog`](../app/robot/robot_manager_dialog.py), [`robot_profile`](../app/robot/robot_profile.py)

### `ui`

[`algorithm_compare_dialog`](../app/ui/algorithm_compare_dialog.py), [`coverage_display`](../app/ui/coverage_display.py), [`mesh_display_helpers`](../app/ui/mesh_display_helpers.py), [`recent_models_menu`](../app/ui/recent_models_menu.py), [`ribbon`](../app/ui/ribbon.py), [`stl_export_dialog`](../app/ui/stl_export_dialog.py), [`view_cube`](../app/ui/view_cube.py), [`view_cube_geometry`](../app/ui/view_cube_geometry.py), [`view_cube_overlay`](../app/ui/view_cube_overlay.py), [`view_settings_dialog`](../app/ui/view_settings_dialog.py), [`viewer`](../app/ui/viewer.py)

## V7.4 animation integration

- `app/animation/adapters.py`: capture current routes and checked transfers.
- `timeline.py`: time-based gun movement and process state.
- `preparation.py`, `worker.py`: cancellable preparation and current-result reuse.
- `demo_surface.py`: lightweight paint events; `surface.py`, `actors.py`: display buffers and actors.
- `controller.py`: playback controls, shortcuts and lifecycle.
- `video.py`: live viewport frame capture and FFmpeg streaming.
- `app/factory/v74_exterior.py`, `v74_transfer_efficiency.py`: Factory exterior transfer refinement.

The video renderer uses the actual live scene. Output scaling does not require per-frame viewport resizing. The detached exporter is superseded.

The visualization is not an authoritative planning or coverage result.

[Mathematical reference](MATHEMATICAL_REFERENCE.md) — equations, symbols, units, tolerances and source functions.

[State machine reference](STATE_MACHINE_REFERENCE.md) — current state ownership, transitions, guards and C2 lifecycle.

**Historical Factory geometry baseline:** V7.2D.0-preview.1.1.1 — geometric export and scoped path-editing UI. [Release evidence](RELEASE_HISTORY.md#plan-d-retained-preview) · [C2 closeout](C2_CLOSEOUT.md) · [C3 handover](PHASE_C_HANDOVER.md). The C2 generation and physical-review contracts remain unchanged.

[Back to README](../README.md) · [Illustrated user guide](USER_GUIDE.md) · [Algorithm reference](ALGORITHM_REFERENCE.md) · [Closeout](RELEASE_HISTORY.md)

**Scope:** Standard planning at V7.1.3 R6, Factory C2 geometry algorithms, and the retained Plan D geometric-export and scoped-editing integration. Earlier test counts are historical.

The historical C2 Windows baseline passed **944 strict tests in 61.22 s**, including 445 targeted tests in 40.89 s.

The retained Plan D baseline passed 959 strict tests after rollback, and the owner accepted the subsequent ten UI checks.

See Release History for the corrected UI publication gate.

Historical V6 strict active-suite run: **357 passed in 27.67 s** at `edf6fae` (`tests/ -W error`). The earlier STL checkpoint had 349 passed with NumPy 2.4.6 and VTK 9.6.2. The older 331-test baseline below is retained as historical context. External OLP and physical robot validation remain outstanding.

SmartGrid is an offline Windows desktop application for geometric spray-paint trajectory planning on STL, OBJ and STEP workpieces.

It combines four path modes, interactive 3D visualization, a single robot settings configuration, geometric validation and trajectory export.

It is not a certified robot controller.

## Architecture and implementation map

SmartGrid runs a Qt desktop event loop with PySide6 controls and PyVista/VTK viewports.

Trimesh and numerical geometry routines supply planning geometry; the renderer is not the authoritative trajectory data model.

Standard owns its single-model planning state, while Factory owns a separate collection of preview instances.

Switching workspaces does not merge their models or regenerate routes.

```mermaid
flowchart LR
 A[MainWindow and ribbon] --> B[Standard model and route state]
 A --> C[Factory controller and registry]
 B --> D[Planning and validation]
 D --> E[Standard viewer and export gates]
 C --> F[Factory scene and sidebar]
```

### Source navigation

| Responsibility | Source and entry point |
|---|---|
| Main window, mode routing and Standard workflow | [`app/main_window.py`](../app/main_window.py), `MainWindow` |
| Mesh loading and preprocessing | `app/mesh/loader.py`, `app/mesh/preprocessor.py` |
| Standard generation entry | [`app/path/generator.py`](../app/path/generator.py), `generate_route` |
| Route representation | [`app/path/path_model.py`](../app/path/path_model.py), `GenerationParams`, `PaintPass`, `Connection`, `PaintRoute` |
| Conform candidate construction | `app/path/conform_refinement.py`, `app/path/r5_math.py` |
| Mesh Flow raster and global assembly | `app/meshflow/core_generator.py`, `app/meshflow/global_route_planner.py` |
| Sampled coverage | `app/path/face_grid_coverage.py`, `estimate_coverage` and mode-specific entry points |
| Mesh Flow transfer and export checks | `app/meshflow/transition_planner.py`, `safety_validator.py`, `export_gate.py` |
| Shared ribbon, viewer and camera cube | `app/ui/ribbon.py`, `viewer.py`, `view_cube.py`, `view_cube_geometry.py` |
| Factory state and positioning | [`app/factory/workspace.py`](../app/factory/workspace.py), `Workspace`, `Workpiece`, `PaintSettings` |
| Factory loading and GUI integration | `app/factory/importer.py`, `controller.py`, `scene.py` |

The [Algorithm Reference](ALGORITHM_REFERENCE.md) covers execution logic, pseudocode and geometric constraints. The [Mathematical Reference](MATHEMATICAL_REFERENCE.md) is the dedicated equation index for formulas, symbols, units and numerical tolerances. This document focuses on software ownership and integration. The four path modes are unchanged by the Factory preview implementation.

### Mesh and route lifecycle

The Standard import workflow loads and preprocesses one source mesh.

MeshData carries the source path, triangle mesh, face normals and centroids, axis-aligned bounds, up-axis and PyVista representation.

Source units are detected or estimated and normalized automatically; a manual Parameters → Unit change rescales loaded mesh geometry.

Face ownership and visibility are planning concepts, not actor-selection state.

Standard generation constructs passes and connections from the selected mode and parameters. Route data is retained separately from display actors. The viewer projects route geometry and optional coverage overlays; toggling arrows or connectors does not mutate route data.

Existing validation and export gates determine permissible output. The application is not a robot controller.

### Factory data ownership and lifecycle

Each `Workpiece` has a UUID (`model_id`), source path, unique case-insensitive name, geometry reference, proper rigid 4×4 transform, independent `PaintSettings`, region set, visibility flag and revision. Geometry can be reused across quantities; settings are copied per instance.

`Workspace` maintains insertion order, active ID, selected ID set and a saved visibility map during isolation. IDs—not display names or row positions—are the stable identity.

`ImportWorker` processes requests sequentially in a QThread. It accepts STL/OBJ/STEP/STP, resolves source paths and caches preprocessed geometry within the import run by resolved path, modification time, file size and source up-axis. It emits progress, loaded and failed signals.

Cancellation is cooperative at request boundaries; a native load already running is not forcibly interrupted. Each requested quantity is validated as an integer from 1 to 99 by `Workspace.make_instances`.

```mermaid
flowchart LR
 A[Import request] --> B[Worker load and preprocess]
 B --> C[Create independent instances]
 C --> D[Workspace registry]
 D --> E[Scene actors and manager rows]
```

`FactoryScene` extends `MeshViewer`. It tracks model actors by UUID and applies the instance transform. Fixture and inferred-cap actors are separately managed. It tracks both the model and actor maps. Left-click selection uses a VTK cell picker restricted to visible actors, converting widget coordinates to render-window coordinates and distinguishing a click from a drag.

Right-click opens shared-styled actions without changing selection. Selection and settings belong to the workspace, not the VTK actors.

The controller coordinates sidebar, ribbon and context-menu actions. The fixed 260-pixel sidebar uses a QWidget rather than a dock or splitter. Workpieces toggles its visibility; the ribbon remains full width. Multiple selection disables individual parameter editing.

Delete is routed to selected workpieces with confirmation and is guarded against text/numeric field editing. Ctrl+M switches workspaces; Ctrl+W is not assigned to the manager.

### Visibility, positioning and camera invariants

- Rename preserves UUID and transform; duplicate case-insensitive names are rejected.
- A visibility checkbox applies to one workpiece. Selected-set Hide / Show toggles selected items, and Show All is a distinct sidebar action. Isolation saves prior visibility; explicit visibility changes during isolation update that saved map. Restore uses the map rather than unconditionally showing all. Adding/removing a model exits isolation through restoration.
- Historical Phase A compaction skipped hidden models and translated visible models in insertion order along X. The incoming model's maximum transformed extent determines its gap. Rotation, Y/Z translation and settings remain intact. Initial instance creation maps source up-axis to Z, centres Y and sets minimum Z to zero. See [Factory preview geometry](ALGORITHM_REFERENCE.md#8-factory-phase-a--preview-geometry-and-arrangement) for the exact equations.
- Camera fitting uses aggregate visible actor bounds and viewport aspect ratio. Home aligns LEFT–TOP–FRONT relative to the active up-axis. Factory uses orthographic fitting; camera operations do not alter workpiece transforms. Viewport state is independent of Standard state.

These are historical Phase A mechanisms; the Phase B layout and fixture foundation is documented below. The current C2 baseline adds Factory generation and bounded geometric transfers; executable Factory export is still unavailable.

### Validation and testing responsibilities

The Factory workspace tests exercise pure state, transform validity, identity, compaction, visibility, selection and camera-fit calculations; some tests check source contracts. These are not native Qt interaction tests. Windows GUI acceptance complements those checks.

Standard route regression tests and existing export restrictions remain in force; no physical robot certification is implied.


## Installation (Windows)

### Windows executable installer (when available)

Run `SmartGrid_Setup.exe` from a trusted distribution. The wizard checks for 64-bit Python 3.12, installs the application in a dedicated folder, creates `.venv\smartgrid`, installs dependencies there, runs compatibility checks and creates a desktop shortcut using `run.bat`.

Internet access is required for first-time dependency installation. The shortcut starts SmartGrid without installing dependencies again. Repair refreshes packaged files and updates the local environment; use a dedicated installation directory, not a source checkout.

Back up personal files before repair or uninstall. Uninstall removes the dedicated installation and its environment, not the shared Python packages.

### First-time setup from source

1. Install 64-bit Python 3.12 from [python.org](https://www.python.org/downloads/). Enable the Python launcher or Add Python to PATH during installation.
2. Clone this repository or download and extract its source ZIP. Open the extracted folder containing `main.py`, `requirements.txt`, `setup.bat` and `run.bat`.
3. Double-click `setup.bat`. This creates `.venv\smartgrid`, installs project dependencies into that environment and checks package consistency and VTK/NumPy conversion. Internet access and additional disk space are required for this step. Wait for the setup success message.
4. Double-click `run.bat` to launch SmartGrid. Repeat only this step for normal use; no environment activation or internet connection is required for ordinary offline operation.

The setup script uses Python 3.12 and does not install, remove or downgrade global Python packages. Do not copy a virtual environment between computers; create it locally. The ignored `.venv/` folder must not be committed or included in a source distribution.

Private builder sources and generated installers are excluded from Git; the public source setup does not depend on them. If project requirements change, run `setup.bat` again to update the local environment. If setup fails, read the displayed error before trying again.

### Command-line alternative

From the repository root in PowerShell:

```powershell
py -3.12 -m venv .venv\smartgrid
.\.venv\smartgrid\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\smartgrid\Scripts\python.exe -m pip check
.\run.bat
```

If the Windows Python launcher is unavailable, use `python` instead of `py -3.12` only after confirming `python --version` reports Python 3.12. Use the local environment interpreter for all development commands. NumPy is pinned below the shape-assignment deprecation introduced in NumPy 2.5; VTK and the core geometry dependencies use the tested versions.

This is not a complete transitive dependency lock.

SmartGrid starts in a maximized, resizable window (not fullscreen). Mesh dependencies preload after viewer readiness; the first import may still wait. Startup and mesh loading stages are recorded in `smartgrid.log`. Optional exporters load on demand.

The `olp review details/` folder is **not required to build, install, launch, generate paths or export**. It is optional private development test data. Neither the GitHub source distribution nor the executable installer includes it.

The normal setup and installer compatibility checks run without it; no reference programs need to be downloaded or supplied by end users.

## Workflow

1. Open a workpiece. Choose up-axis and correct the automatically applied source unit only if necessary; source-unit correction rescales mesh coordinates.
2. Select a path mode and painting sides. Mesh Flow uses exclusion selection; the other modes use inclusion selection.
3. Set nominal pitch and standoff. Waypoint placement is automatic: Boundary Box uses endpoints, Adaptive retains directional-depth-critical knots, Conform retains surface-profile and normal-critical knots, and Mesh Flow uses fitted knots. No fixed waypoint field is needed. Standoff Custom still overrides saved settings. Before saving Robot Settings, manual standoff remains editable with a model loaded.
4. Choose CW or CCW sweep where supported, then generate the path. Inspect travel arrowheads, orientation markers, paint passes, connectors and validation findings. Regenerate after changing geometric settings.
5. Use the compact two-row Export ribbon (JSON, CSV, OLP and Mesh) or the Export menu. Export only for the appropriate downstream purpose and validate the actual controller, tool and workcell independently before execution.

## Path modes

For illustrated mode selection and practical steps, see the [user guide](USER_GUIDE.md#choose-a-mode). The following section describes implemented geometry.

| Mode | Implemented geometry | Standoff | Selection / direction |
|---|---|---|---|
| Boundary Box | Axis-aligned raster, actual step 0.85 × nominal pitch | Ignored; pinned to bounding-box face | Include / H or V |
| Adaptive | Visible-surface depth grid with inclination-compensated pitch | Regional directional offset | Include / H or V |
| Conform | Visible selected mesh-plane slice chains | Local-normal offset with bounded spray-axis recovery | Include / H or V |
| Mesh Flow | Exterior directional envelope, piecewise-linear fits, regional and global sequencing | Positive directional spray-axis offset; not nearest-surface distance | Exclude / automatic |

Mesh Flow needs no face selection: None generates on all eligible exterior sides; checked sides are excluded. All excluded prevents generation. Its lane count uses ceil(span/pitch) and centred lanes; Conform uses ceil(span/pitch) for cross-lane count.

Adaptive integrates a sampled cross-pass surface metric before placing centred lanes. Actual spacing depends on mode and extent. Pitch is not a calibrated spray footprint or overlap guarantee. Mesh Flow uses fitted knots instead of uniform waypoint resampling.

Adaptive starts with the two endpoints of each continuous spray interval and retains sampled knots when directional depth error would exceed max(1e-8 mm, min(0.5 mm, 5% of standoff)). Nonmonotonic intervals retain necessary source knots.

Conform similarly retains profile- and normal-critical knots. Internal mesh sampling remains independent of final robot targets. The reference retains endpoints, gaps and straight connector construction. Optional R5/R6 changes are subject to mode-specific checks; Conform retains regional entry/exit endpoints.

These are sampled approximations, not coating or robot-safety guarantees. The detailed implemented equations and limitations are in Help → Path Generation Formulas.

Mesh Flow uses shared geometry queries, regional ownership, pilot-lane direction selection, exterior linear fits and bounded connector recovery. Failed exterior checks, unresolved intersections or disconnected sequences reject the route rather than bypassing safety checks.

Rejected intervals may leave incomplete coverage. Connector recovery does not guarantee every workpiece will succeed.

### V7.1.3 R6 bounded adaptation

The reference uses eligible mesh-plane slices and local spray axes. The planner may adapt individual lanes, fit validated local TCP chords, remove redundantly supported short strokes and improve fixed-end sequencing. Unaccepted candidates retain the reference; rejected intervals may remain.

The directional exterior envelope and uniform raster family remain distinct from Conform.

The planner may improve support fits or try a bounded uniform shifted family in eligible fragmented regions.

Candidate quality, sampled coverage and existing geometry/export gates remain mandatory; otherwise retain the reference or report failure.

See [Algorithm reference](ALGORITHM_REFERENCE.md) for activation bounds, pitch constraints, candidate acceptance and fallback. R6 caches Conform pass scores and optimizes the shared incremental footprint broad phase; final comparison protects unrounded coverage and original hit samples.

The foundational equations in the Algorithm Reference describe the reference raster, not every accepted adapted lane. Existing baseline checks and export restrictions remain authoritative.

## Surface following and coverage

Adaptive uses the regional H × V grid, serpentine ordering and straight connector construction, with forward-facing region eligibility, whole-mesh first-hit ray checks and an open-shell selected-half restriction. Visible surface targets receive a regional directional standoff.

Local lane samples recover continuous eligible intervals without bridging known openings as spray passes.

The open-shell heuristic may exclude legitimate deep surfaces; exact curved-surface pitch and complete coverage are not guaranteed.

Adaptive uses g = min(2, sqrt(1 + ((m · s)/(m · n))²)), where m is the visible local normal, s the cross-pass direction and n the fixed regional spray axis.

It samples nine along-pass stations per strip, takes the maximum metric, and places centred lanes in integrated metric distance. Density is capped at twice nominal before integer rounding. Flat surfaces retain their original centred spacing.

This is sampled geometric compensation, not calibrated paint deposition. Conform retains mesh-plane intersections and stitching, applies the same named-side and first-visible filtering, and offsets along local slice normals. Geometry-based knots retain local position and normal accuracy.

Failed sampled standoff or target-ray checks recursively refine the chain and recover validated continuous subintervals; failed raw slice intervals receive bounded subdivision to recover valid portions, without relaxing the same checks. Invalid intervals remain excluded.

If the nominal local-normal TCP offset fails nearest-mesh standoff, Conform may try a bounded outward spray-axis correction away from the nearest obstruction (up to 15 degrees, also capped by the orientation-change setting).

The original eligible target is retained and all sampled standoff and target-visibility checks are repeated. The alternative is accepted only when all previously validated source intervals are preserved and extra source intervals are recovered.

Stored normals then represent actual spray axes, not necessarily exact triangle normals. Diagnostics distinguish rejected intervals, recovered chains, accepted offset corrections and duplicate slice edges. Clearance diagnostics distinguish spray segments and connector segments; flagged transfers are not silently accepted or rerouted.

Named-side ownership remains exclusive; identical full TCP/normal passes are deduplicated during multi-region assembly. Region ordering minimizes endpoint travel from the first selected region over subsequent region orders and traversal directions. The reference retains local frames and straight endpoint connectors.

The planner may alter internal passes and transfers only after candidate checks. Shorter transfers do not guarantee that every crossing or overlap is eliminated.

For Adaptive, Conform and Mesh Flow, Display → Show Coverage (below Show Connectors) shows sampled geometric footprint estimates. Open Help → Coverage Report for details. The generated route pitch is used as the assumed footprint width, not a calibrated spray footprint.

Green means covered, yellow partial, red missed and grey excluded or unselected.

The common Adaptive and Conform reference uses centroid-visible eligible faces and reports excluded/uncertain area separately.

Mesh Flow uses its generated regional ownership masks and nominal-offset target tracks; checked sides are exclusions.

Hidden candidate surfaces can remain in the denominator and the estimate does not check individual spray rays. Boundary Box coverage is not supported. These estimates do not establish coating thickness, full occlusion or robot safety.

Inspect actual spray and connector geometry.

## Robot Settings

Open the menu-bar Robot Settings action. There is one configuration, not multiple profiles.

| Category | Setting | Function |
|---|---|---|
| Motion | Spray speed (mm/s) | Generation metadata and OLP profile-speed option; nominal 450 mm/s for new settings; saved values retained |
| Motion | Max orientation change (degrees) | Within-pass geometric orientation warning threshold; also guides Conform knot selection |
| Motion | Approach speed (mm/s) | Saved only; not yet consumed by exporters |
| Standoff | Optimal standoff (mm) | Default ribbon offset, where applicable |
| Standoff | Minimum standoff (mm) | Lower saved-setting ribbon range |
| Standoff | Maximum standoff (mm) | Upper saved-setting ribbon range |
| Collision | Nozzle radius (mm) | Geometric collision/near-miss approximation |

Waypoint placement is automatic; legacy fixed waypoint fields are ignored when old profiles load and removed on the next save. Regenerate to apply changes to geometric settings. Save persists the active configuration and migrates legacy profiles with hidden values retained.

Cancel leaves the saved settings untouched. Minimum ≤ optimal ≤ maximum is required. Custom standoff overrides the saved range; a custom value is not a safety authorization. Example settings are not calibrated process recommendations.

Help → Robot Settings Help explains each field.

## View Settings

Open File → View Settings (immediately above Exit). The dialog is resizable and supports maximize/restore. Model & Environment and Mesh Display open expanded by default; the other four categories start collapsed. Expand or collapse each vertically stacked category:

| Category | Controls |
|---|---|
| Model & Environment | Background, mesh surface, bounding box, grid lines |
| Path & Connectors | Forward and reverse pass colours, connector colour, pass thickness |
| Direction & Orientation | Travel arrow colour, tool orientation marker colour, arrow thickness |
| Waypoints | Colour, size and Show waypoint markers (display only) |
| Face Selection | Selected and excluded face colours |
| Mesh Display | Solid, Solid + Edges, Wireframe |

Press F11 or choose Maximize Mesh View in the viewport context menu to enlarge the mesh workspace; repeat to restore the ribbon and status bar. Ctrl+Home fits the model. Camera controls remain accessible from the viewport.

Changes preview live. OK persists preferences, Cancel restores the previous preview, and Reset to defaults restores defaults for review. Marker colours are independent of path colours. Travel arrows indicate execution direction; orientation ticks indicate the geometric tool direction.

Grid OFF hides Conform reference/standoff planes and Adaptive reference/grid overlays. Show Connectors OFF hides connector lines and connector-only waypoint markers; paint waypoints remain subject to the waypoint setting. The compact ViewCube provides camera navigation; Home restores the isometric orientation.

Narrow projected face labels may be omitted; hover for identification. These controls do not modify trajectory data or validation. Help → View Settings Help describes the controls.

## Validation and limitations

Positive-standoff Adaptive and Conform use an additional continuous centreline/nozzle-radius check on spray and connector segments; invalid movements are flagged, not rerouted. Mesh Flow retains its existing geometric checks and fail-closed export validation.

Boundary Box and zero-standoff paths intentionally lie on nominal surfaces and retain their historical validation behavior.

Review flags and independently validate the physical robot cell before execution.

Within-pass orientation measurements include full frame rotation; they do not prove robot reachability or connector orientation safety.

Non-watertight meshes may make inside/outside classification indeterminate. Nozzle radius is a geometric approximation, not a full tool or swept-volume model.

Known open issues:
- Conform stores local frames and uses sampled standoff checks; rejected chains can leave coverage gaps. Neither surface-following mode proves robot reachability or full tool clearance.
- Approach speed is not integrated into current exporters.
- Global Mesh Flow OLP output is preview-only. No coating thickness, uniform deposition, joint limits, singularity, controller interpolation, fixture clearance or industrial safety certification is provided.

## Export formats

Full Pack ZIP bundles JSON, CSV, spray-only STL and permitted OLP outputs into folders, with manifest.json listing exported and blocked formats. Existing export gates still apply; global Mesh Flow OLP remains preview-only.

JSON and CSV provide neutral trajectory data; STL exports spray-only geometry: editable path cylinders (3 mm default diameter) and waypoint markers (6 mm default diameter) at TCP positions, without connectors or the workpiece.

Path and waypoints are exported together. Edit diameters in Export → STL Export Settings; saving settings persists the values. Export Mesh opens the file save dialog directly. Coincident positions share a marker.

STL is a triangulated visual representation, not editable curves or robot program data. OLP options include RoboDK CSV, Visual Components CSV, DELMIA APT, G-code, FANUC LS, ABB RAPID, Dürr TID/TIP and CAD DXF.

ABB, FANUC and Dürr native exports are reference-inspired engineering review templates, not commissioned robot programs. Do not execute unvalidated output on a robot.

### Native OLP review templates

- ABB RAPID: procedures for contiguous pass regions, quaternion targets and declared `speeddata` identifiers. TCP speed is in mm/s; other speeddata components use RAPID standard defaults, not measured robot limits. PaintL events, tool/work-object calibration, robot configuration and external axes require cell-specific review.
- FANUC LS: `/MN`, `/POS`, `/END`, consistent numbered positions and final gun-off line. `LAST_CYCLE_TIME` and `LAST_GUN_ON_TIME` contain geometric linear-travel estimates only, not measured controller statistics. The first/last synthetic joint moves are excluded from timing; actual trigger timing, blending and robot configuration are unverified.
- Dürr TID/TIP: paired point/trigger tables, region comments, closing robot deselection and motion commands; speed changes are emitted before the corresponding destination motion. Robot, tool, acceleration, velocity symbols, trigger frames and brush recipes must be resolved in the target cell.
- Native speed values are rounded from mm/min to whole mm/s; values rounding to zero are rejected. Empty, zero-length or explicitly spray-off passes cannot be exported as spray strokes. Region-ordinal preset/brush IDs are provisional placeholders, not actual paint recipes.
- Boundary Box regional normals use the generation up-axis in OLP geometry and native orientation outputs. The Euler representation preserves the existing XYZ convention; controller-specific orientation and reachability still require validation.
- Region boundaries retain existing execution order, including repeated visits to a region. The existing Mesh Flow export gate remains unchanged. STL alone excludes connectors; other trajectory outputs retain their existing connectors.
- The private reference folder is not needed for export or distribution. Reference programs guide formatting; their cell-specific signals, conveyor positions and calibration values are not copied.


### Neutral trajectory data

- CSV: `seq_id` is execution order; `Trigger` is ON for spray passes and OFF for connections. `X/Y/Z` are TCP coordinates in mm, `NX/NY/NZ` are outward normals (gun approach is their negative), and `TX/TY/TZ` are corrected tangents when available. `region` identifies the actual pass region, or the source pass region for a connection. Segment `length_mm` appears only on its first row.
- JSON: `execution_sequence` gives pass/connection order; `tcp_waypoints`, `normals` and optional `tangents` carry geometry. Use pass normals rather than the representative route normal for orientation. `spray_length_mm` and `connector_length_mm` sum the respective exported segment lengths; `total_length_mm` is their sum (complete exported travel, not the mode-dependent historical route length). Length totals use the exported segment precision of 0.001 mm.
- Spray speed: nominal fixed 450 mm/s (27,000 mm/min) when no Robot Settings are saved. Existing saved values remain authoritative for generation metadata and the profile-speed option. The OLP dialog uses mm/s; custom fixed speeds are editable. Optional Auto uses the existing curvature rule with a 400–500 mm/s range. This range is a proposed process setting, not a validated motion limit. The internal speed map remains in mm/min; ABB/FANUC/Dürr native spray speeds use whole mm/s; VC CSV, DELMIA APT and G-code use mm/min. Existing connector/rapid speeds are unchanged and require cell validation.
- Neutral CSV uses the generation-time paint speed in mm/min, with connector speeds blank; JSON records the generation speed as metadata. Regenerate after changing Robot Settings to refresh this snapshot. Per-export OLP overrides do not retroactively modify the neutral trajectory or settings. The direct CSV API can accept an explicit waypoint speed map. RoboDK curve CSV, STL and CAD DXF contain geometry only.
- Boundary Box ignores standoff; neutral exports use the generation up-axis to resolve each planar region normal when no per-waypoint normal is available. Direct API callers should supply `GenerationParams`. These files describe geometric trajectories, not validated robot programs. RoboDK GUI curve CSV contains six numeric XYZ/IJK columns only; the legacy seven-column direct API extension is for custom importers.

## Testing

```powershell
.\.venv\smartgrid\Scripts\python.exe -m compileall app
.\.venv\smartgrid\Scripts\python.exe -m pytest tests -q -rs -W error
```

With the authorized reference data present, the Windows strict regression run reported 331 passed, no failures, no skips and no warnings.

Without those files, the expected strict regression result for that baseline is 325 passed and six skipped (no failures or warnings); these skips are intentional and do not block installation or building the executable.

This is a recorded result, not a guarantee for a fresh installation. Six reference tests require the original authorized ABB `Exercise_2.mod`, FANUC `S1_100.LS` and Dürr `Aleta_Ptras` and `xpos_test` programs in the ignored local `olp review details/` folder.

They are skipped when the folder is absent. Do not commit client data or invent reference fixtures. Collapsed triangle distances are measured as edges or points without modifying the mesh. Run the full suite and manual UI checks after changes.

Manual verification should cover startup, model import, all four modes, robot settings, view settings, coverage, clearance and export. External reference and industrial validation remain separate requirements.

## Source structure

- `app/main_window.py`: application workflow, Help and export dispatch.
- `app/mesh/`: import, preprocessing and regions.
- `app/path/`: shared path generators, geometry, collision and orientation.
- `app/meshflow/`: directional raster, exterior connectors and validation.
- `app/robot/`: settings persistence and dialog.
- `app/ui/`: ribbon, viewer and display settings.
- `app/reference/` and `app/export/`: reference metrics and exporters.
- `tests/`: regression tests.

## Development priorities

Review controller-specific configuration and approach speed integration. Maintain regression coverage and dependency compatibility. Industrial cell validation remains outstanding. Track development checkpoints in Git.

## License

Apache-2.0 — © 2026 Saketha Krishna B S. Verify the intended LICENSE file before redistribution.

### Conform candidate diagnostics

Conform retains conservative regional visibility filtering and tries additional bounded alternative spray axes at failed offsets without widening surface eligibility. Candidate rejection counts alone do not trigger a modal warning; empty selected regions still warn.

The coverage report and console show candidate counts and unrecovered slice lengths (not uncovered area). Inspect estimated coverage and connector clearance independently. The common coverage reference remains conservative; no guarantee of complete exterior coverage or physical robot safety is implied.


## Recent Models

File → Recent Models lists up to 10 successfully displayed imports (including drag-and-drop). Up to five may be pinned; pinned entries stay above ordinary recents. Missing entries are disabled and can be removed.

Clear History removes pinned and unpinned history, not model files. Paths are stored in local Qt settings under `recent_models/v1/`, separate from robot and STL settings. Opening an entry uses the normal model import and up-axis workflow.

No mesh geometry is cached or preloaded by history.

## Factory physical-layout implementation

The Factory controller uses a fixed right-side Factory Setup panel with Arrange, Mount and Review tabs, a Pick Contact action and compact Show Stands/Show Floor checkboxes in the shared ribbon. The fixed 260 px sidebar and the Standard workspace are not replaced.

`Workspace` owns the layout configuration, lock, latest grid plan and revisioned review report. A workpiece holds an optional independent fixture, the original source-local contact face IDs, a contact point and its rigid matrix.

`PaintSettings.paint_mounting_face` remains per instance. The scene holds only actors and their visual state.

- [`layout.py`](../app/factory/layout.py): `grid_plan`, `group_bounds`, `propose_transforms`, `clearance_violations`. Computes variable-size cells, exact rotated mesh extrema cached by source object/rotation, and combined part/fixture footprints. Auto search is bounded above 256 instances. No implicit rotation or mesh mutation.
- [`mounting.py`](../app/factory/mounting.py): `select_patch`, `alignment`, `propose_mount`, `source_locator`, `nearest_source_triangle`. Bounded centre-priority directional candidate search with VTK point-visibility checks, fixed seed-plane region growth, area-weighted contact target projected to a source triangle, deterministic tangent alignment and contact-pivot transform. Separate box primitives and a convex triangulated transition head build a pedestal, dual-post stand or frame. Automatic pad sizing uses the existing footprint proof; dual-post/frame proposals use separate proven coplanar pads where possible and otherwise a shared central pad. The head and posts remain on the outward side of the inclined pad underside. These are not structural fixture designs.
- [`validation.py`](../app/factory/validation.py): `validate_layout`, `validate_model`, `contacts`, `enclosed_points`. Sweep-based group-envelope clearance; floor and contact-height checks; VTK all-contact triangle checks against the owning workpiece in a contact-centred frame and per-pad translated contact queries; convex-hull half-space penetration and closed-mesh containment samples. Every pad must remain on its nominal contact plane and pass the footprint proof. Coplanar pad-footprint coverage requires correctly oriented triangles, centre/corner containment and no exposed patch edge in the open pad footprint. Open/ambiguous cases are UNCERTAIN rather than certified clear. A per-review cache reuses only translation-equivalent own-fixture results for identical source/fixture identities, exact rotation and Z translation; every physical group retains a separate clearance check and model-specific findings. Geometry edits or cancellation invalidate the report.
- [`mount_search.py`](../app/factory/mount_search.py): `prepare_preview_mounts` restores the bounded B4 proposal path in a worker, replacing the experimental exhaustive pre-Apply fixture checking. One immutable fixture is reused per shared geometry and common spec within a batch; each old pose supplies its own contact anchor. No comprehensive `validate_model` call occurs on Apply.
- [`layout_ui.py`](../app/factory/layout_ui.py): non-modal `FactorySetupPanel`, mounting draft editor, shared dark-grey spin fields, individual path settings dialog and cancellable `MountWorker` / `ValidationWorker`. Only editing tabs are disabled during a job; the inline Cancel control stays enabled. No automatic mounting or review-result popup; explicit Show Details is available. Workers operate on copied instance records and immutable source geometry. Results are accepted only for the current workspace revision and selection. Cancellation is cooperative between native operations.

```mermaid
flowchart LR
 A[Immutable source mesh] --> B[Mount proposal]
 B --> C[Independent fixture]
 C --> D[Grid proposal]
 D --> E[Commit checked transforms]
 E --> F[Lock all positions]
 F --> G[Geometric review]
```

`Workspace.mount_models` remains a synchronous B4 preview API. GUI mounting instead commits the worker result with `commit_preview_mounts`, verifying revision, selected IDs, model identity, visibility and all candidate matrices before the first write. `configure_layout` computes and checks candidate matrices before committing.

A failed proposal does not overwrite valid workpiece transforms. A locked layout rejects direct transformation and mounting commands, and prevents importing until unlocked. The visibility controls and stand/floor toggles are not physical deletion operations.

Physical edits invalidate the review. `units.py` and `importer.py` explicitly normalize STL/OBJ source units once before preprocessing; STEP requests millimetre CAD output and is not scaled again. The shared loader retains the default Standard import behavior.

Normalized GUI imports enable physical operations without a separate confirmation dialog. Legacy unconfirmed instances remain preview-only. Physical gaps default to 300 mm in X/Y and the setup uses a fixed 1:1 target.

The original `compact_preview` remains for compatibility tests; the current controller calls `arrange_preview`.

`Workspace.global_settings` holds Factory-wide path defaults. Each workpiece owns a separate `PaintSettings` record plus an `individual_path` inheritance flag; global edits update only inheriting workpieces, while overrides and mounting eligibility remain independent. These settings are not trajectories.

The retained Plan D UI uses `FactoryController._edit_settings`, `_sync_path_controls` and `reset_selected_path`. Selected edits pass only the changed field to `Workspace.set_individual_path`; `Mixed` is a UI sentinel, not a stored value. Signal blockers prevent refresh from committing edits. `app/factory/d_export_ui.py` and `app/export/factory_adapter.py` capture current repository results after modal selection, preserve world-space routes and gaps, and permit JSON, CSV, STL, CAD DXF and Full Pack only. `app/project/store.py` and `actions.py` are internal foundations without project GUI integration. Existing generator, transfer and execution gates are unchanged.

World frame is Z-up. Mount height refers to the selected surface point. The default mounting configuration is bottom-first automatic selection, 800 mm contact height and a pedestal; these are editable geometric starting values, not factory calibration.

Generic supports require the selected outward normal to face downward within 75 degrees. A side-facing physical fixture, custom CAD fixture, certified load calculation, exact 3D clearance distance and complete robot collision model are outside this candidate.

See [Factory layout and mounting algorithms](ALGORITHM_REFERENCE.md#10-factory-layout-and-mounting) for equations and acceptance limits. `tests/test_factory_layout.py` adds numeric, state, VTK and static GUI-contract regressions; Windows integration and owner-reported automotive GUI checks passed for C2. Factory geometric paths are enabled; executable Factory export remains disabled.

### Adaptive mounting contact geometry

`app/factory/contact_geometry.py` supplies per-pose triangle bounds, first-hit contact queries, connected clipped height-field coverage proof and closed pad extrusion. `Part.contact_footprint` stores optional immutable per-pad proof parameters; `mount_search.prepare_preview_mounts` requests the fallback only when planar coverage is unproved.

`validation.validate_model` independently reconstructs and compares the conforming contact solid, keeps ordinary convex-part checks for bases/posts and retains open-mesh uncertainty. The existing scene consumes triangle geometry without modification. The worker performs bounded local fitting without full layout validation, reuses the result per shared source, and checks cancellation inside local geometry queries.

No new dependencies. Source meshes remain immutable. See the algorithm reference and `tests/test_factory_b52.py`. Native GUI and full Windows regression remain required.

### V7.2B5.3 — Rotation-aware mounting (historical)

- Spatially indexed triangle footprint queries with exact bounding-box filtering.
- Geometry-scaled candidate search, independent contact-column supports and obstruction screening in the transformed frame.
- Bounded alternative proposals; unsuccessful fitting retains the prior workspace configuration rather than committing a known unsuitable fixture.
- Existing final validation and open-shell uncertainty remain unchanged. Manual/custom configurations can be rejected if a clear fixture cannot be established.
- Targeted headless regression: 236 passed, including 14 new tests (500 index comparisons, 500 analytical contact-height comparisons, and 12 rotated cuboid configurations). Expected full Windows regression: 628. Native acceptance remains pending.
- Bounded search and geometric centrality are heuristics, not guarantees of optimal or mechanically stable fixtures.

### Earlier topology processing (historical baseline)

Automatic Mesh Repair in Factory Settings applies to subsequent imports. Exact-coordinate cleanup and component winding correction operate on an auxiliary containment representation. Original source files and contact, paint and interference triangles are retained.

Small inferred boundary caps are diagnostic only, not proof of a closed source solid. Closed oriented components are checked independently; detached fragments outside the reviewed fixture scope remain in surface checks. Large openings and ambiguous non-manifold geometry remain unresolved.

Global self-intersection is not exhaustively certified. Workpiece topology summaries and detailed review reports describe remaining defects and repair outcomes. Directional mounting uses bounded alternative contact seeds. Geometric review is not mechanical certification.

### V7.2B5.5 — Frozen correction algorithm (B-50–B-60)

This section supersedes the experimental B5.5 notes and the older adaptive-post sizing and preview-eligibility descriptions.

Original imported triangles and source files are immutable reference geometry.

The reconstructed display/containment representation is separate; original source triangle IDs continue to govern contact, paint and interference checks.

**Exact topology and component reconstruction (B-50, B-51, B-54, B-59).** After exact-coordinate welding, removal of duplicate/zero-area faces and winding correction, build the edge incidence graph. At an overloaded edge, remove adjacency through overloaded edges only for analysis: a split is accepted if the remaining two-face adjacency assigns every incident face to a sheet with exactly two incidences at each original overloaded edge, without new non-manifold incidence.

Independent corner fans are separated by duplicating vertex indices at exactly the same coordinates. Geometric touching remains unresolved, even after a successful connectivity split. For an unmatched directed edge a→b, trace a unique reversed boundary chain b→p1→…→a.

The chain is monotone along the original segment, has at most 64 segments, and its points are tested for exact collinearity using rational arithmetic on the binary source coordinates.

Replace the original triangle by a fan that partitions the same triangle; propagate its source-face ID to each new triangle.

Reject competing edits, any newly overloaded edge and any batch that fails to reduce open incidence. Near seams are diagnosed using mutually unique reversed edge pairs within min(0.05 mm, 0.0001 times source diagonal, 0.02 times either local edge length).

The radius is a conservative diagnostic heuristic; no approximate welding or source movement is performed. The existing small planar convex cap procedure remains diagnostic only; large, curved or ambiguous missing surfaces are not invented.

Exact closed, positively oriented candidates still require the existing geometric containment checks; global self-intersection is not exhaustively certified.

**Working representation (B-54, B-58, B-59).** A working mesh carries source-face provenance; negative IDs identify inferred closure triangles. Exact repaired geometry is displayed in Factory; inferred caps appear as separate orange, non-pickable display-only geometry.

The paint/contact/obstacle source remains the original normalized mesh.

No inferred cap enters painting, contact masks or definitive containment.

Automatic analysis distinguishes closed-solid candidates, open-surface candidates, mixed/partial geometry and ambiguity.

Optional declared representation (Auto, Open surface, Solid) is metadata, not permission to waive a check.

Automatic Mesh Repair applies to subsequent imports only.

**Balanced fixtures (B-52, B-53, B-55, B-56).** In the final transformed frame, rank complete feasible contact sets by normalized geometric-centre displacement, support spread, footprint and imbalance. The main post width is independent of pad size: W = max(15 mm, 0.12 min(Bx, By)) for automatic base dimensions; explicit dimensions retain their original semantics.

Adaptive pads use a 10 mm geometric floor. A square convex transition joins a smaller pad to the full-width post. The adapter height is tried at bounded multiples of max(5 mm, |W−P|/2).

Post, adapter and base are individually screened against original source triangles; only a complete connected support set is committed. Pair separation and base containment use the larger of pad and post footprints.

An independent review reconstructs/checks column dimensions, base connection, adapter shape and connectivity, non-overlap, pad proof and workpiece interference.

If an initially feasible automatic configuration has normalized centre offset above 0.20, bounded alternative anchors are compared and only an improved feasible result replaces it; a score at or below 0.12 may terminate that search.

Both values are ranking heuristics, not acceptance or mechanical safety thresholds. No feasible configuration is guaranteed for arbitrary meshes. Mixed workpieces retain independent geometry and final rigid rotations; arrangement includes all physical fixtures and locked hidden instances.

**Review and Phase C contract (B-57, B-60).** Findings carry structured codes. The report is grouped by workpiece, with expandable findings/components and full Copy Report. Only a locked review for the current workspace revision covering every workpiece is preview eligible.

VALID with no findings permits normal geometric preview eligibility. UNCERTAIN with exclusively explicit TOP-001 findings permits restricted geometric preview eligibility. Any contact, clearance, geometry-query, missing-fixture, stale-review or INVALID finding blocks preview. Text matching is used only for legacy diagnostic display, never authorization.

At the historical Phase B checkpoint (superseded by C2), Factory path generation and executable OLP export were not implemented; existing Standard gates remain unchanged. No structural, coating, reachability or physical robot certification is implied.


### Frozen Phase B verification and ownership

`boundary_repair.py` and `topology.py` own exact seam and connectivity reconstruction. `topology_report.py` preserves diagnostic provenance; `importer.py` passes the working representation to `scene.py`. `contact_geometry.py`, `mounting.py` and `mount_search.py` construct and rank provisional fixtures; `validation.py` independently reviews their assembly and original surface interference.

`workspace.py` owns locked-revision eligibility; `controller.py` and `layout_ui.py` present review groups. Inferred faces have negative provenance IDs and remain display-only. The original normalized source triangles are authoritative for painting and contact. Native Windows full strict regression: 711 passed in 17.23 s; targeted: 319 in 6.62 s.

See the [Phase C handover](PHASE_C_HANDOVER.md) for planned integration interfaces and acceptance gates. No existing generator, export gate or dependency is modified by this documentation closeout.

## Current Factory C2 integration

`generation_service.py` is shared by Standard and Factory; `c1_state.py`, `c2_snapshots.py`, `c2_routes.py`, `c2_gui.py` and `c22_transfers.py` own revision-bound jobs, results and transfers. Source-unit changes use `units.py`, `unit_detector.py`, `importer.py`, `controller.py`, `workspace.py` and `scene.py`. The complete selected batch is staged, then committed with rollback; old actors are hidden and made nonpickable before publication, with cleanup retry on failure. GUI signals are queued, and stale/cancelled results are rejected. Fixed-floor conflicts stay editable and cannot be approved; no unit-confidence confirmation gate remains. The 500 MB import benchmark is outstanding. See [C2 technical notes](C2_TECHNICAL.md) and [C2 closeout](C2_CLOSEOUT.md).


## Stabilization candidate

`app.standard_state` owns shared Standard route-key, worker-retirement and export predicates. `app.factory.region_edits` checks selection identity and applies explicit fields. `app.export.transactions` stages standalone files beside their destination and rolls back companion replacements on failure. Existing Factory C1/C2 authority is retained. See the state audit register for remaining architectural work.
