# State Machine Reference

## Animation lifecycle

```mermaid
flowchart LR
 A[Ready] --> B[Preparing] --> C[Playing]
 C --> D[Paused] --> C
 C --> E[Complete]
 D --> F[Exporting] --> D
```

Preparation is cancellable. Current route identity guards publication and playback. Stop restores normal presentation; invalidation discards stale prepared results.

Video export temporarily owns playback and streams deterministic frames. On success or cancellation, restore the earlier state when the route is still current.

[README](../README.md) · [Technical reference](TECHNICAL_REFERENCE.md) · [Algorithms](ALGORITHM_REFERENCE.md) · [Mathematics](MATHEMATICAL_REFERENCE.md) · [Phase C handover](PHASE_C_HANDOVER.md)

## Scope and terminology

This reference describes the accepted C2 baseline and retained Plan D UI/geometric-export integration, retaining historical Phase B diagrams where applicable.

State names in diagrams are conceptual unless the source defines an enum or an explicit value.

SmartGrid has cooperating state domains, not a single application-wide finite-state machine.

C1 revision state and C2 generation/transfer publication are implemented; later full-cell verification is pending.

## 1. Application and workspace lifecycle

Owner: `app/main_window.py`, `_switch_factory`, `_create_viewer`, `closeEvent`; `app/factory/controller.py`, `FactoryController.shutdown`.

```mermaid
stateDiagram-v2
    [*] --> Initializing
    Initializing --> Standard
    Standard --> Factory: idle and viewer ready
    Factory --> Standard: idle
    Standard --> Closing
    Factory --> Closing
    Closing --> [*]
```

The active workspace is represented by `_factory_active`. Factory UI and scene are created lazily. Switching is refused while Standard workers, detached workers, a progress timer or Factory operations are active, or the viewer is unavailable. The menu check state is restored on refusal. Standard and Factory data are retained independently.

Closing sets `_closing` and stops progress work. Factory shutdown sets `closing`, requests interruption, waits for import, mount and validation workers, and shuts down the scene. Native operations may not interrupt immediately. Late callbacks must respect lifecycle guards.

## 2. Standard workspace

Owner: `app/main_window.py`, `app/ui/ribbon.py`, `app/ui/viewer.py`.

### Model and selection

Conceptual states: empty, loading, loaded, load failed; selection empty, selected, cleared. `_load`, `_on_load_ready`, `_apply_loaded_model` and `_on_load_error` coordinate model and viewer readiness. A failed load can retain the previous model; route and selection state must not be inferred from model presence alone. Region handlers `_on_bbox_region_clicked` and `_on_region_shortcut` synchronize selection with the viewer.

### Path and diagnostic lifecycle

```mermaid
flowchart LR
    A[No route] --> B[Generating]
    B --> C[Route available]
    B --> D[Error]
    C --> E[Clear paths]
    E --> A
```

`_on_generate` dispatches Boundary Box, Adaptive, Conform or Mesh Flow. `_on_route_ready`, `_on_route_error` and `_clear_paths` control route storage and display. `_current_routes`, `_last_params`, `_worker` and `_prog_timer` represent distinct pieces of state. An error does not necessarily imply that no previous route exists.

Collision and normal processing have separate worker references (`_coll_worker`, `_norm_worker`). Clearing paths disconnects callbacks and retains running detached workers in `_zombie_workers`. `_coverage_result` and `_coverage_context` represent cached coverage; `_ensure_coverage` and `_show_coverage` manage calculation and display. Coverage visibility is not validation authority.

`Ribbon.set_model_loaded`, `set_generating`, `set_path_exists`, `set_select_mode` and mode-specific controls update UI availability. The active UI is not a proof of route freshness or export eligibility. A unified explicit stale-route state is not present in this baseline.

## 3. Factory workspace, import and geometry

Owner: `app/factory/workspace.py` (`Workspace`, `Workpiece`, `PaintSettings`), `app/factory/importer.py` (`ImportWorker`), `app/factory/controller.py`.

Workspace membership, active model, selected IDs, visibility and isolation are separate state domains. `activate`, `select`, `add`, `remove`, `clear`, `set_visible`, `isolate_many`, `restore_visibility` and `show_all` manage them. Isolation stores prior visibility. Hidden workpieces still belong to the physical workspace; unlocked preview arrangement uses visible models, while locked arrangement includes all models.

Import: idle → sequential load → topology analysis → instance creation → completion or per-source failure. `start_import` refuses a busy or locked workspace. `ImportWorker.run` validates format, converts units, analyzes topology, caches geometry and emits results. Cancellation is cooperative; earlier successful imports are not necessarily removed. `_loaded` rolls back additions from a failed instance-creation operation, and `_finished` refreshes arrangement and reports errors.

Normalized millimetre geometry is a physical prerequisite, but source-unit confidence or manual confirmation is not. Source-unit edits stage a complete selected batch, reject stale or cancelled results, publish geometry and actors transactionally, and invalidate review and routes. An infeasible fixed-floor correction remains an unlocked preview. `surface_intent` accepts AUTO, OPEN_SURFACE and SOLID via `set_surface_intent` when unlocked. These are declarations, not automatic proof. Topology classification is derived from the analysis report. Original source triangles remain authoritative for paint/contact/interference; reconstructed display geometry retains provenance and inferred closure faces are display-only.

## 4. Arrangement and mounting

Owners: `Workspace`, `FactoryController`, `app/factory/layout_ui.py` (`FactorySetupPanel`, `MountWorker`).

```mermaid
stateDiagram-v2
    [*] --> Unlocked
    Unlocked --> Provisional: successful mount commit
    Provisional --> Unlocked: remove fixture
    Provisional --> Locked: lock arrangement
    Locked --> Unlocked: unlock
```

The diagram shows a typical sequence, not a restriction that locking requires fixtures. Eligibility independently requires fixtures for every workpiece. A fixture is provisional until review; fixture existence alone proves no geometric clearance or load capacity.

Arrangement changes commit immediately; Reset restores defaults. Mount edits are drafts until Mount Selected or Mount All executes. Review checks committed geometry rather than executing unused drafts. Contact picking has a separate armed/cancel/triangle-selected lifecycle (`pick_mount`, `cancel_mount_pick`, `mount_triangle`).

`apply_mount` starts a worker with a snapshot of model IDs, selection, configuration and revision. `_mount_received` rejects interrupted or closing operations. `_mount_finished` commits only successful, non-cancelled results. `commit_preview_mounts` additionally checks lock, workspace revision, model identities, selection, geometry identity, visibility and individual revisions before writing. Failed or cancelled search retains the previous configuration.

`configure_layout` validates units and proposed transforms; `set_transform` refuses locked transforms and mounted rotation/elevation edits. Use Mount for the latter. `_commit_transform` invalidates review and advances both revisions. Unmounting requires unlock and also invalidates review.

## 5. Geometric review and eligibility

Owner: `app/factory/validation.py` (`Status`, `Finding`, `Report`, `validate_layout`, `preview_eligibility`); `Workspace.preview_eligibility`.

```mermaid
flowchart TD
    A[Unchecked] --> B[Review worker]
    B --> C[VALID]
    B --> D[UNCERTAIN]
    B --> E[INVALID]
    B --> A[Cancelled or invalidated]
```

`NOT_CHECKED`, `VALID`, `UNCERTAIN`, `INVALID` are explicit status values. `start_validation` requires a locked, nonempty, idle workspace and invalidates old review before starting. `_validation_result` accepts current-revision results only, while `_validation_finished` invalidates cancelled review.

Preview eligibility requires all workpieces, normalized geometry, fixtures, a locked layout, matching revision and a review covering the expected IDs. VALID with no findings permits geometric preview. UNCERTAIN with only UNCERTAIN `TOP-001` findings permits restricted preview; other uncertainty, INVALID, unchecked or stale review blocks it. Neither result authorizes executable export. C2 provides Factory geometric path generation; executable Factory export is unavailable.

## 6. Revisions and settings

`Workspace.revision` and `Workpiece.revision` are current counters, not dedicated physical/path/trajectory enum states. Physical edits invalidate the layout review. `set_global_path` updates inheriting models; `set_individual_path` changes inheritance and effective settings; `_set_path` increments a workpiece revision when values change without invalidating physical review. Factory path modes are Adaptive, Conform and Mesh Flow. The Global/Selected scope is UI state; refresh does not commit parameter changes. Selected edits update only the explicitly changed field. Reset to Global removes the selected override. Busy-state guards prevent edits during generation. Current-route identity, transfer identity and physical-review eligibility remain prerequisites for Factory geometric export. Project GUI persistence and undo are not integrated.

Visibility changes invalidate unlocked review but are not physical exclusion from locked review. Selection, labels and camera are not a substitute for immutable geometry identity. The current mount commit also checks workpiece snapshots, not just the workspace counter.

## 7. Worker, process and export domains

Workers: `MainWindow` and `FactoryController`; `ImportWorker`, `MountWorker`, `ValidationWorker`. Conceptual lifecycle is created → running → completion/failure or interruption requested → finished → disposed. Interruption is not immediate cancellation. Factory `busy` derives from import/unit-change, validation, mount or C2 generation worker references. Standard uses multiple worker references and a timer. Each callback must respect its own ownership and shutdown rules.

Process: `app/path/path_model.py` defines `MotionSegmentKind`, `ProcessState`, `ValidationStatus` and route reports. `app/meshflow/process_state_planner.py:apply_process_states` explicitly sets paint passes ON and non-paint connectors OFF; it rejects a connector tagged PAINT. This is Mesh Flow logic, not a claim that every Standard route uses identical process semantics.

Export: `app/main_window.py` export handlers and `app/meshflow/export_gate.py:enforce_export_gate`. Mesh Flow distinguishes robot-executable formats from geometry-only CAD DXF. The gate checks route validation and verified tool-axis convention for executable formats. The caller may impose stricter preview-only policy. UI enablement, route presence, geometry-only output and executable authorization are distinct. Existing gates remain unchanged.

## 8. Other UI and persistent state domains

`app/ui/viewer.py` and `app/ui/view_cube.py` own display actors, camera orientation, fit, picking and visibility. `app/factory/scene.py` owns separate Factory display actors and fixture/floor visibility. Scene visibility must not imply physical removal.

`app/recent_models.py` and `app/ui/recent_models_menu.py` manage recent and pinned model history; `app/robot/robot_profile.py` owns saved and active robot profiles. `app/reference/reference_model.py` and the ABB, Fanuc and Dürr parsers represent reference motion/process state read-only. These are data and UI state domains, not proof of complete controller simulation.

## 9. Implemented C1/C2 route lifecycle and remaining C3 scope

C1 defines explicit per-workpiece route states EMPTY, GENERATING, READY, STALE, FAILED and CANCELLED, with independently tracked trajectory state.

C2 stores immutable input snapshots, operation identity and revision tokens and checks current input identity before publication.

Do not use visibility as a physical collision exclusion.

```mermaid
flowchart LR
    A[Physical snapshot] --> D[Individual route snapshot]
    B[Path settings] --> D
    D --> E[Combined trajectory]
    C[Sequence and transfer settings] --> E
    E --> F[Independent validation]
```

Separate physical, path-configuration and trajectory revision domains.

Physical edits invalidate affected routes and combined trajectory; path edits invalidate affected routes and combined trajectory without needlessly remounting; sequence/transfer edits invalidate combined trajectory.

Preserve independent source meshes and source face provenance.

Exclude inferred caps from painting.

Transfers are explicitly gun-OFF and require scene-wide geometric checks; failure to find a permitted transfer must block a complete combined route.

Test stale results, duplicate and cancelled callbacks, failure retention, hidden obstacle inclusion, locked layout edits, draft guards, process transitions, review eligibility, shutdown and export denial.

These are regression requirements; C2 Windows and owner functional acceptance are recorded in the closeout.

C3 full-cell verification remains pending.

## 10. Audit limitations

This inventory is a source-derived engineering map of major state domains, not an exhaustive formal reachability proof of every Qt signal or library-internal state.

It does not certify robot reachability, coating, collision-free physical execution or fixture loads.

Native visual acceptance remains separate from automated tests.

No state-machine refactoring is included in this closeout.


## Standard export guard candidate

See [state audit register](STATE_AUDIT_REGISTER.md). The generation key captures model identity, mode, regions, pitch, standoff, relevant direction and robot profile. Export checks worker ownership and generation identity before and after modal dialogs. Failed clearance blocks motion export. Factory region edits check selection revisions and preserve unrelated fields. Native acceptance remains pending.


## Stabilization candidate transitions

Capture generation identity before starting work.

Retain retired workers until their native thread has stopped.

Reject queued results from a superseded worker.

Route input changes invalidate authorization.

Shutdown requests cancel work and defer teardown until all known workers stop.

Factory edit and export dialogs check captured identity before applying changes.

These guards are not an exhaustive formal state machine.


---

## V7.5 documentation audit annotation — 24 December 2026

Current readiness and review-freshness requirements supplement historical state-machine diagrams; failure paths must not silently mutate committed Factory workspace state.

**Evidence and limits:** Based on the uploaded local source snapshot, not a fresh Windows runtime execution. Historical version references elsewhere in this document are retained as history. The final hidden-bug audit, local working-tree comparison, commit and push remain pending.
