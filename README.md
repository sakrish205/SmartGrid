<p align="center">
  <img src="app/ui/icons/logo.png" height="135" alt="SmartGrid logo">
</p>

<h1 align="center">SmartGrid</h1>
<p align="center"><strong>From surface geometry to spray-ready planning.</strong></p>
<p align="center">Python 3.12 · Windows · Offline desktop application</p>

<p align="center">
  <a href="#get-started">Get started</a> ·
  <a href="#factory-mode--from-multiple-parts-to-a-cell-preview">Factory Mode</a> ·
  <a href="#how-it-works">Workflow</a> ·
  <a href="#take-your-path-further">Exports</a> ·
  <a href="docs/USER_GUIDE.md">User guide</a> ·
  <a href="docs/FACTORY_GUIDE.md">Factory guide</a> ·
  <a href="docs/TECHNICAL_REFERENCE.md">Technical reference</a> ·
  <a href="docs/ALGORITHM_REFERENCE.md">Algorithm reference</a> ·
  <a href="docs/MATHEMATICAL_REFERENCE.md">Mathematical reference</a> ·
  <a href="docs/STATE_MACHINE_REFERENCE.md">State machine reference</a> ·
  <a href="docs/RELEASE_HISTORY.md">Release history</a> ·
  <a href="docs/PHASE_C_HANDOVER.md">Factory roadmap</a>
</p>

---

Programming a paint path by hand takes time. SmartGrid helps turn a 3D workpiece into a geometric spray trajectory that you can inspect, refine and take into your offline programming workflow.

- Import **STL, OBJ or STEP** models.
- Choose a path strategy, pitch and standoff.
- Inspect spray passes, waypoints, orientation and estimated coverage in 3D.
- Export reference geometry or robot program templates.

Everything runs locally after setup. No cloud service is required.

## Animation and video demonstration

**Current development version:** V7.4B.0-preview.8.3.

Watch the spray gun follow the generated path and progressively colour the original surface green. Open the bottom animation chevron or press Ctrl+Shift+A; Space toggles active playback.

```mermaid
flowchart LR
 A[Import] --> B[Configure] --> C[Generate] --> D[Animate] --> E[Export]
```

Standard previews a single workpiece. Factory previews selected or all ready workpieces, local connectors and checked blue inter-workpiece transfers.

Export MP4 from Current View with live painting, visible mounts and platforms. Choose resolution, FPS and playback speed. FFmpeg is required; higher output resolutions may be upscaled.

[Animation and MP4 guide](docs/V74_ANIMATION_GUIDE.md) · [Release history](docs/RELEASE_HISTORY.md)

Animation is a geometric illustration, independent of official coverage and robot export qualification.

**Two workspaces, one planning engine.** Standard handles a single workpiece; Factory handles independent models, virtual mounting, multi-workpiece path previews and geometric transfers. Factory executable output remains unavailable.

## Table of Contents

[Architecture](#architecture) · [Repository Structure](#repository-structure) · [Get started](#get-started) · [Factory](#factory-mode--from-multiple-parts-to-a-cell-preview) · [Path modes](#four-ways-to-follow-a-surface) · [Exports](#take-your-path-further) · [Development Notes](#development-notes) · [Known Issues and Limitations](#known-issues-and-limitations)

## Architecture

The Windows desktop application uses PySide6 for controls and PyVista/VTK for visualization.

NumPy, SciPy, Trimesh and Gmsh provide numerical geometry and CAD import.

Standard and Factory own independent workspace state; both reuse the existing planning service.

Qt workers perform expensive operations and publish results to the GUI.

Factory uses revision-based route and transfer identities; Standard export guards compare generation inputs and reject conflicting operations.

```mermaid
flowchart LR
    UI[Qt main window] -->|owns| S[Standard workspace]
    UI -->|owns| F[Factory workspace]
    S -->|requests| G[Shared generation service]
    F -->|requests| G
    G -->|returns| R[Routes and coverage]
    R -->|renders| V[VTK viewer]
    R -->|checks| E[Export guards and writers]
```

```mermaid
flowchart LR
    I[Geometry and settings] -->|capture| J[Generation job]
    J -->|publish| R[Route results]
    R -->|validate| E[Eligible export]
    I -->|changes invalidate| E
```

## Repository Structure

```text
app/
  mesh/        Import, units and preprocessing
  path/        Shared generators, route models and coverage
  meshflow/    Global planning and export gates
  factory/     Workpieces, fixtures, scheduling and transfers
  export/      Neutral, geometry and OLP writers
  project/     Experimental storage and action core
  robot/       Local robot settings
  reference/   Reference-program parsing
  ui/          Ribbon, dialogs and viewers
  main_window.py
  standard_state.py
 tests/        Automated regression suite
 docs/         User and engineering references
```

## Dependencies and Integration

No external service, API server, message broker or cloud account is required at runtime. Input files and export destinations are local. CAD and OLP applications are independent consumers of exported files; SmartGrid does not control a physical robot.

## API Documentation

There are no HTTP endpoints. The primary internal interfaces are Python functions and Qt signals, not a supported public SDK.

| Interface | Role |
|---|---|
| `app/path/generation_service.py` | Shared Adaptive, Conform and Mesh Flow orchestration |
| `app/factory/workspace.py` | Workpiece identity, settings and placement |
| `app/meshflow/export_gate.py` | Motion export authorization |
| `app/export/full_pack.py` | Transactional Standard archive publication |
| `app/export/factory_adapter.py` | Factory geometric export adapter |

## Get started

1. Install 64-bit [Python 3.12](https://www.python.org/downloads/).
2. Clone or extract SmartGrid.
3. Run `setup.bat` once to install the pinned dependencies.
4. Launch with `run.bat`.

Already opened a model before? **File → Recent Models** brings it back without browsing folders again. Pin frequently used parts, remove missing files or clear the history whenever you want.

<details>
<summary>Manual PowerShell setup</summary>

```powershell
py -3.12 -m venv .venv\smartgrid
.\.venv\smartgrid\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\smartgrid\Scripts\python.exe -m pip check
.\run.bat
```

The virtual environment stays local. Run setup again when requirements change. Internet access is needed for dependency installation, not regular use.
</details>

## Choose your workspace

**Standard Mode** opens by default: prepare one model, generate a path, inspect coverage and export through the existing validation gates.

## Factory Mode — from multiple parts to a cell preview

Factory is the independent multi-workpiece workspace.

Press **Ctrl+M** to switch between Standard and Factory without discarding either workspace.

Each instance has its own geometry identity, pose, virtual fixture, paint settings and coverage result.

Repeated instances can share immutable source geometry without sharing placement or overrides.

```mermaid
flowchart LR
 A[Import and auto units] --> B[Arrange] --> C[Mount] --> D[Lock and review]
 style A fill:#e0f2fe,stroke:#0284c7,color:#172554
 style D fill:#e0f2fe,stroke:#0284c7,color:#172554
```

### Set up the physical layout

**Import.** Open STL, OBJ or STEP/STP, choose quantities and up-axis. Units are detected or estimated and applied immediately. Select one or several mesh workpieces in the Workpieces manager to correct Source Units in the ribbon. No unit confirmation is required. Hover over the control to inspect evidence and physical dimensions. STEP retains its embedded CAD scale. Changing mm to cm multiplies the selected geometry dimensions by ten, not the pitch, standoff, gaps or stand height. Unlock and remove stands before physical rescaling.

**Arrange.** Automatic packs mixed sizes; Custom starts with a chosen column count and X/Y gaps, then allows grid-snapped surface dragging and 45° rotation using the blue ring or handles. Arrangement edits commit immediately, without Apply. Invalid placements revert on release. A mounted body and its stand move together. Local adjustment preserves unaffected poses where feasible; a large unit correction may rebuild an automatic grid. Fixed Floor dimensions remain fixed: an oversized corrected model remains visible in the editable preview, but the layout must be corrected before locking. The Source Units tooltip and status bar report failures.

**Mount.** Use Factory Setup → Mount to choose a contact face or Pick Contact, a Pedestal, Dual post or Frame, height, orientation and optional stand dimensions. Mount Selected performs one background calculation; Mount All is also available. These are provisional geometric fixtures, not load-rated supports. Mesh repair preserves source triangles and provenance; orange inferred closures are display-only and cannot be painted or picked for contact.

**Review.** Lock & Validate freezes all physical instances, including hidden ones, and performs the geometric fixture/layout review. Use Show Details and Copy Report. VALID permits normal preview eligibility; topology-only UNCERTAIN (TOP-001) may permit restricted preview. Other uncertainty, INVALID, NOT_CHECKED and stale review block generation. Unlock to make physical edits, then validate again.

### Generate and inspect the workpiece paths

```mermaid
flowchart LR
 A[Current eligible review] --> B[Generate workpiece paths] --> C[Gun-OFF transfers] --> D[Inspect coverage and gaps]
 style B fill:#ecfdf5,stroke:#059669,color:#064e3b
 style D fill:#ecfdf5,stroke:#059669,color:#064e3b
```

Choose Adaptive, Conform or Mesh Flow.

Pitch and standoff are in mm.

Choose **Global** to edit inheriting workpieces and future imports, or select one or more workpieces and choose **Selected** to edit mode, pitch or standoff directly in the ribbon.

Differing values display **Mixed**; changing one field preserves the other settings. **Reset to Global** restores inheritance for the selected workpieces.

Use Paint Regions / Direction for region, direction and sweep settings.

Select positive paint regions or Automatic for all eligible directions; Standard Mesh Flow retains its own exclusion convention.

Generate Selected or Generate All runs the shared Standard generation service sequentially in the background.

Each accepted result appears in its mounted coordinates before the next workpiece is generated.

Identical local inputs may reuse a batch-local result; each pose remains independent.

Blue Connections include routed gun-OFF inter-workpiece travel when a bounded geometric check succeeds.

Hidden physical workpieces, stands and floor remain obstacles.

Missing or unverified transfers are reported as gaps, never invented straight links.

Direction arrows and Coverage can be toggled; Coverage Report shows individual and area-weighted aggregate estimates, known travel lengths and unresolved pairs.

Coverage excludes connectors and is not a coating-thickness prediction.

### Export the Factory preview

Factory exports JSON, CSV, spray-only STL and CAD DXF in world coordinates.

Choose Active, Selected or All workpieces and, for multiple models, Combined or Separate files.

Full Pack includes the eligible geometric formats and a manifest recording blocked formats and discontinuities.

Native robot and simulation formats remain blocked.

STL contains painting path and waypoint geometry, not the workpiece or connectors.

Full workspace project import/export (`.sgproj`), Save/Open, AutoSave, and Ctrl+Z are not available in this preview. The storage and action modules are internal foundations only; the later Preview 2 implementation was rolled back.

### Manage the workspace

The Workpieces and Factory Setup sidebars can be resized, collapsed and scrolled; F11 maximizes/restores the viewport.

Ctrl+click toggles a selection and Shift+click selects a list range.

The right-click menu groups Visibility, Geometry Type, Path Settings, Mounting and View commands.

Fit Selected, Show/Hide and Isolate/Restore support inspection without deleting physical obstacles.

Removing the last workpiece unlocks the workspace.

Layout settings and independent workpiece overrides are retained where applicable.

**Safety boundary:** Factory output is a geometric preview only. Fixture review and bounded transfer checks do not certify the complete cell, full robot/tool swept volume, reachability, joint limits, mechanical load capacity, spray timing or coating quality. Executable Factory export remains unavailable. Standard retains its existing export gates.

[Factory operating guide](docs/FACTORY_GUIDE.md) · [Generation algorithms](docs/C2_ALGORITHM.md) · [Transfer planning](docs/C22_TRANSFERS.md) · [C2 closeout and acceptance](docs/C2_CLOSEOUT.md)

## How it works

### 01 · Prepare the part

```mermaid
flowchart LR
    A[Import model] --> B[Choose axis / auto units] --> C[Choose mode & sides]
    style A fill:#e0f2fe,stroke:#0284c7,color:#172554
    style C fill:#e0f2fe,stroke:#0284c7,color:#172554
```

Choose the up-axis, then check Parameters → Unit in the ribbon.

Import is automatic and non-modal for units.

Correct the automatically applied unit if needed; changing this unit rescales the loaded geometry.

Spray width and standoff stay in millimetres.

Hover over Unit for physical dimensions and evidence.

Select the relevant sides for your chosen mode.

### 02 · Build the path

```mermaid
flowchart LR
    A[Pitch & standoff] --> B[Generate passes] --> C[Inspect waypoints]
    style A fill:#ecfdf5,stroke:#059669,color:#064e3b
    style C fill:#ecfdf5,stroke:#059669,color:#064e3b
```

Adjust the process geometry and regenerate as needed. Inspect travel direction and tool orientation alongside the path.

### 03 · Review and export

```mermaid
flowchart LR
    A[Review coverage & clearance] --> B[Export] --> C[Validate in target OLP]
    style A fill:#fff7ed,stroke:#ea580c,color:#7c2d12
    style C fill:#fff7ed,stroke:#ea580c,color:#7c2d12
```

Resolve findings before export. Validate the output against the actual robot cell before execution.

## Four ways to follow a surface

### Boundary Box — A quick planar reference

<img align="right" src="docs/images/boundary-box.svg" width="220" alt="Boundary Box conceptual geometry">

Axis-aligned passes on a bounding-box face; lane step is 0.85 × nominal pitch.

- **Choose it for:** a quick planar reference.
- **Controls:** Includes checked sides; H/V direction. Ignores standoff.
- **Watch for:** Does not follow the mesh; coverage display unavailable.

<br clear="both">

### Adaptive — Follow visible depth without changing the regional spray axis

<img align="right" src="docs/images/adaptive.svg" width="220" alt="Adaptive conceptual geometry">

Samples first-visible surfaces and adjusts cross-pass spacing for inclination, with density capped before rounding.

- **Choose it for:** follow visible depth without changing the regional spray axis.
- **Controls:** Includes checked sides; H/V direction. Regional directional standoff.
- **Watch for:** Deep or hidden surfaces can be excluded; spacing and clearance are sampled approximations.

<br clear="both">

### Conform — Follow changing surface shape and tool orientation

<img align="right" src="docs/images/conform.svg" width="220" alt="Conform conceptual geometry">

The reference uses eligible mesh-plane slices and local spray axes. The planner may adapt individual lanes, fit validated local TCP chords, remove redundantly supported short strokes and improve fixed-end sequencing. Unaccepted candidates retain the reference; rejected intervals may remain.

- **Choose it for:** follow changing surface shape and tool orientation.
- **Controls:** Includes checked sides; H/V direction. Local-normal offset, subject to bounded correction.
- **Watch for:** Rejected intervals can leave gaps; local orientation does not establish robot reachability.

<br clear="both">

### Mesh Flow — Plan across the exterior

<img align="right" src="docs/images/mesh-flow.svg" width="220" alt="Mesh Flow conceptual geometry">

The directional exterior envelope and uniform raster family remain distinct from Conform.

The planner may improve support fits or try a bounded uniform shifted family in eligible fragmented regions.

Candidate quality, sampled coverage and existing geometry/export gates remain mandatory; otherwise retain the reference or report failure.

- **Choose it for:** plan across the exterior.
- **Controls:** Excludes checked sides; none selected means all eligible sides. Positive directional standoff required.
- **Watch for:** Directional offset is not nearest-surface distance. Failed validation can reject routes; global OLP remains preview-only.

<br clear="both">

Explore the [illustrated mode guide](docs/USER_GUIDE.md#choose-a-mode) for the step-by-step logic and selection rules.

### See what the path is doing

- 🟩 Green — covered
- 🟨 Yellow — partial
- 🟥 Red — missed
- Grey — excluded or unselected

Coverage is a sampled geometric estimate, not measured paint thickness. Boundary Box does not support the coverage display. Clearance checks approximate the nozzle rather than the full robot/tool swept volume.

The original raster pattern remains the reference for both independent surface planners; read the [implemented algorithms](docs/ALGORITHM_REFERENCE.md) for the bounded candidate checks and fallback.

Grid OFF hides Conform reference/standoff planes and Adaptive reference/grid overlays. Show Connectors OFF hides connector lines and connector-only waypoint markers; paint waypoints remain subject to the waypoint setting. The compact ViewCube provides camera navigation; Home restores the isometric orientation.

Narrow projected face labels may be omitted; hover for identification.

## Make it yours

- **Robot Settings:** spray speed, orientation threshold, standoff and nozzle radius. Approach speed is saved but not yet consumed by exporters.
- **File → View Settings:** colours, waypoint size, mesh display and direction markers.
- **File → Recent Models:** local history of 10 models, with up to five pinned. Missing files are disabled; clearing history does not delete files.
- **F11:** maximize the mesh view. **Ctrl+Home:** fit the model.

## Take your path further

| Output | Formats |
| --- | --- |
| Neutral trajectory | JSON, CSV |
| Reference geometry | STL, RoboDK curve CSV, CAD DXF |
| OLP motion | Visual Components CSV, DELMIA APT, G-code |
| Native review templates | ABB RAPID, FANUC LS, Dürr TID/TIP |

Global Mesh Flow OLP output remains preview-only. Native exports are engineering review templates, not commissioned programs.

### Full Pack ZIP

Full Pack ZIP bundles JSON, CSV, spray-only STL and permitted OLP outputs into folders, with manifest.json listing exported and blocked formats. Existing export gates still apply; global Mesh Flow OLP remains preview-only.

### STL: a clean visual reference

**Export Mesh** goes straight to the save dialog. The exported STL contains spray paths and waypoint markers together, with no connectors or workpiece geometry.

Edit the two diameters in **Export → STL Export Settings**:

- Path: **3 mm** default
- Waypoints: **6 mm** default

Your settings are remembered. Coincident waypoint positions share a marker. STL contains triangulated geometry, not robot instructions.

### Spray speed

Use the saved profile, a fixed custom speed or opt-in curvature-based Auto (400–500 mm/s).

New profiles use a nominal 450 mm/s default; existing saved values are retained.

Auto is a geometric estimate, not a validated motion limit.

Neutral exports preserve generation-time metadata; OLP overrides are separate.

## Development Notes

### Built with care, tested in stages

The retained Plan D preview passed **959/959 strict Windows tests** after rollback (47.39 s). The owner accepted all ten subsequent UI checks. The published UI baseline passed 960 strict Windows tests in 65.28 seconds. The state-audit candidate requires a new native regression run. See [release history](docs/RELEASE_HISTORY.md#plan-d-retained-preview) for the evidence and publication gate. The 500 MB import benchmark remains outstanding.

These are geometric development results, not a safety certification. See the [release history](docs/RELEASE_HISTORY.md) for evidence and limitations. The counts below are historical.

```text
V6 recorded regression checkpoints
Combined exports  ██████████████████████████████  331
Spray speed       ███████████████████████████████ 341
STL refinement    ████████████████████████████████ 349
V6 final          █████████████████████████████████ 357
```

**V6 final baseline: 357 passed · 0 failures · 0 reported test warnings.** Recorded on commit `edf6fae` with `tests/ -W error` in 27.67 s. Earlier checkpoints show test counts, not speed. This is historical evidence, not a test result for this documentation patch.

```powershell
.\.venv\smartgrid\Scripts\python.exe -m pip check
.\.venv\smartgrid\Scripts\python.exe -B -m pytest tests -q -rs --strict-markers --strict-config -p no:cacheprovider
```

Use `tests/` explicitly to avoid collecting archived backup tests. Optional private reference data is not needed to run SmartGrid and must not be committed.

## Known Issues and Limitations

See the [state audit register](docs/STATE_AUDIT_REGISTER.md) for candidate corrections and outstanding verification. Complete project restoration is deferred.

### Know the limits

SmartGrid is a geometric planning tool, not a certified robot controller.

Coverage, nozzle clearance and orientation checks do not establish reachability, joint limits, fixture clearance, coating thickness or safe controller motion.

Actual spray trigger timing, external OLP import and physical robot execution require independent validation.

Never execute unvalidated robot output.

## Additional Documentation

[User guide](docs/USER_GUIDE.md) · [Factory guide](docs/FACTORY_GUIDE.md) · [State machine reference](docs/STATE_MACHINE_REFERENCE.md) · [Algorithm reference](docs/ALGORITHM_REFERENCE.md) · [Release history](docs/RELEASE_HISTORY.md)

### Under the hood

Python · PySide6 · PyVista/VTK · NumPy/SciPy · Trimesh · Gmsh

Explore the [technical reference](docs/TECHNICAL_REFERENCE.md) for algorithms, settings, format conventions and development notes.

---

Apache-2.0 — © 2026 Saketha Krishna B S. Verify the intended license file before redistribution.


Stabilization candidate: shared route identity and export checks, deferred worker retirement, explicit Factory field edits and staged file writes. The local targeted suite recorded 333 passes, one skip and four deselections; full Windows acceptance and independent CAD/OLP qualification remain required. See [audit register](docs/STATE_AUDIT_REGISTER.md).


---

## V7.5 documentation audit annotation — 24 December 2026

The four path modes remain Boundary Box, Face Grid Adaptive, Face Grid Conform and Mesh Flow. V7.5 development includes Factory mounting preparation, position-only Force Lock, strict readiness, multi-region work and computational improvements. MeshFlow style variations remain planned, not delivered.

**Evidence and limits:** Based on the uploaded local source snapshot, not a fresh Windows runtime execution. Historical version references elsewhere in this document are retained as history. The final hidden-bug audit, local working-tree comparison, commit and push remain pending.
