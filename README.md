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
  <a href="docs/FACTORY_ROADMAP.md">Factory roadmap</a>
</p>

---

SmartGrid converts 3D surface geometry into inspectable spray paths for offline programming. Compare path strategies, prepare virtual fixtures and review geometric coverage before exporting.

Start with **Standard Mode** for one model. Move to **Factory Mode** for multiple workpieces. Both use shared geometric planning.

## How it works

Start with geometry, choose a workspace and prepare the surfaces to be painted. Both workspaces use the same geometric planning principles, but Factory adds layout and fixture review.

```mermaid
flowchart LR
 A[Import geometry] --> B{Workspace}
 B --> C[Standard: one part]
 B --> D[Factory: arrange and mount]
 C --> E[Generate paths]
 D --> F[Lock and validate] --> E
 E --> G[Inspect and export]
```

The resulting paths are planning data. Validate them in the target offline programming environment before physical execution.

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

## Standard Mode — from one part to a path

Standard Mode opens by default. Use it to learn the planning controls on one workpiece before moving to Factory.

### Prepare the part

```mermaid
flowchart LR
    A[Import model] --> B[Choose axis / auto units] --> C[Choose mode & sides]
    style A fill:#e0f2fe,stroke:#0284c7,color:#172554
    style C fill:#e0f2fe,stroke:#0284c7,color:#172554
```

1. Open STL, OBJ or STEP; choose the up-axis.
2. Check **Parameters → Unit**. Hover for dimensions and detection evidence.
3. Correct the source unit only if needed (rescales geometry, not pitch or standoff).
4. Choose a path mode and sides.

### Build the path

```mermaid
flowchart LR
    A[Pitch & standoff] --> B[Generate passes] --> C[Inspect waypoints]
    style A fill:#ecfdf5,stroke:#059669,color:#064e3b
    style C fill:#ecfdf5,stroke:#059669,color:#064e3b
```

1. Set pitch and standoff as applicable.
2. Generate the path (Ctrl+G or F5).
3. Inspect direction, waypoints and tool orientation.
4. Adjust settings and regenerate if needed.

### Review and export

```mermaid
flowchart LR
    A[Review coverage & clearance] --> B[Export] --> C[Validate in target OLP]
    style A fill:#fff7ed,stroke:#ea580c,color:#7c2d12
    style C fill:#fff7ed,stroke:#ea580c,color:#7c2d12
```

1. Review coverage (where supported) and clearance findings.
2. Resolve findings and select an eligible export.
3. Validate the output in the target OLP and physical cell before execution.

## Four ways to follow a surface

The planning methods progress conceptually from a planar reference to geometry-aware routing. Each remains useful for different surfaces. The [algorithm reference](docs/ALGORITHM_REFERENCE.md) explains the engineering origins, current strengths and improvement opportunities.

### Boundary Box — A quick planar reference

<img align="right" src="docs/images/boundary-box.svg" width="220" alt="Boundary Box conceptual geometry">

Axis-aligned passes on a bounding-box face; lane step is 0.85 × nominal pitch.

- **Choose it for:** a quick planar reference.
- **Controls:** Includes checked sides; H/V direction. Ignores standoff.
- **Current boundary:** flat paths only; no coverage display.
- **Future opportunity:** improve irregular boundary handling.

<br clear="both">

### Adaptive — Follow visible depth without changing the regional spray axis

<img align="right" src="docs/images/adaptive.svg" width="220" alt="Adaptive conceptual geometry">

Samples first-visible surfaces and adjusts cross-pass spacing for inclination, with density capped before rounding.

- **Choose it for:** follow visible depth without changing the regional spray axis.
- **Controls:** Includes checked sides; H/V direction. Regional directional standoff.
- **Current boundary:** hidden/deep surfaces can be excluded; sampled spacing and clearance.
- **Future opportunity:** improve handling of complex and occluded surfaces.

<br clear="both">

### Conform — Follow changing surface shape and tool orientation

<img align="right" src="docs/images/conform.svg" width="220" alt="Conform conceptual geometry">

Mesh-plane slices follow the surface using local spray axes.

- **Planning flow:** slice → local normals → validated chains.
- **Optimization:** bounded lane adaptation, validated TCP chords and fixed-end sequencing.

- **Choose it for:** follow changing surface shape and tool orientation.
- **Controls:** Includes checked sides; H/V direction. Local-normal offset, subject to bounded correction.
- **Current boundary:** rejected intervals can leave gaps; orientation does not establish reachability.
- **Future opportunity:** improve path continuity and spacing.

<br clear="both">

### Mesh Flow — Plan across the exterior

<img align="right" src="docs/images/mesh-flow.svg" width="220" alt="Mesh Flow conceptual geometry">

Mesh Flow plans directional exterior envelopes with a uniform raster family.

- **Planning flow:** exterior ownership → envelope fitting → verified routing.
- **Optimization:** improve support fits or try a bounded shifted raster; accept only after applicable checks.

- **Choose it for:** plan across the exterior.
- **Controls:** Excludes checked sides; none selected means all eligible sides. Positive directional standoff required.
- **Current boundary:** directional offset is not nearest-surface distance; validation can reject routes. Global OLP remains preview-only.
- **Future opportunity:** improve multi-region continuity and flow patterns.

<br clear="both">

Explore the [illustrated mode guide](docs/USER_GUIDE.md#choose-a-mode) for the step-by-step logic and selection rules.

### See what the path is doing

- 🟩 Green — covered
- 🟨 Yellow — partial
- 🟥 Red — missed
- Grey — excluded or unselected

Coverage is a sampled geometric estimate, not measured paint thickness. Boundary Box does not support the coverage display. Clearance checks approximate the nozzle rather than the full robot/tool swept volume.

The original raster pattern remains the reference for both independent surface planners; read the [implemented algorithms](docs/ALGORITHM_REFERENCE.md) for the bounded candidate checks and fallback.

**Display controls**

- Grid: toggle reference and standoff overlays.
- Show Connectors: toggle travel lines and connector-only markers.
- ViewCube: change camera view; Home restores isometric orientation.
- Hover to identify narrow face labels.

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

Factory adds arrangement and fixture review to the Standard planning concepts.

1. **Import:** open STL, OBJ or STEP/STP; choose quantity and up-axis. Check Source Units and hover for dimensions. STEP retains CAD scale. Unlock and remove stands before rescaling.
2. **Arrange:** choose Automatic or Custom. Set columns and X/Y gaps; drag to grid cells or rotate in 45° steps. Invalid placements revert. Mounted stands move with their parts.
3. **Mount:** choose a face or Pick Contact, stand type, height and orientation. Use Mount Selected or Mount All. Optional stand dimensions are available.
4. **Lock & Validate:** review all physical instances, including hidden ones. Use Show Details or Copy Report. Unlock before physical edits.

**Review rules**

- VALID permits normal preview; topology-only UNCERTAIN (TOP-001) may permit restricted preview.
- Other uncertainty, INVALID, NOT_CHECKED or stale review blocks generation.
- Fixed-floor layouts must fit before locking. Unit corrections can require rearrangement.
- Virtual fixtures are not load-rated; inferred repair closures cannot be painted or picked for contact.

### Generate and inspect the workpiece paths

```mermaid
flowchart LR
 A[Current eligible review] --> B[Generate workpiece paths] --> C[Gun-OFF transfers] --> D[Inspect coverage and gaps]
 style B fill:#ecfdf5,stroke:#059669,color:#064e3b
 style D fill:#ecfdf5,stroke:#059669,color:#064e3b
```

1. Choose Adaptive, Conform or Mesh Flow; set pitch and standoff in mm.
2. Choose **Global** for inheriting parts or **Selected** for individual overrides. Mixed values are supported; Reset to Global restores inheritance.
3. Set Paint Regions / Direction (positive regions or Automatic in Factory).
4. Generate Selected or Generate All; results appear sequentially in mounted coordinates.
5. Inspect direction arrows, blue gun-OFF transfers and the Coverage Report.

**Review rules**

- Identical local inputs may reuse a result without sharing placement.
- Hidden physical parts, stands and floor remain obstacles.
- Missing transfers remain reported gaps, never invented straight links.
- Coverage is area-weighted, excludes connectors and does not predict coating thickness.

### Export the Factory preview

1. Choose JSON, CSV, spray-only STL, CAD DXF or Full Pack.
2. Select Active, Selected or All workpieces.
3. Choose Combined or Separate files where applicable.
4. Review the manifest and any discontinuities.

Factory exports use world coordinates. Native robot and simulation formats remain blocked. STL excludes workpieces and connectors.

Project Save/Open, AutoSave and Ctrl+Z are not available; internal storage foundations are not user-facing.

### Manage the workspace

- Resize or collapse sidebars; F11 maximizes/restores the viewport.
- Ctrl+click toggles selection; Shift+click selects a range.
- Right-click for Visibility, Geometry Type, Path Settings, Mounting and View.
- Fit Selected and Isolate/Restore help inspect parts; hidden parts remain physical obstacles.
- Removing the last workpiece unlocks the workspace.

**Safety boundary:** Factory output is a geometric preview only. Fixture review and bounded transfer checks do not certify the complete cell, full robot/tool swept volume, reachability, joint limits, mechanical load capacity, spray timing or coating quality. Executable Factory export remains unavailable. Standard retains its existing export gates.

[Factory operating guide](docs/FACTORY_GUIDE.md) · [Generation algorithms](docs/FACTORY_PATH_ALGORITHMS.md) · [Transfer planning](docs/TRANSFER_PLANNING.md) · [Factory validation and acceptance](docs/FACTORY_VALIDATION.md)

## Mounting search and review

- **Inputs:** common or individual mounting specifications; manual contact applies to one part.
- **Search:** check contact and support volume; try bounded alternative anchors if automatic support is infeasible or off-centre. Named sides remain fixed.
- **Score:** compare post centre to area-weighted surface centre, normalized by horizontal spans. This is not a mass-centre calculation.
- **Result:** place the accepted fixture at the instance anchor; cancellation or MNT-003 means mounting has not succeeded.
- **Next:** try another side, height, orientation or manual contact, then Lock & Validate.

## Planning improvements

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

## Make it yours

- **Robot Settings:** spray speed, orientation threshold, standoff and nozzle radius. Approach speed is saved but not yet consumed by exporters.
- **File → View Settings:** colours, waypoint size, mesh display and direction markers.
- **File → Recent Models:** local history of 10 models, with up to five pinned. Missing files are disabled; clearing history does not delete files.
- **F11:** maximize the mesh view. **Ctrl+Home:** fit the model.

## Animation and video demonstration

1. Generate a current path.
2. Open the animation chevron or press Ctrl+Shift+A.
3. Press Space to play/pause; in Factory choose selected or all ready workpieces.
4. Choose Export Video, resolution, FPS and playback speed. FFmpeg is required.

```mermaid
flowchart LR
 A[Generate] --> B[Animate] --> C[Review] --> D[Export MP4]
```

Current View captures visible mounts and platforms; higher resolutions may be upscaled. Green paint is an illustrative geometric effect, not official coverage or robot qualification.

[Animation and MP4 guide](docs/ANIMATION_GUIDE.md)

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

- **Saved profile:** nominal 450 mm/s for new profiles; existing values retained.
- **Custom:** fixed user-selected speed.
- **Auto:** optional curvature-based estimate (400–500 mm/s), not a validated motion limit.
- **Neutral exports:** retain generation-time speed; OLP overrides are separate.

## Architecture

- **Interface:** PySide6 controls and PyVista/VTK visualization.
- **Geometry:** NumPy, SciPy, Trimesh and Gmsh.
- **Planning:** independent workspaces share a generation service.
- **Responsiveness:** Qt workers publish results to the GUI.
- **Validity:** Factory route revisions and Standard input checks guard exports.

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

## Engineering boundaries and future development

Future work focuses on more continuous multi-region paths, additional flow patterns, improved computational efficiency and robot-aware cell validation. These are planned improvements, not implemented features. See the [Factory roadmap](docs/FACTORY_ROADMAP.md).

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

---
