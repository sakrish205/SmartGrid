<p align="center">
  <img src="app/ui/icons/logo.png" height="135" alt="SmartGrid logo">
</p>

<h1 align="center">SmartGrid</h1>
<p align="center"><strong>From surface geometry to spray-ready planning.</strong></p>
<p align="center">Python 3.12 · Windows · Offline desktop application</p>

<p align="center">
  <a href="#get-started">Get started</a> ·
  <a href="#how-it-works">Workflow</a> ·
  <a href="#take-your-path-further">Exports</a> ·
  <a href="docs/USER_GUIDE.md">User guide</a> ·
  <a href="docs/TECHNICAL_REFERENCE.md">Technical reference</a> ·
  <a href="docs/ALGORITHM_REFERENCE.md">Algorithm reference</a> ·
  <a href="docs/RELEASE_HISTORY.md">Release history</a>
</p>

---

Programming a paint path by hand takes time. SmartGrid helps turn a 3D workpiece into a geometric spray trajectory that you can inspect, refine and take into your offline programming workflow.

- Import **STL, OBJ or STEP** models.
- Choose a path strategy, pitch and standoff.
- Inspect spray passes, waypoints, orientation and estimated coverage in 3D.
- Export reference geometry or robot program templates.

Everything runs locally after setup. No cloud service is required.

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

**Factory Mode** prepares multiple workpieces and quantities in an independent preview workspace. Press **Ctrl+M** to switch without discarding either workspace. Use the fixed Workpieces sidebar to select, rename, hide, show, isolate and remove instances. The ribbon retains individual mode, pitch and standoff settings. Visible models automatically compact in the preview.

```mermaid
flowchart LR
 A[Open models and quantities] --> B[Arrange preview] --> C[Manage and configure workpieces]
```

Factory physical mounting, path generation and exports are not yet available. Read the [Factory workspace guide](docs/FACTORY_GUIDE.md) for details and shortcuts.

## How it works

### 01 · Prepare the part

```mermaid
flowchart LR
    A[Import model] --> B[Confirm units & axis] --> C[Choose mode & sides]
    style A fill:#e0f2fe,stroke:#0284c7,color:#172554
    style C fill:#e0f2fe,stroke:#0284c7,color:#172554
```

Confirm the model units before planning; coordinates are not automatically rescaled. Select the relevant sides for your chosen mode.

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

The directional exterior envelope and uniform raster family remain distinct from Conform. The planner may improve support fits or try a bounded uniform shifted family in eligible fragmented regions. Candidate quality, sampled coverage and existing geometry/export gates remain mandatory; otherwise retain the reference or report failure.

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

Grid OFF hides Conform reference/standoff planes and Adaptive reference/grid overlays. Show Connectors OFF hides connector lines and connector-only waypoint markers; paint waypoints remain subject to the waypoint setting. The compact ViewCube provides camera navigation; Home restores the isometric orientation. Narrow projected face labels may be omitted; hover for identification.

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

Use the saved profile, a fixed custom speed or opt-in curvature-based Auto (400–500 mm/s). New profiles use a nominal 450 mm/s default; existing saved values are retained. Auto is a geometric estimate, not a validated motion limit. Neutral exports preserve generation-time metadata; OLP overrides are separate.

## Built with care, tested in stages

See the [release history](docs/RELEASE_HISTORY.md) for current verification evidence and limitations. The counts below are historical.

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

## Know the limits

SmartGrid is a geometric planning tool, not a certified robot controller. Coverage, nozzle clearance and orientation checks do not establish reachability, joint limits, fixture clearance, coating thickness or safe controller motion. Actual spray trigger timing, external OLP import and physical robot execution require independent validation. Never execute unvalidated robot output.

## Under the hood

Python · PySide6 · PyVista/VTK · NumPy/SciPy · Trimesh · Gmsh

Explore the [technical reference](docs/TECHNICAL_REFERENCE.md) for algorithms, settings, format conventions and development notes.

---

Apache-2.0 — © 2026 Saketha Krishna B S. Verify the intended license file before redistribution.
