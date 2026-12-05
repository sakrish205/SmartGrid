<p align="center">
  <img src="app/ui/icons/logo.png" height="140" alt="SmartGrid logo">
</p>

# SmartGrid — Robotic Spray Toolpath Planner

Offline Windows desktop application for generating geometric spray-paint trajectories from **STL, OBJ and STEP** workpieces.

**Python 3.12 · Windows · Offline operation · Apache-2.0**

> Engineering planning tool, not a certified robot controller. Validate exported motion in the target robot cell before execution.

## Contents

[Quick start](#quick-start) · [Workflow](#workflow) · [Path modes](#path-modes) · [Settings](#settings) · [Exports](#export-formats) · [Validation](#validation-and-limitations) · [Testing](#testing) · [Technical reference](docs/TECHNICAL_REFERENCE.md)

## Key features

- Four geometric path-generation modes.
- Interactive 3D mesh, spray passes, connectors and orientation visualization.
- Automatic waypoint placement and configurable pitch, standoff and spray speed.
- Sampled geometric coverage estimates and clearance diagnostics.
- Neutral trajectory, STL geometry and industrial OLP exports.
- Local operation without cloud services after setup.

## Quick start

| Step | Action |
|---|---|
| 1 | Install 64-bit [Python 3.12](https://www.python.org/downloads/). |
| 2 | Clone or extract the repository. |
| 3 | Run `setup.bat` once to create the dedicated environment and install dependencies. |
| 4 | Run `run.bat` to launch SmartGrid. |

- Internet access is needed for initial dependency installation, not normal operation.
- The dedicated environment is `.venv\smartgrid`; do not copy or commit it.
- Run `setup.bat` again when requirements change.
- If available, `SmartGrid_Setup.exe` from a trusted distribution offers a dedicated installation and desktop shortcut. Do not install over a source checkout.
- The private `olp review details/` folder is optional and not needed to install, launch, generate or export.

<details>
<summary>PowerShell setup alternative</summary>

```powershell
py -3.12 -m venv .venv\smartgrid
.\.venv\smartgrid\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\smartgrid\Scripts\python.exe -m pip check
.\run.bat
```

</details>

## Workflow

```mermaid
flowchart TD
    A[Import STL / OBJ / STEP] --> B[Confirm units and up-axis]
    B --> C[Select path mode and sides]
    C --> D[Set pitch and standoff]
    D --> E[Generate trajectory]
    E --> F[Inspect geometry and validation]
    F --> G{Review findings}
    G -->|Revise settings| D
    G -->|Suitable for downstream review| H[Export JSON / CSV / OLP / STL]
    H --> I[Independent target software and cell validation]
```

- Model coordinates are not automatically rescaled; confirm units explicitly.
- Choose CW or CCW sweep where supported.
- Regenerate after changing geometric settings.
- Inspect travel direction, tool orientation, spray passes and connectors before export.

## Path modes

| Mode | Geometry | Standoff | Side selection | Direction |
|---|---|---|---|---|
| Boundary Box | Axis-aligned raster; step = 0.85 × pitch | Ignored | Include | H / V |
| Adaptive | Visible depth grid; inclination compensation | Regional directional | Include | H / V |
| Conform | Visible mesh-plane slice chains | Local normal, bounded axis recovery | Include | H / V |
| Mesh Flow | Exterior envelope and fitted linear segments | Directional spray-axis offset | Exclude | Automatic |

| Mode | Automatic waypoint strategy | Coverage display |
|---|---|---|
| Boundary Box | Endpoints | Not supported |
| Adaptive | Directional-depth-critical knots | Supported |
| Conform | Surface-profile and normal-critical knots | Supported |
| Mesh Flow | Fitted knots | Supported |

Mesh Flow: no sides checked means all eligible exterior sides; checking every side prevents generation. Geometry and pitch calculations are sampled approximations, not calibrated coating models.

### Coverage and clearance

| Coverage colour | Meaning |
|---|---|
| 🟩 Green | Covered |
| 🟨 Yellow | Partial |
| 🟥 Red | Missed |
| Grey | Excluded or unselected |

- **Display → Show Coverage** enables the sampled estimate for supported modes.
- **Help → Coverage Report** provides details.
- Nominal pitch is the assumed footprint width; actual paint deposition is not measured.
- Invalid segments are flagged or rejected according to the mode; rejected intervals can leave gaps.
- **Help → Path Generation Formulas** documents implemented equations.

## Settings

### Robot Settings

One saved configuration; existing values are retained.

| Parameter | Purpose |
|---|---|
| Spray speed | Generation metadata and OLP profile option; new default 450 mm/s |
| Approach speed | Saved only; not consumed by current exporters |
| Max orientation change | Geometric warning threshold and Conform knot selection |
| Minimum / optimal / maximum standoff | Ribbon range and default offset |
| Nozzle radius | Geometric collision approximation |

Custom standoff overrides the saved range. Waypoints are automatic. Regenerate after geometric changes.

### View Settings

Open **File → View Settings**.

| Category | Controls |
|---|---|
| Model & Environment | Background, mesh, bounding box, grid |
| Path & Connectors | Pass and connector colours, thickness |
| Direction & Orientation | Travel arrows and orientation markers |
| Waypoints | Colour, size, visibility |
| Face Selection | Selected and excluded face colours |
| Mesh Display | Solid, solid + edges, wireframe |

`F11` maximizes/restores the mesh view; `Ctrl+Home` fits the model. Hiding connectors affects display only, not trajectory data or validation.

## Export formats

| Format | Purpose | Speed units / data |
|---|---|---|
| JSON | Neutral trajectory and metadata | Generation speed metadata |
| CSV | Neutral ordered TCP and trigger data | mm/min |
| STL | Spray-only visual geometry | Geometry only |
| RoboDK CSV | Curve geometry (XYZ/IJK) | Geometry only |
| Visual Components CSV | OLP trajectory | mm/min |
| DELMIA APT | OLP trajectory | mm/min |
| G-code | Motion export | mm/min |
| CAD DXF | CAD geometry | Geometry only |
| ABB RAPID | Native review template | mm/s |
| FANUC LS | Native review template | mm/s |
| Dürr TID/TIP | Native review template | mm/s |

Native ABB, FANUC and Dürr templates require cell-specific review. Global Mesh Flow OLP output remains preview-only. External import compatibility is not established by automated tests alone.

### STL Export Settings

Use **Export → STL Export Settings** to edit diameters. **Export Mesh** opens the save dialog directly.

| Setting | Default | Editable |
|---|---|---|
| Path diameter | 3 mm | Yes |
| Waypoint diameter | 6 mm | Yes |
| Representation | Both (path + waypoints) | Fixed |
| STL contents | Spray path only | Fixed |
| Connectors and workpiece | Excluded | No |

- Path and waypoints are always exported together.
- Saving STL Export Settings remembers the diameters.
- Coincident waypoint positions share a marker.
- STL is triangulated reference geometry, not a robot program or editable curve.

### Spray speed

| OLP speed option | Value |
|---|---|
| Profile | Saved Robot Settings; nominal 450 mm/s when not saved |
| Custom fixed | Editable |
| Auto | Curvature-based, 400–500 mm/s |

Auto range is a proposed process setting, not a validated motion limit. Internal speed maps use mm/min; native speed values are rounded to whole mm/s. Connector/rapid speeds are unchanged. OLP overrides do not modify neutral generation metadata or saved settings.

## Validation and limitations

| Capability | Scope / limitation |
|---|---|
| Coverage | Sampled geometry; not coating thickness or deposition physics |
| Clearance | Centreline/nozzle-radius approximation; not full tool swept volume |
| Orientation | Geometric frame changes; not robot joint limits or reachability |
| Mesh Flow | Fail-closed validation; global OLP preview-only |
| Conform | Rejected chains may leave coverage gaps |
| Native exports | Engineering templates, not commissioned programs |
| Physical robot safety | Independent cell validation required |

Non-watertight meshes can make inside/outside classification indeterminate. Fixture clearance, singularities, controller interpolation and actual trigger timing remain unverified. Do not execute unvalidated robot output.

## Testing

### Recorded V6 regression checkpoints

```text
Combined export     331 | ###############################
Spray speed         341 | ################################
STL refinement      349 | #################################
```

Bars are illustrative; counts are recorded passing tests, not a performance benchmark.

| Latest recorded active-suite result | Value |
|---|---:|
| Passed | 349 |
| Failed | 0 |
| Warnings reported | 0 |
| Runtime | 13.15 s |
| NumPy | 2.4.6 |
| VTK | 9.6.2 |

Run from the repository root using the dedicated environment:

```powershell
.\.venv\smartgrid\Scripts\python.exe -m pip check
.\.venv\smartgrid\Scripts\python.exe -m compileall app
.\.venv\smartgrid\Scripts\python.exe -m pytest tests/ -q -rs -W error
```

- Explicit `tests/` collection avoids duplicate tests in archived backups.
- NumPy is pinned to avoid VTK shape-assignment deprecation in NumPy 2.5.
- Six authorized private-reference tests may skip when reference data is absent. Never commit client data or invent fixtures.
- Recorded results are not guarantees for a fresh environment.
- Manual startup, import, all four modes, settings, coverage, clearance and external OLP checks remain necessary.

## Source structure

| Location | Responsibility |
|---|---|
| `app/main_window.py` | Workflow and export dispatch |
| `app/mesh/` | Import, preprocessing, regions |
| `app/path/` | Generators, geometry, collision, orientation |
| `app/meshflow/` | Exterior raster, connectors, validation |
| `app/robot/` | Robot settings |
| `app/ui/` | Ribbon, viewer, dialogs |
| `app/spray_speed.py` | Spray speed handling |
| `app/reference/` | Reference parsing and metrics |
| `app/export/` | Exporters |
| `tests/` | Regression suite |

## Development priorities

- Controller-specific configuration and approach-speed integration.
- Dependency compatibility and regression coverage.
- External OLP import and industrial cell validation.

Detailed algorithms, export conventions, diagnostics and installation notes: [Technical Reference](docs/TECHNICAL_REFERENCE.md).

## License

Apache-2.0 — © 2026 Saketha Krishna B S. Verify the intended `LICENSE` file before redistribution.
