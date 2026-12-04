<p align="center">
  <img src="app/ui/icons/logo.png" height="140" alt="SmartGrid logo">
</p>

# SmartGrid — Robotic Spray Toolpath Planner

SmartGrid is an offline Windows desktop application for geometric spray-paint trajectory planning on STL, OBJ and STEP workpieces. It combines four path modes, interactive 3D visualization, a single robot settings configuration, geometric validation and trajectory export. It is not a certified robot controller.

## Installation (Windows)

### Windows executable installer (when available)

Run `SmartGrid_Setup.exe` from a trusted distribution. The wizard checks for 64-bit Python 3.12, installs the application in a dedicated folder, creates `.venv\smartgrid`, installs dependencies there, runs compatibility checks and creates a desktop shortcut using `run.bat`. Internet access is required for first-time dependency installation. The shortcut starts SmartGrid without installing dependencies again. Repair refreshes packaged files and updates the local environment; use a dedicated installation directory, not a source checkout. Back up personal files before repair or uninstall. Uninstall removes the dedicated installation and its environment, not the shared Python packages.

### First-time setup from source

1. Install 64-bit Python 3.12 from [python.org](https://www.python.org/downloads/). Enable the Python launcher or Add Python to PATH during installation.
2. Clone this repository or download and extract its source ZIP. Open the extracted folder containing `main.py`, `requirements.txt`, `setup.bat` and `run.bat`.
3. Double-click `setup.bat`. This creates `.venv\smartgrid`, installs project dependencies into that environment and checks package consistency and VTK/NumPy conversion. Internet access and additional disk space are required for this step. Wait for the setup success message.
4. Double-click `run.bat` to launch SmartGrid. Repeat only this step for normal use; no environment activation or internet connection is required for ordinary offline operation.

The setup script uses Python 3.12 and does not install, remove or downgrade global Python packages. Do not copy a virtual environment between computers; create it locally. The ignored `.venv/` folder must not be committed or included in a source distribution. Private builder sources and generated installers are excluded from Git; the public source setup does not depend on them. If project requirements change, run `setup.bat` again to update the local environment. If setup fails, read the displayed error before trying again.

### Command-line alternative

From the repository root in PowerShell:

```powershell
py -3.12 -m venv .venv\smartgrid
.\.venv\smartgrid\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\smartgrid\Scripts\python.exe -m pip check
.\run.bat
```

If the Windows Python launcher is unavailable, use `python` instead of `py -3.12` only after confirming `python --version` reports Python 3.12. Use the local environment interpreter for all development commands. NumPy is pinned below the shape-assignment deprecation introduced in NumPy 2.5; VTK and the core geometry dependencies use the tested versions. This is not a complete transitive dependency lock.

SmartGrid starts in a maximized, resizable window (not fullscreen). Mesh dependencies preload after viewer readiness; the first import may still wait. Startup and mesh loading stages are recorded in `smartgrid.log`. Optional exporters load on demand.

The `olp review details/` folder is **not required to build, install, launch, generate paths or export**. It is optional private development test data. Neither the GitHub source distribution nor the executable installer includes it. The normal setup and installer compatibility checks run without it; no reference programs need to be downloaded or supplied by end users.

## Workflow

1. Open a workpiece and confirm its up-axis. Confirm coordinate units and up-axis; model coordinates are not automatically rescaled. The display-unit suggestion is size-based.
2. Select a path mode and painting sides. Mesh Flow uses exclusion selection; the other modes use inclusion selection.
3. Set nominal pitch and standoff. Waypoint placement is automatic: Boundary Box uses endpoints, Adaptive retains directional-depth-critical knots, Conform retains surface-profile and normal-critical knots, and Mesh Flow uses fitted knots. No fixed waypoint field is needed. Standoff Custom still overrides saved settings. Before saving Robot Settings, manual standoff remains editable with a model loaded.
4. Choose CW or CCW sweep where supported, then generate the path. Inspect travel arrowheads, orientation markers, paint passes, connectors and validation findings. Regenerate after changing geometric settings.
5. Use the compact two-row Export ribbon (JSON, CSV, OLP and Mesh) or the Export menu. Export only for the appropriate downstream purpose and validate the actual controller, tool and workcell independently before execution.

## Path modes

| Mode | Implemented geometry | Standoff | Selection / direction |
|---|---|---|---|
| Boundary Box | Axis-aligned raster, actual step 0.85 × nominal pitch | Ignored; pinned to bounding-box face | Include / H or V |
| Adaptive | Visible-surface depth grid with inclination-compensated pitch | Regional directional offset | Include / H or V |
| Conform | Visible selected mesh-plane slice chains | Local-normal offset with bounded spray-axis recovery | Include / H or V |
| Mesh Flow | Exterior directional envelope, piecewise-linear fits, regional and global sequencing | Positive directional spray-axis offset; not nearest-surface distance | Exclude / automatic |

Mesh Flow needs no face selection: None generates on all eligible exterior sides; checked sides are excluded. All excluded prevents generation. Its lane count uses ceil(span/pitch) and centred lanes; Conform uses ceil(span/pitch) for cross-lane count. Adaptive integrates a sampled cross-pass surface metric before placing centred lanes. Actual spacing depends on mode and extent. Pitch is not a calibrated spray footprint or overlap guarantee. Mesh Flow uses fitted knots instead of uniform waypoint resampling. Adaptive starts with the two endpoints of each continuous spray interval and retains sampled knots when directional depth error would exceed max(1e-8 mm, min(0.5 mm, 5% of standoff)). Nonmonotonic intervals retain necessary source knots. Conform similarly retains profile- and normal-critical knots. Internal mesh sampling remains independent of final robot targets. Endpoints, gaps and straight connector construction are retained. These are sampled approximations, not coating or robot-safety guarantees. The detailed implemented equations and limitations are in Help → Path Generation Formulas.

Mesh Flow uses shared geometry queries, regional ownership, pilot-lane direction selection, exterior linear fits and bounded connector recovery. Failed exterior checks, unresolved intersections or disconnected sequences reject the route rather than bypassing safety checks. Rejected intervals may leave incomplete coverage. Connector recovery does not guarantee every workpiece will succeed.

## Surface following and coverage

Adaptive uses the regional H × V grid, serpentine ordering and straight connector construction, with forward-facing region eligibility, whole-mesh first-hit ray checks and an open-shell selected-half restriction. Visible surface targets receive a regional directional standoff. Local lane samples recover continuous eligible intervals without bridging known openings as spray passes. The open-shell heuristic may exclude legitimate deep surfaces; exact curved-surface pitch and complete coverage are not guaranteed. Adaptive uses g = min(2, sqrt(1 + ((m · s)/(m · n))²)), where m is the visible local normal, s the cross-pass direction and n the fixed regional spray axis. It samples nine along-pass stations per strip, takes the maximum metric, and places centred lanes in integrated metric distance. Density is capped at twice nominal before integer rounding. Flat surfaces retain their original centred spacing. This is sampled geometric compensation, not calibrated paint deposition. Conform retains mesh-plane intersections and stitching, applies the same named-side and first-visible filtering, and offsets along local slice normals. Geometry-based knots retain local position and normal accuracy. Failed sampled standoff or target-ray checks recursively refine the chain and recover validated continuous subintervals; failed raw slice intervals receive bounded subdivision to recover valid portions, without relaxing the same checks. Invalid intervals remain excluded. If the nominal local-normal TCP offset fails nearest-mesh standoff, Conform may try a bounded outward spray-axis correction away from the nearest obstruction (up to 15 degrees, also capped by the orientation-change setting). The original eligible target is retained and all sampled standoff and target-visibility checks are repeated. The alternative is accepted only when all previously validated source intervals are preserved and extra source intervals are recovered. Stored normals then represent actual spray axes, not necessarily exact triangle normals. Diagnostics distinguish rejected intervals, recovered chains, accepted offset corrections and duplicate slice edges. Clearance diagnostics distinguish spray segments and connector segments; flagged transfers are not silently accepted or rerouted. Named-side ownership remains exclusive; identical full TCP/normal passes are deduplicated during multi-region assembly. Region ordering minimizes endpoint travel from the first selected region over subsequent region orders and traversal directions. Local frames are retained, and straight endpoint connectors remain unchanged in construction. Shorter transfers do not guarantee that every crossing or overlap is eliminated.

For Adaptive, Conform and Mesh Flow, Display → Show Coverage (below Show Connectors) shows sampled geometric footprint estimates. Open Help → Coverage Report for details. The generated route pitch is used as the assumed footprint width, not a calibrated spray footprint. Green means covered, yellow partial, red missed and grey excluded or unselected. The common Adaptive and Conform reference uses centroid-visible eligible faces and reports excluded/uncertain area separately. Mesh Flow uses its generated regional ownership masks and nominal-offset target tracks; checked sides are exclusions. Hidden candidate surfaces can remain in the denominator and the estimate does not check individual spray rays. Boundary Box coverage is not supported. These estimates do not establish coating thickness, full occlusion or robot safety. Inspect actual spray and connector geometry.

## Robot Settings

Open the menu-bar Robot Settings action. There is one configuration, not multiple profiles.

| Category | Setting | Function |
|---|---|---|
| Motion | Spray speed (mm/s) | OLP profile-speed option, converted to mm/min |
| Motion | Max orientation change (degrees) | Within-pass geometric orientation warning threshold; also guides Conform knot selection |
| Motion | Approach speed (mm/s) | Saved only; not yet consumed by exporters |
| Standoff | Optimal standoff (mm) | Default ribbon offset, where applicable |
| Standoff | Minimum standoff (mm) | Lower saved-setting ribbon range |
| Standoff | Maximum standoff (mm) | Upper saved-setting ribbon range |
| Collision | Nozzle radius (mm) | Geometric collision/near-miss approximation |

Waypoint placement is automatic; legacy fixed waypoint fields are ignored when old profiles load and removed on the next save. Regenerate to apply changes to geometric settings. Save persists the active configuration and migrates legacy profiles with hidden values retained. Cancel leaves the saved settings untouched. Minimum ≤ optimal ≤ maximum is required. Custom standoff overrides the saved range; a custom value is not a safety authorization. Example settings are not calibrated process recommendations. Help → Robot Settings Help explains each field.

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

Press F11 or choose Maximize Mesh View in the viewport context menu to enlarge the mesh workspace; repeat to restore the ribbon and status bar. Ctrl+Home fits the model. Camera controls remain accessible from the viewport. Changes preview live. OK persists preferences, Cancel restores the previous preview, and Reset to defaults restores defaults for review. Marker colours are independent of path colours. Travel arrows indicate execution direction; orientation ticks indicate the geometric tool direction. Display → Show Connectors hides only connector lines, not trajectory data or validation. Help → View Settings Help describes the controls.

## Validation and limitations

Positive-standoff Adaptive and Conform use an additional continuous centreline/nozzle-radius check on spray and connector segments; invalid movements are flagged, not rerouted. Mesh Flow retains its existing geometric checks and fail-closed export validation. Boundary Box and zero-standoff paths intentionally lie on nominal surfaces and retain their historical validation behavior. Review flags and independently validate the physical robot cell before execution. Within-pass orientation measurements include full frame rotation; they do not prove robot reachability or connector orientation safety. Non-watertight meshes may make inside/outside classification indeterminate. Nozzle radius is a geometric approximation, not a full tool or swept-volume model.

Known open issues:
- Conform stores local frames and uses sampled standoff checks; rejected chains can leave coverage gaps. Neither surface-following mode proves robot reachability or full tool clearance.
- Approach speed is not integrated into current exporters.
- Global Mesh Flow OLP output is preview-only. No coating thickness, uniform deposition, joint limits, singularity, controller interpolation, fixture clearance or industrial safety certification is provided.

## Export formats

JSON and CSV provide neutral trajectory data; STL exports path-only geometry. OLP options include RoboDK CSV, Visual Components CSV, DELMIA APT, G-code, FANUC LS, ABB RAPID, Dürr TID/TIP and industrial process CSV where available. Controller-specific conventions and native export validation remain separate work. Do not execute unvalidated output on a robot.

### Neutral trajectory data

- CSV: `seq_id` is execution order; `Trigger` is ON for spray passes and OFF for connections. `X/Y/Z` are TCP coordinates in mm, `NX/NY/NZ` are outward normals (gun approach is their negative), and `TX/TY/TZ` are corrected tangents when available. `region` identifies the actual pass region, or the source pass region for a connection. Segment `length_mm` appears only on its first row.
- JSON: `execution_sequence` gives pass/connection order; `tcp_waypoints`, `normals` and optional `tangents` carry geometry. Use pass normals rather than the representative route normal for orientation. `spray_length_mm` and `connector_length_mm` sum the respective exported segment lengths; `total_length_mm` is their sum (complete exported travel, not the mode-dependent historical route length). Length totals use the exported segment precision of 0.001 mm.
- Neutral CSV uses generation-time paint speed in mm/min (currently 2000 in the GUI), with connector speeds blank; JSON records the generation speed as metadata. The direct CSV API can accept an explicit waypoint speed map. The separate OLP dialog selects controller export speeds, including profile speed in mm/s converted to mm/min. These are not automatically applied to neutral exports.
- Boundary Box ignores standoff; neutral exports use the generation up-axis to resolve each planar region normal when no per-waypoint normal is available. Direct API callers should supply `GenerationParams`. These files describe geometric trajectories, not validated robot programs.

## Testing

```powershell
.\.venv\smartgrid\Scripts\python.exe -m compileall app
.\.venv\smartgrid\Scripts\python.exe -m pytest tests -q -rs -W error
```

With the authorized reference data present, the Windows strict regression run reported 310 passed, no failures, no skips and no warnings. Without those files, the expected strict regression result is 304 passed and six skipped (no failures or warnings); these skips are intentional and do not block installation or building the executable. This is a recorded result, not a guarantee for a fresh installation. Six reference tests require the original authorized ABB `Exercise_2.mod`, FANUC `S1_100.LS` and Dürr `Aleta_Ptras` and `xpos_test` programs in the ignored local `olp review details/` folder. They are skipped when the folder is absent. Do not commit client data or invent reference fixtures. Collapsed triangle distances are measured as edges or points without modifying the mesh. Run the full suite and manual UI checks after changes.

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

Review export formats, approach speed and controller conventions. Maintain regression coverage and dependency compatibility. Industrial cell validation remains outstanding. Track development checkpoints in Git.

## License

Apache-2.0 — © 2026 Saketha Krishna B S. Verify the intended LICENSE file before redistribution.

### Conform candidate diagnostics

Conform retains conservative regional visibility filtering and tries additional bounded alternative spray axes at failed offsets without widening surface eligibility. Candidate rejection counts alone do not trigger a modal warning; empty selected regions still warn. The coverage report and console show candidate counts and unrecovered slice lengths (not uncovered area). Inspect estimated coverage and connector clearance independently. The common coverage reference remains conservative; no guarantee of complete exterior coverage or physical robot safety is implied.
