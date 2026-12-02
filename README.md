<p align="center">
  <img src="app/ui/icons/logo.png" height="140" alt="SmartGrid logo">
</p>

# SmartGrid — Robotic Spray Toolpath Planner

SmartGrid is an offline Windows desktop application for geometric spray-paint trajectory planning on STL, OBJ and STEP workpieces. It combines four path modes, interactive 3D visualization, a single robot settings configuration, geometric validation and trajectory export. It is not a certified robot controller.

## Installation

Use Python 3.12 and install the project dependencies from the repository root:

```powershell
python -m pip install -r requirements.txt
python main.py
```

Alternatively, launch `run.bat`. A virtual environment is recommended. SmartGrid starts in a maximized, resizable window (not fullscreen). Mesh dependencies preload after viewer readiness; the first import may still wait. Startup and mesh loading stages are recorded in `smartgrid.log`. Optional exporters load on demand.

## Workflow

1. Open a workpiece and confirm its up-axis. Original model import and display-unit behavior is retained; no automatic coordinate scaling or source-unit dialog is added. The existing size-based display-unit suggestion is unchanged.
2. Select a path mode and painting sides. Mesh Flow uses exclusion selection; the other modes use inclusion selection.
3. Set nominal pitch and standoff. The ribbon shows Standoff by default. Enable Show Custom Waypoint Controls in View Settings to reveal the optional waypoint row. Robot Settings supplies the editable whole-mm default waypoint spacing (initially 50 mm, independent of pitch). Waypoints Custom overrides it; both waypoint fields stay in mm, even when the ribbon display unit changes. Improved Adaptive uses this interval along each accepted spray pass, with extra points only where needed to retain its sampled shape. The other path generators remain unchanged. Standoff Custom overrides saved settings. Before saving Robot Settings, manual standoff remains editable with a model loaded.
4. Choose CW or CCW sweep where supported, then generate the path. Inspect travel arrowheads, orientation markers, paint passes, connectors and validation findings. Regenerate after changing geometric settings.
5. Use the compact two-row Export ribbon (JSON, CSV, OLP and Mesh) or the Export menu. Export only for the appropriate downstream purpose and validate the actual controller, tool and workcell independently before execution.

## Path modes

| Mode | Implemented geometry | Standoff | Selection / direction |
|---|---|---|---|
| Boundary Box | Axis-aligned raster, actual step 0.85 × nominal pitch | Ignored; pinned to bounding-box face | Include / H or V |
| Adaptive | Original sampled-depth grid or Improved visible-surface grid with recovered lane intervals | Regional directional offset | Include / H or V |
| Conform | Mesh-plane intersections, stitched and simplified chains | Uniform regional normal offset | Include / H or V |
| Mesh Flow | Exterior directional envelope, piecewise-linear fits, regional and global sequencing | Positive directional spray-axis offset; not nearest-surface distance | Exclude / automatic |

Mesh Flow interprets None as no exclusions and All as excluding all sides. Its lane count uses ceil(span/pitch) and centred lanes; Original Adaptive and Conform use round(span/pitch), at least one lane; Improved Adaptive uses ceil(span/pitch) for cross-lane count. Actual spacing depends on mode and extent. Pitch is not a calibrated spray footprint or overlap guarantee. Mesh Flow uses fitted knots instead of uniform waypoint resampling. Improved Adaptive uses a uniform arc-length schedule across each continuous spray interval rather than resampling each internal probe segment. Additional sampled knots are retained when directional depth error would exceed min(0.5 mm, 1% of waypoint spacing, 5% of standoff), with a numerical floor of 1e-8 mm. Endpoints, gaps, and connector construction are retained. This is a sampled approximation, not a collision or paint-quality guarantee. The detailed implemented equations and limitations are in Help → Path Generation Formulas.

Mesh Flow uses shared geometry queries, regional ownership, pilot-lane direction selection, exterior linear fits and bounded connector recovery. Failed exterior checks, unresolved intersections or disconnected sequences reject the route rather than bypassing safety checks. Rejected intervals may leave incomplete coverage. Connector recovery does not guarantee every workpiece will succeed.

## Temporary Adaptive comparison

Original retains the baseline sampled-depth grid. Improved retains the regional H × V grid, serpentine ordering and straight connector construction, with forward-facing region eligibility, whole-mesh first-hit ray checks and an open-shell selected-half restriction. Visible surface targets receive a regional directional standoff. Local lane samples recover continuous eligible intervals without bridging known openings as spray passes. The open-shell heuristic may exclude legitimate deep surfaces; exact curved-surface pitch and complete coverage are not guaranteed. Conform uses its original implementation in both comparison states.

Show Coverage, Report and Width provide sampled geometric footprint estimates. Green means covered, yellow partial, red missed and grey excluded or unselected. The common Adaptive reference uses centroid-visible eligible faces and reports excluded/uncertain area separately. These estimates do not establish coating thickness, full occlusion or robot safety. Compare with identical settings and inspect actual spray and connector geometry.

## Robot Settings

Open the menu-bar Robot Settings action. There is one configuration, not multiple profiles.

| Category | Setting | Function |
|---|---|---|
| Motion | Spray speed (mm/s) | OLP profile-speed option, converted to mm/min |
| Motion | Max orientation change (degrees) | Within-pass geometric orientation warning threshold |
| Motion | Approach speed (mm/s) | Saved only; not yet consumed by exporters |
| Waypoints | Default waypoint spacing (mm) | Editable fixed interval; initially 50 mm; ribbon Custom overrides |
| Standoff | Optimal standoff (mm) | Default ribbon offset, where applicable |
| Standoff | Minimum standoff (mm) | Lower saved-setting ribbon range |
| Standoff | Maximum standoff (mm) | Upper saved-setting ribbon range |
| Collision | Nozzle radius (mm) | Geometric collision/near-miss approximation |

The waypoint field is always editable in Robot Settings. Reset waypoint spacing to 50 mm restores only this field. Previously saved automatic zero values migrate to 50 mm; positive whole-mm values are retained and fractional values are rounded to the nearest whole mm (minimum 1 mm). Enable Show Custom Waypoint Controls in View Settings, then check Waypoints Custom to edit an override. Hiding the controls or unchecking Custom uses the saved default again. Regenerate to apply. Save persists the active configuration and migrates legacy profiles with hidden values retained. Cancel leaves the saved settings untouched. Minimum ≤ optimal ≤ maximum is required. Custom standoff overrides the saved range; a custom value is not a safety authorization. Example settings are not calibrated process recommendations. Help → Robot Settings Help explains each field.

## View Settings

The View menu contains only View Settings. The dialog is resizable and supports maximize/restore. Model & Environment and Mesh Display open expanded by default; the other four categories start collapsed. Expand or collapse each vertically stacked category:

| Category | Controls |
|---|---|
| Model & Environment | Background, mesh surface, bounding box, grid lines |
| Path & Connectors | Forward and reverse pass colours, connector colour, pass thickness |
| Direction & Orientation | Travel arrow colour, tool orientation marker colour, arrow thickness |
| Waypoints | Colour, size and optional Custom waypoint ribbon controls (off by default) |
| Face Selection | Selected and excluded face colours |
| Mesh Display | Solid, Solid + Edges, Wireframe |

Press F11 or choose Maximize Mesh View in the viewport context menu to enlarge the mesh workspace; repeat to restore the ribbon and status bar. Ctrl+Home fits the model. Camera controls remain accessible from the viewport. Changes preview live. OK persists preferences, Cancel restores the previous preview, and Reset to defaults restores defaults for review. Marker colours are independent of path colours. Travel arrows indicate execution direction; orientation ticks indicate the geometric tool direction. Display → Show Connectors hides only connector lines, not trajectory data or validation. Help → View Settings Help describes the controls.

## Validation and limitations

The shared collision checker examines continuous painting and connector segments. Mesh Flow retains geometric checks and fail-closed export validation. Within-pass orientation measurements include full frame rotation; they do not prove robot reachability or connector orientation safety. Non-watertight meshes may make inside/outside classification indeterminate. Nozzle radius is a geometric approximation, not a full tool or swept-volume model.

Known open issues:
- Conform does not populate per-waypoint normals/tangents in its generator; the uniform directional offset can deviate from nearest-surface standoff on curved meshes.
- Approach speed is not integrated into current exporters.
- Global Mesh Flow OLP output is preview-only. No coating thickness, uniform deposition, joint limits, singularity, controller interpolation, fixture clearance or industrial safety certification is provided.

## Export formats

JSON and CSV provide neutral trajectory data; STL exports path-only geometry. OLP options include RoboDK CSV, Visual Components CSV, DELMIA APT, G-code, FANUC LS, ABB RAPID, Dürr TID/TIP and industrial process CSV where available. Controller-specific conventions and native export validation remain separate work. Do not execute unvalidated output on a robot.

## Testing

```powershell
python -m compileall app
python -m pytest tests -q -rs
```

Latest reported full Windows regression run: **194 passed, 2 failed, 6 skipped, 29 warnings** (6.72 seconds, before the latest settings correction). The two known Conform failures remain tracked without weakening their assertions. Six reference tests are skipped because `olp review details/` is absent locally. They require the original authorized ABB `Exercise_2.mod`, FANUC `S1_100.LS` and Dürr `Aleta_Ptras` and `xpos_test` reference programs. Do not commit client data or substitute invented reference fixtures. Warnings include VTK/NumPy shape deprecation and an intentionally degenerate Trimesh fixture. Run the full suite and manual UI checks after changes.

Reported manual acceptance passed startup, immediate import, all four modes, generation on a 150 MB workpiece, single robot settings and persistence, independent marker colours, and the final UI layout including maximized startup, short sweep labels and default expanded categories. The two Conform test failures, missing reference programs and full export/industrial validation remain open.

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

Improve Adaptive and Conform mathematics and trajectory quality; then review export formats, approach speed, controller conventions and optional reference tests. Industrial cell validation and dependency compatibility remain outstanding. Track development checkpoints in Git.

## License

Apache 2.0 — © 2026 Saketha Krishna B S, as stated in the previous README. Verify the intended LICENSE file before redistribution.
