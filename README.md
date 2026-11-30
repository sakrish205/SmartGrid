<p align="center">
  <img src="app/ui/icons/logo.png" height="140" alt="SmartGrid logo">
</p>

# SmartGrid — Robotic Spray Toolpath Planner

**Computational manufacturing · Robotic process planning · 3D geometry**

SmartGrid is an offline Windows desktop application for planning spray-paint trajectories on STL, OBJ and STEP workpieces. It combines geometric path generation, interactive 3D visualization, robot process profiles, clearance checks and trajectory export for downstream offline programming (OLP).

[![Python](https://img.shields.io/badge/Python-3.12-blue)](https://www.python.org/)
[![PySide6](https://img.shields.io/badge/GUI-PySide6-green)](https://pypi.org/project/PySide6/)
[![Mesh Flow](https://img.shields.io/badge/Mesh%20Flow-V5.4-blue)]()

**Development checkpoint:** Mesh Flow V5.4 stabilization. This label identifies the Mesh Flow release series, not a change to the application's independent version numbering. The application is a geometric planning tool, not a certified robot controller.

## Features

- STL and OBJ import; STEP tessellation using gmsh.
- Six named surface regions with configurable up-axis.
- Four path modes: Boundary Box, Adaptive, Conform and Mesh Flow.
- Configurable pitch, standoff, speed and waypoint spacing.
- Robot process profiles and surface-normal-based tool orientation.
- 3D mesh, painting paths, air transfers, waypoints and orientation visualization.
- Background generation and geometry validation, with batched route rendering.
- JSON, CSV, OLP and path-only STL export, subject to applicable validation gates.

## Installation (Windows)

Use Python 3.12 and install the dependencies from the project root:

```powershell
python -m pip install -r requirements.txt
python main.py
```

Alternatively, launch `run.bat`. A local virtual environment is recommended. No cloud service or GPU compute dependency is required.

## Workflow

1. Open the workpiece mesh and confirm its units and up-axis.
2. Select or configure the robot process profile, including standoff, speed and orientation limits.
3. Choose the path mode and intended painting regions.
4. Set pitch and waypoint spacing. Mesh Flow requires positive standoff and uses automatic direction selection.
5. Generate the trajectory and review the painting passes, air moves and validation results.
6. Export only when the required checks have completed successfully. Validate the trajectory in the target robot cell before physical execution.

### Path modes

| Mode | Strategy | Region selection | Direction |
|---|---|---|---|
| Boundary Box | Axis-aligned bounding-box raster | Include selected sides | H/V |
| Adaptive | Surface-adapted straight raster passes | Include selected sides | H/V |
| Conform | Surface-following raster | Include selected sides | H/V |
| Mesh Flow | Geometry-driven exterior raster with global sequencing | Exclude selected sides | Automatic |

Mesh Flow uses **negative selection**: checked regions are excluded from painting. For example, exclude BOTTOM to request the other eligible exterior sides. All excludes every region; None means no region exclusions. In the other three modes, selection includes the named sides. Region labels are relative to the configured model axes.

Pitch is centre-to-centre lane spacing, not necessarily the physical spray footprint diameter. Determine physical overlap and coating requirements from the calibrated paint process. Use positive, process-appropriate standoff; a preview value is not a production setting.

## Mesh Flow V5.4

The current planner uses a shared geometry context, exclusive regional face ownership, geometry-driven raster direction selection, lane slicing and fitting, stroke ordering, exterior connectors and global continuity checks. It retains a single global painting sequence for the eligible regions. Painting-centreline intersection and partial-overlap checks reject unresolved conflicting routes; they do not guarantee uniform deposition.

### Stabilization changes

- V5: integrated global planning into the GUI, added overlap checks, and improved shared application rendering and state handling.
- V5.1: robust closest-point handling for degenerate triangle geometry.
- V5.2: cached clearance queries, bounded cooperative search and stage diagnostics.
- V5.3: bounded exterior inter-region transfers rather than exhaustive visibility-graph evaluation.
- V5.4: optimized lane slicing and pilot-geometry reuse; robust continuous painting and connector segment checks; UI text and direction-control corrections; generation and collision timing diagnostics.

The Boundary Box, Adaptive and Conform mathematical generators were retained through this upgrade. Shared rendering and collision-check changes apply across modes.

### Visualization

Mesh Flow uses blue and red painting passes, pink air transfers and yellow waypoints. Review validation warnings separately from direction colours. The proposed Show/Hide Connectors control is future work; hiding travel must never remove it from the trajectory or its validation.

## Robot settings and orientation

Robot profiles store process parameters used for planning and validation, including speed, standoff, gun dimensions and angle limits. Surface normals and path tangents provide geometric orientation information where supported by the selected generator and exporter. The approach direction, TCP axes and coordinate conventions must be checked against the actual tool and robot controller. Profile selection is not a substitute for robot inverse kinematics, calibrated TCP/workobject definitions or a complete collision model.

## Validation and limitations

V5.4 addresses degenerate triangle calculations and checks continuous painting and connector segments in the shared collision checker. Mesh Flow also retains its geometric safety checks and export gate. Open or non-watertight meshes may make inside/outside classification indeterminate. Rejected intervals can leave coverage incomplete and must be reviewed.

SmartGrid does not certify robot reachability, joint limits, singularities, controller interpolation, swept tool/robot volume, fixture clearance, coating thickness or spray deposition. Long air transfers, fragmentation and painting straightness remain optimization areas. No universal runtime or coverage guarantee is made.

## Export formats

| Format | Purpose |
|---|---|
| JSON / CSV | Neutral trajectory data |
| RoboDK CSV | Curve import with geometric direction data |
| Visual Components CSV | Process sequence and trigger information |
| DELMIA APT | Trajectory representation for downstream post-processing |
| G-code | Cartesian motion representation; controller-specific orientation integration required |
| FANUC LS, ABB RAPID, Dürr TID/TIP, industrial process CSV | Native-format exporter development documented in the earlier v1.11 release notes |
| STL | Path-only tube geometry for visualization |

Confirm available export options and their supported fields in the installed application. Native-format output still requires controller-specific verification and applicable safety gates. Connector moves are non-painting travel; export semantics depend on the format.

## Testing

From the project root:

```powershell
python -m compileall app
python verify_smartgrid_v5.py
python verify_smartgrid_v54.py
```

Additional regression tests are in `tests/` and can be run with `python -m pytest`. The complete test suite has not been re-run for this documentation update. `benchmark_smartgrid_v5.py` provides a local benchmark harness.

V5.4 focused and original V5 synthetic preflight tests passed on the user's Windows installation. The user reported successful application testing with no issues at this checkpoint. Controlled development tests reported matching geometry for 226 tested lanes and a dense-plate generation time of 1.981 s versus 2.477 s for V5.3; these are not guaranteed real-workpiece timings. Large complex workpieces, exact coating coverage and physical robot safety remain separate validation tasks.

## Project structure

```text
SmartGrid/
├── main.py
├── run.bat
├── requirements.txt
├── app/
│   ├── main_window.py
│   ├── mesh/          # import, preprocessing, region classification
│   ├── path/          # shared path models, generators, collision and orientation
│   ├── meshflow/      # geometry, spatial index, raster planning, global route and safety
│   ├── robot/         # process profiles and profile dialog
│   ├── reference/     # reference parsers and metrics
│   ├── export/        # trajectory and mesh exporters
│   └── ui/            # ribbon, viewer, display settings and icons
├── models/            # application mesh model source
├── tests/             # regression tests and fixtures
├── verify_smartgrid_v4.py
├── verify_smartgrid_v5.py
├── verify_smartgrid_v54.py
└── benchmark_smartgrid_v5.py
```

## Technology stack

Python 3.12, PySide6, PyVista/VTK, Trimesh, NumPy, SciPy, gmsh and pytest. See `requirements.txt` for dependency constraints.

## Next development priorities

- Display-only connector visibility toggle for all modes.
- Robot profile and TCP orientation review.
- Reduce unnecessary air travel, stroke fragmentation and redundant waypoints.
- Continue profiling large industrial workpieces and verifying exporter behavior.

## License

Apache 2.0 — © 2026 Saketha Krishna B S (as stated in the previous README). A LICENSE file was not present in the audited tracked-file list; add or verify the intended license text before redistribution.
