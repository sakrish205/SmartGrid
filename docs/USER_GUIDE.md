# SmartGrid — Illustrated user guide

[README](../README.md) · [Technical reference](TECHNICAL_REFERENCE.md) · [Algorithm reference](ALGORITHM_REFERENCE.md) · [Closeout](RELEASE_HISTORY.md)

**Standard Mode** is the single-model path workflow described below. **Factory Mode** prepares multiple workpieces in a separate preview workspace; see the [Factory workspace guide](FACTORY_GUIDE.md). Ctrl+M switches modes; Ctrl+H opens Recent Models.

Start with a workpiece, generate a geometric spray trajectory, then inspect it before taking it into your OLP environment.

## Import and prepare

```mermaid
flowchart LR
 A[Open model] --> B[Confirm units and up axis] --> C[Choose mode and sides]
```

- Open STL, OBJ or STEP with Ctrl+O or drag and drop. File → Recent Models reopens successful imports; pin up to five, remove missing entries or clear history without deleting models.
- Confirm units and up-axis; coordinates are not automatically rescaled.
- Set nominal pitch and applicable standoff. Waypoint placement is automatic.

## Choose a mode

### Boundary Box

![Boundary Box conceptual geometry](images/boundary-box.svg)

**A quick planar reference.** Axis-aligned passes on a bounding-box face; lane step is 0.85 × nominal pitch.

**Planning sequence:** Selected bounding face → flat raster → endpoints.

- Includes checked sides; H/V direction. Ignores standoff.
- Does not follow the mesh; coverage display unavailable.

### Adaptive

![Adaptive conceptual geometry](images/adaptive.svg)

**Follow visible depth without changing the regional spray axis.** Samples first-visible surfaces and adjusts cross-pass spacing for inclination, with density capped before rounding.

**Planning sequence:** Visible depth → compensated spacing → depth-critical knots.

- Includes checked sides; H/V direction. Regional directional standoff.
- Deep or hidden surfaces can be excluded; spacing and clearance are sampled approximations.

### Conform

![Conform conceptual geometry](images/conform.svg)

**Follow changing surface shape and tool orientation.** The reference uses eligible mesh-plane slices and local spray axes. The planner may adapt individual lanes, fit validated local TCP chords, remove redundantly supported short strokes and improve fixed-end sequencing. Unaccepted candidates retain the reference; rejected intervals may remain.

**Planning sequence:** V6-derived slices → local spray axes → bounded geometry adaptation → candidate checks / reference fallback.

- Includes checked sides; H/V direction. Local-normal offset, subject to bounded correction.
- Rejected intervals can leave gaps; local orientation does not establish robot reachability.

### Mesh Flow

![Mesh Flow conceptual geometry](images/mesh-flow.svg)

**Plan across the exterior.** The directional exterior envelope and uniform raster family remain distinct from Conform. The planner may improve support fits or try a bounded uniform shifted family in eligible fragmented regions. Candidate quality, sampled coverage and existing geometry/export gates remain mandatory; otherwise retain the reference or report failure.

**Planning sequence:** Exterior ownership → directional envelope → uniform raster/support fits → candidate and route validation.

- Excludes checked sides; none selected means all eligible sides. Positive directional standoff required.
- Directional offset is not nearest-surface distance. Failed validation can reject routes; global OLP remains preview-only.

## Generate and inspect

```mermaid
flowchart LR
 A[Set pitch and standoff] --> B[Generate] --> C[Inspect passes and transfers]
```

Use Ctrl+G or F5. Regenerate when geometric settings change. Inspect waypoints, direction and orientation, and show connectors when reviewing travel. Coverage is available for Adaptive, Conform and Mesh Flow; green is covered, yellow partial, red missed, grey excluded/unselected. Help → Coverage Report explains the estimate. Nominal pitch is not a calibrated spray footprint. Clearance approximates the nozzle, not the complete robot.

### Display controls

Grid OFF hides Conform reference/standoff planes and Adaptive reference/grid overlays. Show Connectors OFF hides connector lines and connector-only waypoint markers; paint waypoints remain subject to the waypoint setting. The compact ViewCube provides camera navigation; Home restores the isometric orientation. Narrow projected face labels may be omitted; hover for identification.

### Read the coverage report

Compare eligible area, excluded/uncertain area and uncovered area, not only the rounded percentage. Rejected chain lengths are not uncovered surface areas. Keep the same mesh, region, pitch and standoff for comparisons. Coverage is a sampled estimate, not a coating or collision certificate.

## Export and validate

```mermaid
flowchart LR
 A[Resolve findings] --> B[Select export format] --> C[Validate in target cell]
```

- JSON/CSV: neutral TCP and orientation data; coordinates in mm, speed in mm/min. Neutral speed reflects generation-time metadata.
- OLP: use saved profile speed, custom fixed speed or optional curvature-based Auto (400–500 mm/s). New profiles default to 450 mm/s; saved values remain authoritative. Native programs are review templates. Global Mesh Flow OLP remains preview-only.
- Export Mesh: direct STL save, path and waypoint geometry together, excluding connectors and workpiece. Export → STL Export Settings edits remembered diameters (3 mm / 6 mm defaults).
- Full Pack ZIP: Full Pack ZIP bundles JSON, CSV, spray-only STL and permitted OLP outputs into folders, with manifest.json listing exported and blocked formats. Existing export gates still apply; global Mesh Flow OLP remains preview-only.
- Robot Settings: standoff, spray speed, orientation threshold and nozzle radius; approach speed is saved but not exported. Regenerate after changing generation settings.

Do not execute unvalidated outputs. Actual gun timing, reachability, joint limits, fixture clearance, full tool swept volume and coating quality need independent validation.

## Help inside SmartGrid

Use Help → How to Use SmartGrid, Path Modes Guide, Path Generation Formulas, Robot Settings Help, View Settings Help or Coverage Report. The formula page retains detailed implemented equations. See the technical reference for conventions and limitations.
