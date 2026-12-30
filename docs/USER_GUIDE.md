# SmartGrid — Illustrated user guide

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

## Animation and video

Generate a route, then open the bottom chevron or use Ctrl+Shift+A. Press Space to play or pause the active animation.

Use Stop to restore the scene, Restart to replay, and Close to end the preview. Collapse the panel without stopping playback.

Export Video captures Current View and shows live painting progression. See the [animation guide](V74_ANIMATION_GUIDE.md) for settings, encoder requirements and limitations.

[Mathematical reference](MATHEMATICAL_REFERENCE.md) — equations, symbols, units, tolerances and source functions.

**Historical Factory geometry baseline:** V7.2D.0-preview.1.1.1 — geometric export and scoped path-editing UI. [Release evidence](RELEASE_HISTORY.md#plan-d-retained-preview) · [C2 closeout](C2_CLOSEOUT.md) · [C3 handover](PHASE_C_HANDOVER.md). The C2 generation and physical-review contracts remain unchanged.

[README](../README.md) · [Technical reference](TECHNICAL_REFERENCE.md) · [Algorithm reference](ALGORITHM_REFERENCE.md) · [Closeout](RELEASE_HISTORY.md)

**Standard Mode** is the single-model path workflow described below. **Factory Mode** prepares multiple workpieces in a separate workspace, with Automatic or Custom arrangement, virtual stands, automatic source units and shared geometric path generation. Use Factory Setup (Arrange → Mount → Review) and global path settings with per-workpiece overrides; see the [Factory workspace guide](FACTORY_GUIDE.md).

Ctrl+M switches modes; Ctrl+H opens Recent Models.

Start with a workpiece, generate a geometric spray trajectory, then inspect it before taking it into your OLP environment.

## Import and prepare

```mermaid
flowchart LR
 A[Open model] --> B[Auto units and choose up-axis] --> C[Choose mode and sides]
```

- Open STL, OBJ or STEP with Ctrl+O or drag and drop. File → Recent Models reopens successful imports; pin up to five, remove missing entries or clear history without deleting models.
- Choose up-axis; units are detected or estimated and normalized to mm. Correct Parameters → Unit if the physical dimensions are wrong. No confirmation is required.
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

**Plan across the exterior.** The directional exterior envelope and uniform raster family remain distinct from Conform. The planner may improve support fits or try a bounded uniform shifted family in eligible fragmented regions.

Candidate quality, sampled coverage and existing geometry/export gates remain mandatory; otherwise retain the reference or report failure.

**Planning sequence:** Exterior ownership → directional envelope → uniform raster/support fits → candidate and route validation.

- Excludes checked sides; none selected means all eligible sides. Positive directional standoff required.
- Directional offset is not nearest-surface distance. Failed validation can reject routes; global OLP remains preview-only.

## Generate and inspect

```mermaid
flowchart LR
 A[Set pitch and standoff] --> B[Generate] --> C[Inspect passes and transfers]
```

Use Ctrl+G or F5. Regenerate when geometric settings change. Inspect waypoints, direction and orientation, and show connectors when reviewing travel. Coverage is available for Adaptive, Conform and Mesh Flow; green is covered, yellow partial, red missed, grey excluded/unselected.

Help → Coverage Report explains the estimate. Nominal pitch is not a calibrated spray footprint. Clearance approximates the nozzle, not the complete robot.

### Display controls

Grid OFF hides Conform reference/standoff planes and Adaptive reference/grid overlays. Show Connectors OFF hides connector lines and connector-only waypoint markers; paint waypoints remain subject to the waypoint setting. The compact ViewCube provides camera navigation; Home restores the isometric orientation.

Narrow projected face labels may be omitted; hover for identification.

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

### Earlier topology processing (historical baseline)

Automatic Mesh Repair in Factory Settings applies to subsequent imports. Exact-coordinate cleanup and component winding correction operate on an auxiliary containment representation. Original source files and contact, paint and interference triangles are retained.

Small inferred boundary caps are diagnostic only, not proof of a closed source solid. Closed oriented components are checked independently; detached fragments outside the reviewed fixture scope remain in surface checks. Large openings and ambiguous non-manifold geometry remain unresolved.

Global self-intersection is not exhaustively certified. Workpiece topology summaries and detailed review reports describe remaining defects and repair outcomes. Directional mounting uses bounded alternative contact seeds. Geometric review is not mechanical certification.

### Current Factory mesh processing and review

Keep Automatic Mesh Repair enabled in Factory Mode Settings and reimport the original files to see reconstructed working geometry.

Exact seam and independent connectivity repairs do not move original vertices.

Any orange closure patches are diagnostic display only and are excluded from paint targets and mounting picks.

Not every open shell can be made into a reliable closed solid. Use the workpiece context menu → Model representation if the CAD intent is known; Auto is the default, and declaring a surface does not remove containment uncertainty.

Automatic adaptive fixtures retain their independently calculated main post width.

A narrower contact pad may connect through a separate tapered adapter.

Mount Selected creates a provisional geometric proposal.

Lock & Validate checks the complete support assembly, the original surface and the locked arrangement.

Show Details now groups workpieces with expandable findings and topology components; Copy Report retains the full text. The Review panel reports eligibility for the current Factory geometric preview. VALID or topology-only UNCERTAIN may be eligible; executable Factory export remains unavailable.

Any other uncertainty or invalid geometry blocks eligibility. No executable robot output is authorized by this review.

## Factory quick start — current workflow

1. Switch with Ctrl+M; import models and quantities; choose up-axis and correct Source Units only if needed.
2. In Factory Settings, keep Automatic Mesh Repair enabled for subsequent imports. Use Model representation in the unlocked Workpieces context menu to record intended surface/solid type if known.
3. Arrange with Automatic or Custom and physical gaps (immediate updates); choose a mount direction, stand type, height and orientation; Mount Selected creates a provisional fixture.
4. Inspect the post, pad and adapter, then Lock & Validate. Open Show Details and expand findings; Copy Report for support.
5. If the result is INVALID or uncertainty is not exclusively TOP-001, correct the arrangement before further planning. Topology-only uncertainty supports restricted geometric preview eligibility, not executable export.

The Factory workflow is documented in the [Factory guide](FACTORY_GUIDE.md). Standard Mode still provides the four existing path modes and its established export gates. After eligible review, edit the Global or Selected ribbon scope, then select regions and Generate Selected / All. Mixed values are displayed for differing selected settings; edit only the intended field or Reset to Global. Inspect coverage, blue connections and reported gaps. Factory exports JSON, CSV, spray-only STL and CAD DXF in world coordinates. Choose Active, Selected or All workpieces and, for multiple models, Combined or Separate files. Full Pack includes the eligible geometric formats and a manifest recording blocked formats and discontinuities. Native robot and simulation formats remain blocked. STL contains painting path and waypoint geometry, not the workpiece or connectors. Full workspace project import/export (`.sgproj`), Save/Open, AutoSave, and Ctrl+Z are not available in this preview. The storage and action modules are internal foundations only; the later Preview 2 implementation was rolled back.


## Stabilization candidate behavior

Regenerate after changing route inputs. Export is unavailable during conflicting operations. Motion output is blocked when the applicable clearance check is failed, flagged, pending or stale. Closing waits for active native work to finish rather than destroying running workers.
