# Factory workspace guide

[Home](../README.md) · [User guide](USER_GUIDE.md) · [Factory guide](FACTORY_GUIDE.md) · [Algorithms](ALGORITHM_REFERENCE.md) · [Technical reference](TECHNICAL_REFERENCE.md)

> Scope: committed V7.5 development checkpoint `6ac0204`. This is a geometric planning tool, not a production qualification. Historical results are not a fresh runtime test.

## V7.5 — mounting search and review

Mount Selected accepts a common specification or one per selected instance. Geometry reuse is keyed by source identity **and** mounting specification. A manually picked triangle applies to one workpiece. Candidate contact and support volume are checked; an adaptive fixture may be attempted. If automatic dimensions are used and support is infeasible or markedly off-centre, bounded alternative anchors are examined. Named sides stay fixed; Automatic may examine eligible sides. The score compares the horizontal support-post centre with the area-weighted geometric surface centre, normalized by horizontal spans. It is not a mass-centre or load calculation.

The selected proposal is placed at each instance's own anchor and arranged; cancellation or failure must not be interpreted as successful mounting. MNT-003 reports failure to establish a clear support configuration. Try another side, orientation, height or manual contact. Lock & Validate remains a separate review of the physical arrangement; hidden members are not removed from locked review by hiding them.

## Factory animation

Generate current routes for the mounted workpieces. Open Animation, choose All or Selected, and press Play.

Orange lines indicate local transit; blue lines indicate checked inter-workpiece transfers. Spray is OFF during transfers. Mesh Flow compares eligible exterior alternatives by distance.

If the status reports zero transfers, check the Coverage / Route Report. Missing or stale transfers are not invented by animation.

MP4 captures the visible live workspace, including visible mounting structures and floor. See the [animation guide](V74_ANIMATION_GUIDE.md).

[Mathematical reference](MATHEMATICAL_REFERENCE.md) — equations, symbols, units, tolerances and source functions.

**Historical Factory geometry baseline:** V7.2D.0-preview.1.1.1 — geometric export and scoped path-editing UI. [Release evidence](RELEASE_HISTORY.md#plan-d-retained-preview) · [C2 closeout](C2_CLOSEOUT.md) · [C3 handover](PHASE_C_HANDOVER.md). The C2 generation and physical-review contracts remain unchanged.

[README](../README.md) · [User guide](USER_GUIDE.md) · [Technical reference](TECHNICAL_REFERENCE.md) · [Algorithms](ALGORITHM_REFERENCE.md)

Factory Mode prepares independent workpieces in a common Z-up geometric workspace. Standard Mode remains the single-model path generation and export workspace. Factory is a virtual layout and fixture planner, not a mechanically engineered production cell.

## 1 · Import workpieces

```mermaid
flowchart LR
 A[Ctrl+M] --> B[Open models] --> C[Quantity and up-axis] --> D[Factory Setup]
```

Open STL, OBJ or STEP using Open, Ctrl+O, drag and drop, or Load Models.

Enter quantity (1–99) and source up-axis for each file.

Auto Detect applies source metadata when available, otherwise an estimate.

No unit verification is required.

Select one or more mesh workpieces in the ribbon to correct their source units when dimensions are wrong; embedded STEP/STP CAD scales are preserved.

Unlock and remove stands before changing physical scale.

Corrected source geometry is retained in the editable preview if it cannot fit a fixed floor.

The fixed floor is not enlarged silently; adjust its settings or the arrangement before locking.

A failed scale transaction retains the previous geometry and reports the reason in the status bar and Source Units tooltip.

STEP uses embedded CAD units and requests millimetre output from the Gmsh/OpenCASCADE importer. No second scale is applied to STEP. Geometry is converted once before preprocessing; identical instances share the normalized source mesh but retain independent transforms and settings.

Original files are unchanged. Cancel import between native loading operations.

## 2 · Factory Setup

```mermaid
flowchart LR
 A[Arrange] --> B[Mount] --> C[Review]
 B --> D[Replan group envelopes] --> B
 C --> E[Lock and validate]
```

Click **Factory Setup** in the ribbon.

Its resizable right panel keeps the viewport and existing Workpieces manager visible.

Choose the Arrange, Mount or Review tab.

Arrange edits update the viewport automatically; Reset restores default arrangement settings.

Mount settings are executed with Mount Selected.

Mount › and Go to Review navigate without regenerating geometry. Mount Selected executes the mounting settings once. A selection change reloads the mounting values; any discarded draft is announced.

Lock & Validate checks the actual committed geometry without requiring unused mounting edits to be executed. Closing Setup retains committed settings and any current mount draft. Unlock is available from any tab when positions are locked.

### Arrange

Choose Automatic or Custom.

Custom uses the initial column count and grid-snapped mouse movement and 45° rotation.

Enter a column gap (X) and row gap (Y), both in mm.

Default gaps are 300 mm; the automatic grid uses a fixed square (1:1) target rather than a user-facing proportions control.

The actual footprint depends on model and stand dimensions. Automatic layout tries stable import, footprint-area and longest-side orders. Custom columns preserve import order. For at least three items automatic layout considers at least two rows and columns.

Arrangement parameters update automatically. Custom preserves mouse-edited poses unless packing settings change; mounting and rotation use existing local spacing checks. The combined workpiece/fixture footprints determine spacing.

### Mount

Select workpieces in the manager or viewport (Select all in Mount includes hidden models). Automatic prefers a central support on the source bottom, then other permitted sides. Large elongated workpieces are not automatically mounted on their longitudinal ends.

Named sides preserve their requested direction, including an explicitly selected end.

Direction-facing candidates may be recessed behind the bounding-box extreme if the contact point is visible from that side.

For each side-plane dimension of at least 1000 mm, automatic/named contacts are constrained to its middle 60%.

If no suitable central candidate exists, select another side or deliberately use Pick Contact. To pick an actual source triangle, select one visible workpiece, click Pick Contact in the ribbon, and click its surface.

The source triangle is resolved with a cached VTK locator and loaded into the Mount tab. Pick Contact again cancels picking.

- Height is the distance from the floor to the reference contact point, not the lowest point of the body. With distributed inclined pads, their individual heights may differ. Roll X and Pitch Y tilt around that contact; use the Custom rotation ring for 45° floor yaw. The outward contact normal must stay within 75° of downward; invalid angles or floor/support penetration are rejected with a contextual message.
- Choose Pedestal, Dual post or Frame. Pedestals use one pad. Dual post spans the longer mounted horizontal dimension; dual-post/frame fixtures try two/four separated pads on proven coplanar regions, including separate planar ribs. The layout may retain a single shared central pad when a separated set does not fit. The support head is a convex transition to the inclined underside; the vertical posts end below it. Stand dimensions opens the optional base width/depth, post width and pad width fields; zero means Automatic. Conventional planar automatic pads can shrink down to 8 mm; adaptive contact columns use a 10 mm geometric floor and an independently sized main post (see the current mesh processing and review section). Neither case relaxes footprint proof. Explicit dimensions are preserved. A closed surface with no proven automatic pad is rejected; an open curved shell may receive a provisional pad for Review, not geometric approval. The bounded adaptive contact fallback described below can fit some curved footprints; mechanical load calculations are not provided. These dimensions are geometric proposals, not structural recommendations.
- **Paint mounting surface** is off by default. It controls mounting-surface target eligibility and cannot override physical obstruction. Mixed selections show a replacement warning; Mount Selected assigns the displayed mounting values to the selected models. Remove Stand affects selected mounted workpieces and restores their source-up-to-Z orientation and floor placement.
- Show Stands and Show Floor are compact Display checkboxes. The context-menu Show / Hide Stand affects selected fixtures. Hiding a workpiece also hides its stand. These controls change visualization only, not physical validation.

Mount Selected runs the bounded mounting proposal calculation in a background worker. Identical instances that share the same imported geometry and mounting request reuse one proposal; each instance still has its own placement and settings.

Factory Setup shows only **Calculating mounting…** and Cancel, not a candidate-count popup. The previous applied configuration is retained on cancellation or failure. A mount is a **provisional preview**, not a passed collision review.

Full interference and containment review is deferred to the Review stage; no exhaustive checked-fixture search is performed when mounting.

### Review

Click **Lock & Validate**. Locking includes every workpiece, even hidden ones, and freezes their physical positions before running the cancellable geometric review. A failed or uncertain result remains locked until explicitly unlocked; locking is not approval.

Review runs in a background worker with a concise inline Checking geometry… status and Cancel. The final VALID, INVALID, UNCERTAIN or NOT_CHECKED status and finding counts appear in the panel without an automatic popup.

Use Show Details to inspect the current grouped report, expand workpiece and component entries, or Copy Report to retain full text. Cancellation keeps positions locked but clears the review result to NOT_CHECKED.

Unlock to correct an invalid mounting. Unlock before importing, rearranging, rotating or mounting. Visibility changes on a locked layout never move the other models; removing a workpiece preserves remaining positions.

Validation checks combined XY envelope clearance, floor penetration, designated pad plane and full planar footprint coverage for every pad, unintended contact and containment samples.

Contact checks use a contact-centred coordinate frame, with a further translation to each pad centre for triangle-contact queries, to avoid layout-position and separated-pad numerical dependence.

Exposed patch edges inside the pad footprint, gaps, open shells, missing stands, zero requested clearance and unavailable/ambiguous geometry cannot be certified VALID. Definite violations are INVALID; unresolved cases are UNCERTAIN; edits invalidate the report (NOT_CHECKED).

VTK contact and convex-solid/containment checks remain active. During one review, identical source/fixture objects with the exact same rotation and Z translation can reuse their own-fixture geometric findings, with each instance identified separately.

Group clearance is always checked for every physical group, including hidden ones.

No cached result survives a new review.

Complex curved/open shells may receive a provisional stand and later report INVALID or UNCERTAIN; the adaptive fallback does not guarantee an interference-free fixture or certify missing contact.

There is no robot reachability, full tool sweep, exact minimum 3D distance, load rating, fixture stability or physical safety certification.

## 3 · Global and individual path settings

Choose **Global** to edit inheriting workpieces and future imports, or select one or more workpieces and choose **Selected** to edit mode, pitch or standoff directly in the ribbon. Differing values display **Mixed**; changing one field preserves the other settings. **Reset to Global** restores inheritance for the selected workpieces. Use Paint Regions / Direction for region, direction and sweep settings. Individual workpieces are marked [Individual] in the list. No ordinary parameter-editing dialog or Apply step is needed. Settings are disabled during generation. Mounting eligibility and regions remain independent per workpiece; visibility or workspace changes do not reset overrides.

Global parameters are not a combined global trajectory.

### Generate and inspect paths

After a current eligible locked review, select paint regions or Automatic (all eligible named directions) and click Generate Selected or Generate All.

Factory positive region selection differs from Standard Mesh Flow exclusion selection.

Adaptive and Conform support horizontal or vertical direction; Mesh Flow uses its existing automatic direction and sweep.

Each immutable workpiece job runs sequentially through the shared generation service; accepted results and eligible adjacent transfers appear incrementally.

Cancellation retains current accepted local results; stale results cannot publish.

Progress uses weighted stages and measured units or an indeterminate indication.

Connections displays local and blue inter-workpiece gun-OFF travel.

A missing checked transfer is an explicit gap, not a straight-line substitute.

Hidden physical objects and fixtures remain obstacles.

Use Direction arrows, Coverage and Coverage Report to inspect per-workpiece results, combined area-weighted coverage, travel lengths and gaps.

Grey is excluded/unselected, red missed, yellow partial and green covered.

Estimates use nominal pitch as the footprint convention, not a calibrated deposition model.

See [shared generation](C2_ALGORITHM.md) and [transfer planning](C22_TRANSFERS.md).

## 4 · Export the geometric preview

Factory exports JSON, CSV, spray-only STL and CAD DXF in world coordinates.

Choose Active, Selected or All workpieces and, for multiple models, Combined or Separate files.

Full Pack includes the eligible geometric formats and a manifest recording blocked formats and discontinuities.

Native robot and simulation formats remain blocked.

STL contains painting path and waypoint geometry, not the workpiece or connectors.

Exports require a current eligible review and current paths for the requested scope; stale results cannot be exported. Missing transfers remain explicit gaps. Full workspace project import/export (`.sgproj`), Save/Open, AutoSave, and Ctrl+Z are not available in this preview. The storage and action modules are internal foundations only; the later Preview 2 implementation was rolled back.

## 5 · Manage and view

Use Workpieces to toggle the resizable left sidebar.

Left-click selects; Ctrl+click toggles selection; Shift+click selects a list range.

Double-click fits the selection.

Right-click uses the current selection and groups Visibility, Geometry Type, Path Settings, Mounting and View commands.

The Factory Path menu exposes the existing generation and scoped editing commands.

Search filters names, not visibility.

Hide / Show acts on selected models; Show All stays in the manager. Isolate / Restore preserves previous visibility. Delete confirms removal and does not act during field editing. Unlocked preview compacts visible groups; locked positions remain fixed.

Home restores LEFT–TOP–FRONT. Fit All and Fit Selected include visible stands. Ctrl+O opens models, Ctrl+H opens recent models, Ctrl+Home fits visible models, Ctrl+M switches workspaces, and F11 maximizes/restores the mesh view. There is no Ctrl+W manager shortcut.

## Scope boundary

Factory paths and gun-off inter-body transfers are geometric previews.

Full-cell clearance, combined executable trajectories and Factory executable exports remain future phases.

Standard Mode retains its four path modes and existing validation/export gates.

Native Windows Qt/PyVista regression passed; a separate real STEP-file acceptance result has not been supplied.

Geometric validation is not physical robot qualification.

### Adaptive contact pads on curved surfaces

When automatic pad and post dimensions are used and a flat footprint cannot be established, Mount Selected can construct locally conforming pads from actual connected mesh triangles.

The post beneath each pad terminates at its own height; two/four independent pads may be used for Dual post/Frame.

The fallback searches only a bounded region and does not guarantee a feasible support. Explicit pad/post dimensions and manual contact picks retain their existing behavior. Review independently rechecks the adaptive footprint and the complete fixture.

A remaining INVALID or UNCERTAIN result is not a passed review; open meshes cannot receive containment certification. The mounting height remains the anchor height, not necessarily the height of every individual pad.

The existing inline background workflow and cancellation behavior are unchanged.

### V7.2B5.3 — Rotation-aware mounting (historical)

- Spatially indexed triangle footprint queries with exact bounding-box filtering.
- Geometry-scaled candidate search, independent contact-column supports and obstruction screening in the transformed frame.
- Bounded alternative proposals; unsuccessful fitting retains the prior workspace configuration rather than committing a known unsuitable fixture.
- Existing final validation and open-shell uncertainty remain unchanged. Manual/custom configurations can be rejected if a clear fixture cannot be established.
- Targeted headless regression: 236 passed, including 14 new tests (500 index comparisons, 500 analytical contact-height comparisons, and 12 rotated cuboid configurations). Expected full Windows regression: 628. Native acceptance remains pending.
- Bounded search and geometric centrality are heuristics, not guarantees of optimal or mechanically stable fixtures.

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

Mount Selected remains a provisional geometric proposal.

Lock & Validate checks the complete support assembly, the original surface and the locked arrangement.

Show Details now groups workpieces with expandable findings and topology components; Copy Report retains the full text. The Review panel reports eligibility for the current Factory geometric preview. VALID or topology-only UNCERTAIN may be eligible; executable Factory robot paths remain unavailable.

Any other uncertainty or invalid geometry blocks eligibility. No executable robot output is authorized by this review.

## 5 · Mesh repair and representation intent

Open Factory Settings and enable Automatic Mesh Repair (applies to subsequent imports; reimport existing models to rebuild their analysis). In the Workpieces context menu, Model representation offers Auto, Open surface and Solid while the layout is unlocked.

This declaration records modeling intent, not proof of watertightness and not a validation bypass. Exact repairs may look identical because vertex positions are preserved. Orange inferred closure patches, when present, cannot be picked as mounting contact or painted.

No orange patch is guaranteed for an open model.

## 6 · Interpreting the locked review

- VALID: normal geometric-preview eligibility when the review covers the current locked revision and no findings remain.
- UNCERTAIN with only explicit TOP-001 findings: restricted preview eligibility; solid containment unresolved.
- Any other uncertainty, INVALID, NOT_CHECKED or stale review: blocked. Unlock, correct geometry and validate again.

C2 implements geometric path generation and bounded inter-workpiece transfers, not executable export.

The front bumper is an open-surface candidate; do not declare a solid solely to suppress a warning.

Review the complete assembly visually and obtain independent mechanical and robot-cell verification before physical use.


## Stabilization candidate behavior

Bulk region edits preserve fields not explicitly changed. If the selection or its settings change during a dialog, reopen the dialog. Export requests are revalidated after destination selection. Existing geometric-only restrictions remain.
