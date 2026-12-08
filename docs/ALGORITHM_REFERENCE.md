# SmartGrid V7.1 — Algorithm reference

[README](../README.md) · [User guide](USER_GUIDE.md) · [Technical reference](TECHNICAL_REFERENCE.md) · [V7.1 closeout](RELEASE_HISTORY.md)

V7.1 closes at V7.1.3 R6. Four path modes remain available. The V6-derived raster foundation is retained; Conform and Mesh Flow use different geometric constructions with bounded optional adaptations. This is a description of the implemented algorithms, not a claim that every component has an optimal path.

## 1. Shared planning concepts

The selected region defines a scan frame: outward axis **n**, sweep direction **d**, and cross-pass direction **s**. Pitch P and standoff h are expressed in mm. The raster is the primary pattern; automatic waypoints represent geometric or orientation-critical points, not fixed-distance robot targets. Mesh sampling is distinct from exported waypoint spacing.

```mermaid
flowchart LR
 A[Region and scan frame] --> B[Mode-specific construction]
 B --> C[Geometric checks]
 C --> D[Passes and transfers]
 D --> E[Coverage review and export gates]
```

## 2. Boundary Box — planar reference

![Boundary Box](images/boundary-box.svg)

Construct an axis-aligned raster on the selected bounding face, with lane step 0.85P. Use endpoints and the selected H/V direction. Standoff is ignored. This is not a surface-conforming path; the coverage overlay is unavailable.

## 3. Adaptive — visible depth

![Adaptive](images/adaptive.svg)

Use a fixed regional outward axis. Sample the first visible surface and compensate cross-pass density for surface inclination. The sampled metric is g = min(2, sqrt(1 + ((m·s)/(m·n))²)), where m is a local visible normal. Integrate the metric across the region, then distribute centred lanes in integrated distance. TCP = Q + hn for surface target Q. Preserve depth-critical knots and eligible intervals. Hidden surfaces, steep returns and open-shell heuristics can leave gaps. Adaptive is not Conform and does not use its R5/R6 optional optimizer.

## 4. Conform — local-normal construction

![Conform](images/conform.svg)

The V6-derived reference uses centred mesh-plane slices with N = max(1, ceil(W/P − 1e−10)), q = W/N and slice coordinate lo + (k+0.5)q. Intersect and stitch eligible surface intervals; offset along local spray axes; retain profile- and orientation-critical knots. Bounded outward axis correction may recover otherwise invalid intervals; existing standoff and visibility checks remain mandatory.

R5/R6 uses bounded optional adaptation only on suitable fragmented or oscillating regions (2–32 lane records, 2–128 passes in the regional planner). It can evaluate local lane adjustments, source-link or target-chord fits, removal of locally supported redundant short strokes or terminal hooks, and fixed-end local zone ordering. A lane move is bounded by a quarter of the original step; maximum spacing and half-pitch edge bounds are checked. Explicit sweep direction is retained. No spray-on bridge is invented across known openings.

```mermaid
flowchart TD
 A[V6-derived slice route] --> B{Optional adaptation warranted?}
 B -- No --> C[Reference route]
 B -- Yes --> D[Bounded local changes]
 D --> E{New motion, quality and sample checks pass?}
 E -- No --> C
 E -- Yes --> F[Accepted candidate]
```

Source modules: `app/path/conform_refinement.py`, `r5_conform.py`, `r5_conform_planner.py`, `r5_math.py`, `r5_zones.py`, `r5_witness.py`. R6 caches unchanged pass scores for a single invocation. Multi-region assembly separately checks changes against reference routes. A fallback retains the V6-derived reference, subject to existing validation; it does not certify the reference as safe.

## 5. Mesh Flow — directional exterior envelope

![Mesh Flow](images/mesh-flow.svg)

Mesh Flow assigns exterior ownership, estimates a regional direction, evaluates raster support, constructs exact directional visible profiles, fits piecewise-linear support segments and sequences passes and regional transfers. Explicit direction constraints remain in force when supplied. The regional spray axis is distinct from Conform's varying local orientation. Standoff is positive and directional, not nearest-surface distance. Fit tolerance is min(5 mm, 0.1h); existing geometric and export gates remain authoritative.

The V6-derived centred uniform family is retained. For eligible fragmented named regions with automatic waypoint placement and 2–128 passes, R5/R6 may attempt improved directional support fits, or one bounded alternative uniform shifted family if no support-only candidate succeeds. No nonuniform Mesh Flow lane family is introduced. Regional/global checks reject worse or invalid candidates and retain the reference where allowed. Global assembly may fail rather than bypass deadlines, clearance or export validation.

Source modules: `app/meshflow/core_generator.py`, `curve_conditioner.py`, `surface_intersector.py`, `lane_planner.py`, `r5_support.py`, `global_route_planner.py`, `transition_planner.py`, `safety_validator.py`, `export_gate.py`. R6 does not replace the Mesh Flow core from R5.

## 6. Two-stage candidate verification

**Geometry and motion:** existing mode-specific checks, target visibility, standoff, newly introduced motion clearance and applicable frame/route checks. NewMotionGuard checks changed motion relative to the reference; it is not a full robot swept-volume certificate.

**Sampled quality:** candidate comparison rejects increases in stroke count, backward motion, peak/cumulative direction turning, peak/cumulative spray-axis turning or transfer length (within numerical tolerance), and requires an improvement in a tracked quality metric. A sampled footprint witness protects previously hit samples; final independent coverage evaluation uses global nearest-12 target samples, canonical eligible faces where applicable, and unrounded percentages. R6 uses an exact sorted-axis AABB broad phase for the incremental witness and cached per-pass scoring, followed by the uncached final comparison. The two checks are complementary software checks, not independent safety authorities or certification.

Coverage uses seven barycentric samples per eligible face. Target track = TCP − hn, track sampling spacing at most P/12, radius P/2, normal compatibility threshold dot > 0.5 (unsigned for applicable Mesh Flow estimates). Covered area = sum(face area × hit fraction). The result is an approximation: no coating simulation, complete occlusion analysis, robot kinematics or physical gun timing. A rounded percentage is not evidence of identical samples. Rejected intervals and uncovered areas must be reviewed.

## 7. Display, export and known limitations

Grid OFF hides Conform reference/standoff planes and Adaptive reference/grid overlays. Show Connectors OFF hides connector lines and connector-only waypoint markers, while paint waypoints remain subject to the waypoint setting. These are presentation changes only. The ViewCube is a compact masked overlay; narrow labels use hover feedback instead of clipped text. Native renderer stacking must be checked on Windows.

JSON/CSV preserve trajectory data. STL is spray-only reference geometry with remembered 3/6 mm defaults. Full Pack ZIP bundles existing exporters and records blocked formats in its manifest; it does not bypass Mesh Flow gates. Global Mesh Flow OLP is preview-only. Native robot output is for review, never unvalidated execution.

R6 preserves the locally tested R5 path construction; no universal smoothing or runtime improvement is claimed. Whole-car, other component and physical robot acceptance remain separate engineering tasks. Factory Mode and multi-model planning belong to V7.2, not V7.1.
