# SmartGrid — Implemented algorithm reference

[README](../README.md) · [User guide](USER_GUIDE.md) · [Technical reference](TECHNICAL_REFERENCE.md) · [Factory guide](FACTORY_GUIDE.md) · [Release history](RELEASE_HISTORY.md)

This reference describes the Standard planning engine at the V7.1.3 R6 checkpoint and the Factory preview algorithms introduced through V7.2A5.1. Equations below describe implemented geometric constructions or explicitly identified mathematical interpretations. Pseudocode is explanatory, not executable source. No result establishes physical robot reachability, coating quality or production safety.

## 1. Notation and planning pipeline

| Symbol | Meaning |
|---|---|
| $Q$ | Surface target, in model/world coordinates |
| $T$ | Tool centre point (TCP) |
| $P$ | Nominal pitch in mm, also assumed footprint width in coverage review |
| $h$ | Standoff in mm |
| $n$ | Regional outward unit axis |
| $m$ | Local surface normal or stored spray axis, as specified |
| $d,s$ | Sweep and cross-pass directions |
| $W$ | Span along the cross-pass direction |

Confirm source units before planning; imported coordinates are not automatically rescaled. The surface sampling resolution is not a fixed exported waypoint interval.

```mermaid
flowchart LR
 A[Mesh and eligible regions] --> B[Mode-specific raster or slices]
 B --> C[Geometry checks and waypoint fitting]
 C --> D[Passes and transfers]
 D --> E[Coverage and export gates]
```

For a polyline with points $T_i$, its geometric length is $L=\sum_i\|T_{i+1}-T_i\|$. Spray and connector lengths are separate. Length divided by constant speed is an ideal linear-motion estimate, not controller cycle time.

## 2. Boundary Box — planar reference

![Boundary Box](images/boundary-box.svg)

**Inputs:** selected named sides, nominal pitch, H/V direction, mesh bounds. **Output:** axis-aligned planar passes using endpoints.

$$\Delta=0.85P$$

Construct parallel lanes on each selected bounding face using this nominal step; alternate traversal to form a serpentine pattern. Standoff is ignored. Boundary Box deliberately does not conform to the mesh and does not support coverage display.

```text
for each included bounding-box side:
    construct planar raster in the selected H/V direction
    emit alternating endpoint passes
assemble regional routes and connectors
```

Source: [`app/path/generator.py`](../app/path/generator.py), route-generation entry point `generate_route`. The equation specifies spacing, not an assertion that every edge margin is identical.

## 3. Adaptive — regional-axis surface following

![Adaptive](images/adaptive.svg)

**Inputs:** included regions, H/V direction, pitch, standoff, mesh geometry. **Output:** continuous visible intervals with regional-axis offsets and depth-critical waypoints.

For a local visible normal $m$, the sampled cross-pass metric is

$$g=\min\left(2,\sqrt{1+\left(\frac{m\cdot s}{m\cdot n}\right)^2}\right).$$

The ratio expresses surface slope in the cross-pass direction where the visible normal is suitable. The cap bounds density before integer rounding. The implementation samples nine along-pass stations per strip, takes the maximum metric, and distributes centred lanes in integrated metric distance. Conceptually, $G(u)=\int_{u_0}^u g(t)\,dt$; the implementation uses sampled integration, not an analytic integral. Flat surfaces give $g=1$; an uncapped slope of one gives $g=\sqrt2$.

$$T=Q+hn,\qquad \epsilon_z=\max(10^{-8},\min(0.5,0.05h))\ \text{mm}.$$

The depth tolerance governs retention of sampled interior knots; endpoints and necessary nonmonotonic source knots are preserved. The offset is along a fixed regional axis, not the local normal.

```text
for each included region:
    find eligible forward-facing, first-visible targets
    estimate strip metrics and centred cross-pass lanes
    split each lane into continuous eligible intervals
    apply regional standoff and retain depth-critical knots
    assemble alternating passes; validate positive-standoff motion
```

Whole-mesh first-hit queries and the selected-half open-shell heuristic can exclude legitimate deep surfaces. No spray-on bridge across a known opening is implied. The metric is a sampled compensation, not a calibrated paint deposition model. Adaptive does not use the Conform optional optimizer.

Source entry: [`app/path/generator.py`](../app/path/generator.py); shared coverage: [`app/path/face_grid_coverage.py`](../app/path/face_grid_coverage.py). See in-app Path Generation Formulas for the existing detailed Adaptive conventions.

## 4. Conform — mesh-plane slices and local spray axes

![Conform](images/conform.svg)

**Inputs:** included regions, H/V direction, pitch, standoff and local geometry. **Output:** eligible slice chains offset along local spray axes.

Reference lane family:

$$N=\max(1,\lceil W/P-10^{-10}\rceil),\quad q=W/N,\quad s_k=s_{\min}+(k+0.5)q,\quad 0\le k<N.$$

A slice plane is $s\cdot X=s_k$ in a consistent projected coordinate frame. For an edge from $A$ to $B$, define signed plane distances $a=s\cdot A-s_k$, $b=s\cdot B-s_k$. The generic intersection formula is $X=A+\frac{a}{a-b}(B-A)$ when the edge crosses and $a\ne b$. This is a mathematical explanation of slicing, not a claim about a particular library routine or its coplanar-edge policy.

$$T_i=Q_i+h m_i.$$

Initially $m_i$ is the local slice aim. A bounded outward correction may change the stored spray axis without moving the source target. Nominal recovery is limited to 15 degrees and the configured orientation-change setting; existing target visibility and standoff checks are repeated. Previously accepted source intervals must remain accepted. Failed chains can be subdivided to recover valid subintervals; invalid intervals stay rejected.

```text
build centred slice planes
intersect and stitch eligible mesh intervals
apply local aim offset; retain profile/normal-critical knots
validate or subdivide failed intervals
try bounded optional candidate only when eligible
retain accepted candidate or reference under existing gates
```

### Optional pattern-preserving adaptation

The regional planner considers suitable fragmented or oscillating regions with 2–32 lane records and 2–128 passes. A lane move is bounded by one quarter of the reference step; maximum spacing and half-pitch edge bounds remain checked. Explicit direction and regional entry/exit endpoints are retained. Source-link/target-chord fits, locally supported redundant short-stroke or terminal-hook removal and fixed-end zone sequencing are candidate operations, not guaranteed improvements.

The source-aim regularizer in `r5_math.average_source_aim` integrates normals over source arc length rather than vertex count. For source cumulative distance $l_i=\sum_{j<i}\|Q_{j+1}-Q_j\|$, it integrates the piecewise-linear normal field over the clipped interval $[l_i-r,l_i+r]$ and normalizes the integral. The proposal is capped relative to the original normal by $\min(\theta_{configured},15^\circ)$ and must remain in the selected hemisphere. Degenerate cases retain the original aim. Whole-mesh validation remains mandatory.

```mermaid
flowchart TD
 A[Reference slice route] --> B{Adaptation eligible?}
 B -- No --> C[Reference]
 B -- Yes --> D[Bounded candidate]
 D --> E{Geometry and quality accepted?}
 E -- No --> C
 E -- Yes --> F[Candidate]
```

Sources: [`conform_refinement.py`](../app/path/conform_refinement.py), [`r5_math.py`](../app/path/r5_math.py), `app/path/r5_conform.py`, `r5_conform_planner.py`, `r5_zones.py`, `r5_witness.py`. R6 caches unchanged pass scores per invocation; multi-region assembly separately checks changes against reference routes.

## 5. Mesh Flow — directional exterior envelope

![Mesh Flow](images/mesh-flow.svg)

**Inputs:** exterior eligibility (checked regions excluded), explicit or supported automatic direction, positive pitch and directional standoff. **Output:** directional exterior fitted passes and validated transfers, or failure.

`lane_planner.generate_lane_planes` computes the reference point $p_0$ as the mean of region triangle centroids and projects the region vertices onto its spacing axis $s$. For projected extrema $s_{min},s_{max}$:

$$W=s_{max}-s_{min},\quad N=\max(1,\lceil W/P\rceil),\quad q=W/N$$
$$o_k=p_0+(s_{min}+(k+0.5)q)s,\quad s\cdot(X-o_k)=0.$$

The runtime implementation uses ceiling and centred planes (not the older floor-plus-one formula in the module header). More than 100,000 lanes is rejected by this helper. `resolve_lane_pitch` also supports explicitly calibrated width/overlap input $P=w(1-o)$ with $0\le o<1$, or a calibrated reference pitch; this is a helper capability, not a claim that every strategy is exposed in the GUI.

Directional standoff uses the regional spray axis, not nearest-surface distance. Reference fit tolerance is $\min(5\text{ mm},0.1h)$. For a continuous monotone profile with feasible support intervals $[L_j,U_j]$, a line through $(x_i,y_i)$ must satisfy

$$\max_{j>i}\frac{L_j-y_i}{x_j-x_i}\le a\le\min_{j>i}\frac{U_j-y_i}{x_j-x_i}.$$

This is the slope-corridor calculation in `r5_math.corridor_knots` and `maximal_support_links`: extend while the interval is feasible, emit a knot at a limiting/last feasible station when blocked, and continue. Fixed endpoints and increasing stations are required. The two helpers choose endpoints differently; the result must be independently revalidated. This is not an unconstrained curve smoother.

```text
assign eligible exterior ownership
select regional frame using permitted directions and pilot support
construct centred lane planes and directional visible profiles
fit exterior linear support segments; reject invalid intervals
sequence passes and plan bounded exterior connectors
validate route; fail rather than bypass unresolved constraints
```

For eligible fragmented named regions, automatic waypoint placement and 2–128 passes, the optional refinement may improve support fits or try one bounded uniform shifted family if support-only changes fail. It does not introduce nonuniform Mesh Flow lanes. Regional/global checks retain the reference where allowed or reject the route. Global Mesh Flow OLP remains preview-only.

Sources: [`lane_planner.py`](../app/meshflow/lane_planner.py), [`core_generator.py`](../app/meshflow/core_generator.py), `curve_conditioner.py`, `surface_intersector.py`, `r5_support.py`, `global_route_planner.py`, `transition_planner.py`, `safety_validator.py`, `export_gate.py` under `app/meshflow/`.

## 6. Motion quality, orientation and candidate acceptance

For consecutive nonzero normalized directions $u,v$, `r5_math.angle_stats` uses

$$\theta=\operatorname{atan2}(\|u\times v\|,u\cdot v).$$

Peak and cumulative angles are tracked separately for segment directions and spray axes. `run_stats` also measures backward motion $B=\sum_i\max(0,-(T_{i+1}-T_i)\cdot d)$, length, run count and point count. Invalid vectors are not silently treated as good motion. `better_runs` distinguishes continuity recovery from equal-run comparisons: no increased fragmentation or backward travel; fewer runs use a bounded peak-angle allowance; equal run counts require non-increasing peak angles and normalized turning (turn per mm), with a tracked improvement. This local helper is not identical to the final regional/global candidate comparison.

Final candidate checks protect stroke count, backward motion, peak/cumulative turning, spray-axis turning, transfer length and sample hits, within their implemented numerical tolerances. A candidate must show a tracked improvement and pass the relevant existing geometry, visibility, standoff, motion and route checks. NewMotionGuard checks introduced motion relative to the reference. R6 incremental footprint checking uses a sorted-axis AABB broad phase; the final independent evaluation protects unrounded coverage and previously hit samples. No single opaque paint-quality score or global optimum is claimed.

Connectors link pass endpoints with spray off. Existing Standard reference transfers and Mesh Flow bounded exterior recovery are distinct constructions. Positive-standoff Adaptive/Conform additionally check continuous centreline/nozzle-radius clearance and flag invalid movement; Mesh Flow may reject unresolved connections. Zero-standoff and Boundary Box retain historical validation behavior. No full tool swept volume, IK, joint constraints or physical trigger timing is certified.

## 7. Sampled coverage

Source: [`face_grid_coverage.py`](../app/path/face_grid_coverage.py), `estimate_coverage`, `estimate_visible_adaptive_coverage`, `estimate_meshflow_coverage`.

Coverage assumes pitch is footprint width. Reconstruct target tracks from TCPs using the applicable stored axes, conceptually $Q=T-hm$. Sample each track segment of length $L$ using at least $\max(1,\lceil L/(P/12)\rceil)$ subdivisions. The evaluator uses seven barycentric samples per eligible face, a radius $P/2$, nearest-12 target samples and normal compatibility dot product greater than 0.5 (unsigned for applicable Mesh Flow estimates).

For eligible face $f$, let $A_f$ be its area and $H_f$ its count of hit samples out of seven. The area-weighted interpretation is

$$A_{hit}=\sum_f A_f H_f/7,\qquad C=100\,\frac{A_{hit}}{\sum_f A_f}.$$

A nonempty eligible denominator is required for this percentage. Do not use rounded coverage alone to decide whether a candidate preserves samples. Adaptive/Conform use their centroid-visible eligibility convention; Mesh Flow uses generated regional ownership masks and nominal offset tracks, so denominators need not agree. Hidden candidates may remain in Mesh Flow's denominator. The estimator does not independently trace every spray ray or calculate paint film thickness. Boundary Box coverage is unavailable.

## 8. Factory Phase A — preview geometry and arrangement

Source: [`workspace.py`](../app/factory/workspace.py), `rigid_matrix`, `world_bounds`, `Workspace.make_instances`, `Workspace.compact_preview`, `parallel_fit`; [`scene.py`](../app/factory/scene.py), `FactoryScene`.

### Rigid instance transforms

Each instance owns a homogeneous transform $M=\begin{bmatrix}R&t\\0&1\end{bmatrix}$, with finite entries, $R^TR=I$, $\det R=1$ (checked with absolute tolerances $10^{-8}$ for rotation/determinant, $10^{-9}$ for last row). Source geometry may be shared; settings and transform belong to the individual UUID. `make_instances` uses a proper cyclic axis permutation mapping source up-axis to world Z. No mesh merge or unit inference takes place.

For each of the eight local AABB corners $c$, compute $p=Rc+t$ and take componentwise minima/maxima. This is a conservative world bound of the transformed local box, not an exact triangle collision test.

### Deterministic preview compaction

For each visible model in registry insertion order, let $b^-,b^+$ be its current world box bounds and $D=\max_j(b_j^+-b_j^-)$.

$$g=\max(0.15D,10^{-6}),\qquad t_x'=t_x+c+g-b_x^-.$$

Initialize cursor $c=0$, apply the X translation and set $c$ to the resulting upper X bound. The gap is proportional to the **incoming** model extent, not a calibrated physical clearance or a fixed millimetre setting. Hidden models are skipped. Existing rotations and Y/Z translations are preserved. Initial placement additionally centres Y and places the lower Z bound at zero. Visibility operations can therefore change preview positions; physical fixtures will require different semantics.

```text
cursor = 0
for model in insertion order:
    if hidden: continue
    compute transformed AABB and incoming-model gap
    translate X so min_x = cursor + gap
    cursor = updated max_x
```

Example: two unrotated models of largest extent 100 and 200 have gaps 15 and 30 coordinate units respectively. If X widths are 100 and 200, their X intervals become [15,115] and [145,345]. Hiding the first moves the second to [30,230]. This is a one-dimensional preview, **not** the future row/column placement engine.

### Orthographic fitting

For aggregate bounds with centre $c$ and half extents $e$, camera direction $d$, corrected up $u$, right $r$ and viewport aspect $a>0$, `parallel_fit` returns

$$S=1.12\max(|u|\cdot e, |r|\cdot e/a,10^{-6}).$$

Here $S$ is the parallel half-height; absolute vector components project the AABB onto the view axes. The scene sets focal point $c$, positions the camera along its existing direction and resets clipping. The shared ViewCube Home target combines LEFT, TOP and FRONT relative to the active up-axis. This changes camera orientation, not model geometry.

## 9. Export and implementation boundaries

Display toggles do not change trajectory data. JSON/CSV preserve neutral route data. STL is spray-only reference geometry (default path/marker diameters 3/6 mm). Full Pack ZIP records permitted and blocked outputs; it does not bypass export gates. Native OLP templates require independent review; global Mesh Flow OLP is preview-only. Factory Phase A has no physical stands, mounting, grid arrangement, per-body path generation, combined route or Factory export. Those are future phases. No physical safety or coating certification is implied.
