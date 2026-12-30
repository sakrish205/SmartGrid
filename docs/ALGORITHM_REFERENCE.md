# SmartGrid — Implemented algorithm reference

[Home](../README.md) · [User guide](USER_GUIDE.md) · [Factory guide](FACTORY_GUIDE.md) · [Algorithms](ALGORITHM_REFERENCE.md) · [Technical reference](TECHNICAL_REFERENCE.md)

> Scope: geometric planning and review, not production qualification.

## Engineering evolution

The original planning problem is to turn a surface into predictable spray passes. A planar raster provides a useful reference, but irregular geometry motivates more geometry-aware methods. This is a conceptual progression, not a release chronology.

```mermaid
flowchart LR
 A[Planar reference] --> B[Regional depth following] --> C[Local surface following] --> D[Mesh-aware routing]
```

| Method | Current advantage | Improvement opportunity |
|---|---|---|
| Boundary Box | Predictable planar reference | Better treatment of irregular outlines |
| Adaptive | Follows visible depth with a regional spray axis | Improve difficult visibility and boundary handling |
| Conform | Local surface following and orientation | Refine spacing and orientation continuity |
| Mesh Flow | Geometry-aware exterior routing and recovery | Improve complex-region continuity and route efficiency |

These methods coexist. Select the method that matches the geometry and inspect the result rather than assuming one is universally best.

## Notation and planning pipeline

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

Source units are detected or estimated and applied automatically; manual correction rescales normalized mesh coordinates using the conversion-factor ratio. The surface sampling resolution is not a fixed exported waypoint interval.

```mermaid
flowchart LR
 A[Mesh and eligible regions] --> B[Mode-specific raster or slices]
 B --> C[Geometry checks and waypoint fitting]
 C --> D[Passes and transfers]
 D --> E[Coverage and export gates]
```

For a polyline with points $T_i$, its geometric length is $L=\sum_i\|T_{i+1}-T_i\|$. Spray and connector lengths are separate. Length divided by constant speed is an ideal linear-motion estimate, not controller cycle time.

## Boundary Box — planar reference

```mermaid
flowchart LR
 A[Planar bounds] --> B[Raster lanes] --> C[Reference passes]
```

**Engineering value and improvement opportunities.** A predictable baseline is useful for simple geometry. Future work can improve treatment of irregular outlines without losing its simplicity.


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

## Adaptive — regional-axis surface following

```mermaid
flowchart LR
 A[Regional axis] --> B[Depth queries] --> C[Surface targets]
```

**Engineering value and improvement opportunities.** Regional-axis following is useful when a consistent spray axis is preferred. Improve visibility and irregular boundary handling while retaining geometric checks.


![Adaptive](images/adaptive.svg)

**Inputs:** included regions, H/V direction, pitch, standoff, mesh geometry. **Output:** continuous visible intervals with regional-axis offsets and depth-critical waypoints.

For a local visible normal $m$, the sampled cross-pass metric is

$$g=\min\left(2,\sqrt{1+\left(\frac{m\cdot s}{m\cdot n}\right)^2}\right).$$

The ratio expresses surface slope in the cross-pass direction where the visible normal is suitable. The cap bounds density before integer rounding. The implementation samples nine along-pass stations per strip, takes the maximum metric, and distributes centred lanes in integrated metric distance.

Conceptually, $G(u)=\int_{u_0}^u g(t)\,dt$; the implementation uses sampled integration, not an analytic integral. Flat surfaces give $g=1$; an uncapped slope of one gives $g=\sqrt2$.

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

## Conform — mesh-plane slices and local spray axes

```mermaid
flowchart LR
 A[Mesh slices] --> B[Local normals] --> C[Surface-following passes]
```

**Engineering value and improvement opportunities.** Local surface frames support curved geometry. Future work can refine lane spacing and orientation continuity.


![Conform](images/conform.svg)

**Inputs:** included regions, H/V direction, pitch, standoff and local geometry. **Output:** eligible slice chains offset along local spray axes.

Reference lane family:

$$N=\max(1,\lceil W/P-10^{-10}\rceil),\quad q=W/N,\quad s_k=s_{\min}+(k+0.5)q,\quad 0\le k<N.$$

A slice plane is $s\cdot X=s_k$ in a consistent projected coordinate frame. For an edge from $A$ to $B$, define signed plane distances $a=s\cdot A-s_k$, $b=s\cdot B-s_k$. The generic intersection formula is $X=A+\frac{a}{a-b}(B-A)$ when the edge crosses and $a\ne b$.

This is a mathematical explanation of slicing, not a claim about a particular library routine or its coplanar-edge policy.

$$T_i=Q_i+h m_i.$$

Initially $m_i$ is the local slice aim. A bounded outward correction may change the stored spray axis without moving the source target. Nominal recovery is limited to 15 degrees and the configured orientation-change setting; existing target visibility and standoff checks are repeated.

Previously accepted source intervals must remain accepted. Failed chains can be subdivided to recover valid subintervals; invalid intervals stay rejected.

```text
build centred slice planes
intersect and stitch eligible mesh intervals
apply local aim offset; retain profile/normal-critical knots
validate or subdivide failed intervals
try bounded optional candidate only when eligible
retain accepted candidate or reference under existing gates
```

### Optional pattern-preserving adaptation

The regional planner considers suitable fragmented or oscillating regions with 2–32 lane records and 2–128 passes. A lane move is bounded by one quarter of the reference step; maximum spacing and half-pitch edge bounds remain checked.

Explicit direction and regional entry/exit endpoints are retained. Source-link/target-chord fits, locally supported redundant short-stroke or terminal-hook removal and fixed-end zone sequencing are candidate operations, not guaranteed improvements.

The source-aim regularizer in `r5_math.average_source_aim` integrates normals over source arc length rather than vertex count. For source cumulative distance $l_i=\sum_{j<i}\|Q_{j+1}-Q_j\|$, it integrates the piecewise-linear normal field over the clipped interval $[l_i-r,l_i+r]$ and normalizes the integral.

The proposal is capped relative to the original normal by $\min(\theta_{configured},15^\circ)$ and must remain in the selected hemisphere. Degenerate cases retain the original aim. Whole-mesh validation remains mandatory.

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

## Mesh Flow — directional exterior envelope

```mermaid
flowchart LR
 A[Eligible exterior] --> B[Directional routing] --> C[Checked paths]
```

**Engineering value and improvement opportunities.** Geometry-driven routing supports exterior coverage and recovery. Future work can improve region continuity, alternative flow patterns and runtime.


![Mesh Flow](images/mesh-flow.svg)

**Inputs:** exterior eligibility (checked regions excluded), explicit or supported automatic direction, positive pitch and directional standoff. **Output:** directional exterior fitted passes and validated transfers, or failure.

`lane_planner.generate_lane_planes` computes the reference point $p_0$ as the mean of region triangle centroids and projects the region vertices onto its spacing axis $s$. For projected extrema $s_{min},s_{max}$:

$$W=s_{max}-s_{min},\quad N=\max(1,\lceil W/P\rceil),\quad q=W/N$$
$$o_k=p_0+(s_{min}+(k+0.5)q)s,\quad s\cdot(X-o_k)=0.$$

The runtime implementation uses ceiling and centred planes (not the older floor-plus-one formula in the module header). More than 100,000 lanes is rejected by this helper. `resolve_lane_pitch` also supports explicitly calibrated width/overlap input $P=w(1-o)$ with $0\le o<1$, or a calibrated reference pitch; this is a helper capability, not a claim that every strategy is exposed in the GUI.

Directional standoff uses the regional spray axis, not nearest-surface distance. Reference fit tolerance is $\min(5\text{ mm},0.1h)$. For a continuous monotone profile with feasible support intervals $[L_j,U_j]$, a line through $(x_i,y_i)$ must satisfy

$$\max_{j>i}\frac{L_j-y_i}{x_j-x_i}\le a\le\min_{j>i}\frac{U_j-y_i}{x_j-x_i}.$$

This is the slope-corridor calculation in `r5_math.corridor_knots` and `maximal_support_links`: extend while the interval is feasible, emit a knot at a limiting/last feasible station when blocked, and continue. Fixed endpoints and increasing stations are required.

The two helpers choose endpoints differently; the result must be independently revalidated. This is not an unconstrained curve smoother.

```text
assign eligible exterior ownership
select regional frame using permitted directions and pilot support
construct centred lane planes and directional visible profiles
fit exterior linear support segments; reject invalid intervals
sequence passes and plan bounded exterior connectors
validate route; fail rather than bypass unresolved constraints
```

For eligible fragmented named regions, automatic waypoint placement and 2–128 passes, the optional refinement may improve support fits or try one bounded uniform shifted family if support-only changes fail. It does not introduce nonuniform Mesh Flow lanes.

Regional/global checks retain the reference where allowed or reject the route. Global Mesh Flow OLP remains preview-only.

Sources: [`lane_planner.py`](../app/meshflow/lane_planner.py), [`core_generator.py`](../app/meshflow/core_generator.py), `curve_conditioner.py`, `surface_intersector.py`, `r5_support.py`, `global_route_planner.py`, `transition_planner.py`, `safety_validator.py`, `export_gate.py` under `app/meshflow/`.

## Planning improvements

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

## Animation-only approximation

The demonstration uses eligible source triangle centres, spatial queries and up to nine representative visibility rays per sampled pose. Swept footprints and bounded adjacency improve continuity.

```mermaid
flowchart LR
 A[Generated route] --> B[Sample gun poses] --> C[Local visibility] --> D[Paint events]
```

The first accepted event per triangle side controls progressive colouring. Approximate visibility may miss narrow features or closely overlapping layers.

This does not replace the official coverage algorithm, source-mesh collision checks or robot export gates. See [Animation guide](ANIMATION_GUIDE.md).

[Mathematical reference](MATHEMATICAL_REFERENCE.md) — equations, symbols, units, tolerances and source functions.


[README](../README.md) · [User guide](USER_GUIDE.md) · [Technical reference](TECHNICAL_REFERENCE.md) · [Factory guide](FACTORY_GUIDE.md) · [Release history](RELEASE_HISTORY.md)

This reference describes the planning implementation and its engineering boundaries.

Equations retained here support the algorithm explanations and historical context. Pseudocode is explanatory, not executable source. No result establishes physical robot reachability, coating quality or production safety.

## Motion quality, orientation and candidate acceptance

For consecutive nonzero normalized directions $u,v$, `r5_math.angle_stats` uses

$$\theta=\operatorname{atan2}(\|u\times v\|,u\cdot v).$$

Peak and cumulative angles are tracked separately for segment directions and spray axes. `run_stats` also measures backward motion $B=\sum_i\max(0,-(T_{i+1}-T_i)\cdot d)$, length, run count and point count. Invalid vectors are not silently treated as good motion.

`better_runs` distinguishes continuity recovery from equal-run comparisons: no increased fragmentation or backward travel; fewer runs use a bounded peak-angle allowance; equal run counts require non-increasing peak angles and normalized turning (turn per mm), with a tracked improvement.

This local helper is not identical to the final regional/global candidate comparison.

Final candidate checks protect stroke count, backward motion, peak/cumulative turning, spray-axis turning, transfer length and sample hits, within their implemented numerical tolerances. A candidate must show a tracked improvement and pass the relevant existing geometry, visibility, standoff, motion and route checks.

NewMotionGuard checks introduced motion relative to the reference. R6 incremental footprint checking uses a sorted-axis AABB broad phase; the final independent evaluation protects unrounded coverage and previously hit samples. No single opaque paint-quality score or global optimum is claimed.

Connectors link pass endpoints with spray off. Existing Standard reference transfers and Mesh Flow bounded exterior recovery are distinct constructions. Positive-standoff Adaptive/Conform additionally check continuous centreline/nozzle-radius clearance and flag invalid movement; Mesh Flow may reject unresolved connections.

Zero-standoff and Boundary Box retain historical validation behavior. No full tool swept volume, IK, joint constraints or physical trigger timing is certified.

## Sampled coverage

Source: [`face_grid_coverage.py`](../app/path/face_grid_coverage.py), `estimate_coverage`, `estimate_visible_adaptive_coverage`, `estimate_meshflow_coverage`.

Coverage assumes pitch is footprint width. Reconstruct target tracks from TCPs using the applicable stored axes, conceptually $Q=T-hm$.

Sample each track segment of length $L$ using at least $\max(1,\lceil L/(P/12)\rceil)$ subdivisions. The evaluator uses seven barycentric samples per eligible face, a radius $P/2$, nearest-12 target samples and normal compatibility dot product greater than 0.5 (unsigned for applicable Mesh Flow estimates).

For eligible face $f$, let $A_f$ be its area and $H_f$ its count of hit samples out of seven. The area-weighted interpretation is

$$A_{hit}=\sum_f A_f H_f/7,\qquad C=100\,\frac{A_{hit}}{\sum_f A_f}.$$

A nonempty eligible denominator is required for this percentage.

Do not use rounded coverage alone to decide whether a candidate preserves samples.

Adaptive/Conform use their centroid-visible eligibility convention; Mesh Flow uses generated regional ownership masks and nominal offset tracks, so denominators need not agree.

Hidden candidates may remain in Mesh Flow's denominator. The estimator does not independently trace every spray ray or calculate paint film thickness. Boundary Box coverage is unavailable.

## Factory initial preview layout — preview geometry and arrangement

Source: [`workspace.py`](../app/factory/workspace.py), `rigid_matrix`, `world_bounds`, `Workspace.make_instances`, `Workspace.compact_preview`, `parallel_fit`; [`scene.py`](../app/factory/scene.py), `FactoryScene`.

### Rigid instance transforms

Each instance owns a homogeneous transform $M=\begin{bmatrix}R&t\\0&1\end{bmatrix}$, with finite entries, $R^TR=I$, $\det R=1$ (checked with absolute tolerances $10^{-8}$ for rotation/determinant, $10^{-9}$ for last row). Source geometry may be shared; settings and transform belong to the individual UUID.

`make_instances` uses a proper cyclic axis permutation mapping source up-axis to world Z. No mesh merge or unit inference takes place.

For each of the eight local AABB corners $c$, compute $p=Rc+t$ and take componentwise minima/maxima. This is a conservative world bound of the transformed local box, not an exact triangle collision test.

### Deterministic preview compaction

For each visible model in registry insertion order, let $b^-,b^+$ be its current world box bounds and $D=\max_j(b_j^+-b_j^-)$.

$$g=\max(0.15D,10^{-6}),\qquad t_x'=t_x+c+g-b_x^-.$$

Initialize cursor $c=0$, apply the X translation and set $c$ to the resulting upper X bound. The gap is proportional to the **incoming** model extent, not a calibrated physical clearance or a fixed millimetre setting.

Hidden models are skipped. Existing rotations and Y/Z translations are preserved. Initial placement additionally centres Y and places the lower Z bound at zero. Visibility operations can therefore change preview positions; physical fixtures will require different semantics.

```text
cursor = 0
for model in insertion order:
    if hidden: continue
    compute transformed AABB and incoming-model gap
    translate X so min_x = cursor + gap
    cursor = updated max_x
```

Example: two unrotated models of largest extent 100 and 200 have gaps 15 and 30 coordinate units respectively. If X widths are 100 and 200, their X intervals become [15,115] and [145,345].

Hiding the first moves the second to [30,230]. This is a one-dimensional preview, **not** the future row/column placement engine.

### Orthographic fitting

For aggregate bounds with centre $c$ and half extents $e$, camera direction $d$, corrected up $u$, right $r$ and viewport aspect $a>0$, `parallel_fit` returns

$$S=1.12\max(|u|\cdot e, |r|\cdot e/a,10^{-6}).$$

Here $S$ is the parallel half-height; absolute vector components project the AABB onto the view axes. The scene sets focal point $c$, positions the camera along its existing direction and resets clipping.

The shared ViewCube Home target combines LEFT, TOP and FRONT relative to the active up-axis. This changes camera orientation, not model geometry.

## Export and implementation boundaries

Display toggles do not change trajectory data. JSON/CSV preserve neutral route data. STL is spray-only reference geometry (default path/marker diameters 3/6 mm). Full Pack ZIP records permitted and blocked outputs; it does not bypass export gates.

Native OLP templates require independent review; global Mesh Flow OLP is preview-only.

fixture layout introduces virtual stands, mounting and grid arrangement (see the Factory layout and mounting section).

shared generation adds per-body geometric previews and bounded gun-OFF transfers.

Full-cell validation and executable Factory export remain outside this baseline.

No physical safety or coating certification is implied.

## Factory layout and mounting

These equations describe the fixture layout and mounting implementation . The initial preview layout one-axis compaction described earlier is historical compatibility code; the current controller uses `Workspace.arrange_preview`. Factory STL/OBJ coordinates use the source-unit factor chosen on import, $v_{mm}=s_uv_{source}$.

STEP requests millimetre target units from Gmsh/OpenCASCADE and receives no second scaling. Legacy non-normalized geometry cannot lock or mount; automatic estimates on normalized GUI imports do not require confirmation.

### Transformed group envelopes

For source-local vertices $v_i$, the instance transform is $p_i=Rv_i+t$, with $R^T R=I$ and $\det R=1$. Normals use $Rn$, not translation. For each changed rotation, the code computes exact rotated vertex minima and maxima and caches them; translations are added analytically.

The group envelope is the union of mesh and independent fixture component bounds. Fixture components are stored in a floor-referenced frame and translated in XY by the transformed contact anchor. The floor grid itself is only a display actor.

### Variable-cell grid

Let $w_i,d_i$ be the XY extents of each complete group. A small numerical floor protects degenerate footprint dimensions. For column count $c$ and $N$ items, $r=\lceil N/c\rceil$. Within a chosen order, $j=i\bmod c$, $k=\lfloor i/c\rfloor$. Column widths and row depths are maxima:

$$W_j=\max_{i\in C_j}w_i,\qquad D_k=\max_{i\in R_k}d_i$$

$$L_x=\sum_jW_j+(c-1)g_x,\qquad L_y=\sum_kD_k+(r-1)g_y$$

Cell centres are cumulative widths/depths plus gaps and half the current cell, translated by $-(L_x,L_y)/2$. The instance receives only XY translation to align its complete group centre with the cell centre. The GUI defaults to explicit gaps $g_x=g_y=300$ mm; legacy unconfirmed previews use the relative gap $0.15\max_i(w_i,d_i)$.

Numeric span is bounded below by $10^{-6}$. For a candidate, the implemented dimensionless score is

$$J=\frac{L_xL_y}{\max(\sum_iw_id_i,10^{-15}s^2)}+0.8\left|\ln(L_x/L_y)-\ln(r_{target})\right|$$

where $s$ is the maximum footprint dimension (bounded below); the implementation normalizes area terms by $s^2$ for numerical range. The GUI and default configuration use the fixed target aspect $r_{target}=1$. Import, descending area and descending longest-side orders use stable sorting.

Manual mode uses import order only. For $N\ge3$ automatic candidates have at least two rows and columns. Up to 256 instances the eligible column counts are exhaustively evaluated; larger batches evaluate a bounded sampled set.

Ties use order priority and column count. This is a grid heuristic, not globally optimal packing, and never changes orientation.

```text
collect complete group bounds
for stable order and permitted column count:
    compute row/column maxima, total extent and score
select lowest score with deterministic tie-break
compute all XY transforms, validate rigidity, commit
```

Preview includes visible models; lock first arranges all models including hidden ones, then freezes positions. A lock is independent of geometric validation.

### Mounting patch and contact

The source up-axis defines the six named directions. Automatic selection tries bottom, front, rear, left, right, top in that order, excluding longitudinal end directions for a body at least 1000 mm long whose longest extent is at least twice the next extent.

An explicitly requested named end remains possible. For named/automatic directions $d$, source bounding-box midpoint $m$, spans $S$, triangle centroid $c_i$ and outward normal $n_i$, let $r_i=c_i-m$, $h_i=r_i\cdot d$ and $l_i=r_i-h_i d$. Restrict each side-plane dimension of at least 1000 mm to $|r_{i,k}|\le0.30 S_k$; the direction-axis dimension is excluded from this rule.

Rank valid triangles by

$$J_i=\|l_i/S\|_2+0.12(1-n_i\cdot d)+0.06\frac{h_{max}-h_i}{D_d},$$

where $D_d$ is the source span along the requested direction (bounded away from zero). Zero-width dimensions use a small denominator. Search normals within 35° first, then within 55°. Each pass samples at most 12 spatially separated seeds; the separation is $\max(1,0.02D)$ mm, with $D$ the largest source extent.

Area and face index break score ties.

The selected patch contact must satisfy the centre rule, the 55° normal bound and an unobstructed source-locator ray towards the named side.

Recessed but visible contacts are therefore possible; reverse-facing triangles and hidden contacts are not fallback candidates.

This is point visibility, not a fixture/tool swept-volume test.

Patch growth uses face adjacency with a fixed seed normal and plane: normals within 8° and all three vertices within a plane tolerance $\max(10^{-6},\min(0.5,0.002D))$ mm. Degenerate faces are rejected. An area-weighted centroid of the connected patch is projected to the nearest actual patch triangle; its normal defines the contact plane.

Alternate candidates are considered if exact pad coverage fails.

Exact coplanar duplicate candidates are suppressed, but approximately coplanar curved neighbourhoods can still supply alternate seeds.

A manual pick resolves the original source triangle through a VTK static cell locator and bypasses centre/directional ranking.

The reference point and source faces remain geometric data, not a centre-of-mass or load-bearing estimate.

Let $n$ be the chosen outward normal, $a$ a deterministic tangent hint projected into its plane, $u=\operatorname{unit}(a-(a\cdot n)n)$ and $b=n\times u$. If the hint is parallel to $n$, use the least-aligned coordinate axis. The basis $[u,b,n]$ is orthonormal. Alignment to downward is

$$R_0=\operatorname{diag}(1,-1,-1)[u,b,n]^T.$$

The user rotation uses SciPy extrinsic `xyz` Euler angles, $R=R_zR_yR_xR_0$. Require $(Rn)_z\le -\cos75^\circ$. For local contact $q$ and requested world contact $c_w=(x_c,y_c,H)$,

$$t=c_w-Rq,\qquad p_w=R(p_l-q)+c_w.$$

Reject floor penetration, invalid dimensions or a nonpositive support height.

The source mesh, face IDs and paint parameters are not merged or changed.

The selected patch face IDs and optional inclusion setting are stored for later planning, not applied to a path in fixture layout.

### Virtual fixture construction

Automatic base width/depth are $\max(100,0.45w)$ and $\max(100,0.45d)$ mm for the mounted mesh extents. Automatic post width is $\max(15,0.12\min(B_x,B_y))$; automatic pad width is $\max(8,\min(1.3D_p,0.08D))$ mm with $D_p$ the post width and $D$ the maximum mounted mesh extent (at least 1 mm).

For automatic width, try the nominal value, 75%, 50%, 25% and 8 mm, clamped to a minimum of 8 mm, and retain the first width passing the existing exact footprint proof. Explicit widths are not reduced.

An automatic closed surface without a proven pad is rejected; an open shell may retain a provisional minimum-width pad for Review. Base thickness is $\max(5,\min(20,0.025H))$ and pad thickness $\max(3,\min(12,0.12P))$. A central pad centred at $c_w+\frac12t_p Rn$ extends outward from the chosen surface.

For a distributed pad, use the corresponding point on the same contact plane in place of $c_w$. Let $n_w=Rn$ and $b=c_w+t_p n_w$ be the pad underside centre. Its plane height at a horizontal point $(x,y)$ is

$$z_b(x,y)=b_z-\frac{n_{w,x}(x-b_x)+n_{w,y}(y-b_y)}{n_{w,z}}.$$

For the four lower-head rectangle corners $L$ and all rotated pad underside corners $U$, set the post top to $z_t=\min(\min_{(x,y)\in L}z_b(x,y),\min_{u\in U}u_z)-\max(1,0.15D_p)$. Reject $z_t$ at or below the base top. The head is the convex hull of the lower rectangle at $z_t$ and $U$.

Since all hull vertices lie on or outward of the underside plane, its interior does too. Dual post uses two offsets along the longer mounted horizontal dimension and frame uses four. The workpiece orientation convention remains unchanged when the stand type changes.

Attempt separate pads above the symmetric post positions at 100%, 75% and 50% of the nominal quarter-base offsets.

Every pad must be separated, central and proven by the unchanged footprint check.

Additional exactly coplanar source triangles overlapping a pad footprint may support a separate rib.

The union of designated face IDs is retained. When no complete separated set fits, retain the central shared pad and adapter. The post ends meet the lower rectangle. Base, posts, head and pad remain separate closed convex solids.

Dimensions are only geometric placeholders. No stability, load, deflection or manufacturing analysis is performed.

### Geometric validation and limitations

For two group XY intervals, define $s_x=\max(l_{Ax}-h_{Bx},l_{Bx}-h_{Ax})$, and similarly for Y. A pair violates clearance when $s_x<g_x-\epsilon$ and $s_y<g_y-\epsilon$ (default numeric epsilon $10^{-7}$). Sorting by lower X and pruning inactive intervals avoids testing all disjoint pairs.

This is conservative: overlapping group envelopes are not accepted even if their exact shapes might fit.

For each mounted workpiece, floor and contact height are checked. Triangle contact and containment use $R(v-q)$ rather than absolute world coordinates; fixture vertices are shifted into the same contact-centred frame. For each pad collision query, subtract that pad's contact-centre offset from both triangle sets to limit float32 contact-segment cancellation.

Restore the plane-distance offset analytically. Every pad must be on the nominal contact plane and individually satisfy the footprint proof; one failed or missing proof cannot be masked by a passing pad.

The bounded numerical tolerance is $\max(10^{-6},\min(10^{-4},10^{-9}D))$ mm. Each fixture component uses a bounding-box broad phase followed by VTK `vtkCollisionDetectionFilter` all-contact triangle queries. Pad contact must belong to the designated patch and remain on its nominal contact plane.

A VTK contact segment alone does not prove a valid pad. In pad-local coordinates, only consistently oriented triangles on the contact plane (within $\max(\epsilon,10^{-5})$ mm) are retained. Their union must cover the centre and four corners, with no exposed edge intersecting the inset footprint; nonmanifold edges or gaps prevent proof.

Other component contact is invalid. Strict convex-hull half-space membership of workpiece vertices detects penetration even for open shells. Closed consistently wound meshes also receive VTK enclosed-point tests of interior fixture samples to identify full containment without boundary crossings.

This is not an exhaustive volume or exact minimum-distance solver. A missing/ambiguous pad contact, non-closed or inconsistent mesh, unavailable geometry query, non-normalized geometry, zero requested clearance in a locked layout, preview state or missing fixture yields UNCERTAIN; definite rule violations yield INVALID.

Only a locked current report without findings is VALID for the implemented geometric checks. Results never authorize robot operation.

Source: `app/factory/layout.py`, `mounting.py`, `validation.py`, `workspace.py`; test invariants in `tests/test_factory_layout.py`. Layout and contact rules are distinct from Standard trajectory algorithms and do not relax existing export gates.

### Preview and geometric review separation (historical earlier mounting behavior)

Mount Apply retains the bounded proposal and coplanar pad construction.

It does not run comprehensive candidate interference validation or automatically search through alternative checked fixtures.

Within a worker batch, identical instances with the same immutable source geometry share a proposal for the requested mounting specification.

If source contact is $c$ and the proposed rotation is $R$, the instance translation is $t_i=a_i-Rc$, where $a_i$ is its old transformed contact with the vertical coordinate replaced by the requested mounting height.

The unlocked layout then replans the visible groups. Commit is atomic with respect to failed/cancelled/stale worker results; the resulting layout is NOT_CHECKED.

Lock & Validate freezes positions and includes hidden groups. The group clearance sweep is always performed. For identical source and fixture identities, exact $R$ and exact vertical translation, own-fixture contact-centred queries are invariant to XY translation.

A local cache within the current review may therefore reuse these findings while retaining each workpiece ID and name. No results are reused across different rotations, elevations, fixtures or review runs; unexpected query failures are not cached.

INVALID and UNCERTAIN findings are never converted to VALID. Cancellation produces no accepted report. Contact-plane, pad-coverage, convex-solid penetration, VTK all-contact and containment tests are unchanged. The bounded local contact-column fallback in the Factory layout and mounting section.6 supplements this planar route without claiming general fixture feasibility.

### Adaptive contact-column fallback (historical earlier mounting baseline)

When the planar pad footprint is unproved, the background preview worker may attempt an adaptive contact-column construction (automatic pad/post dimensions, no manual triangle pick). In the current rotated, contact-centred fixture coordinates, query the lowest source triangle covering each candidate XY point.

Require a sufficiently downward-facing first hit. Clip nearby source triangles to the requested rectangular footprint using half-plane clipping, interpolating their actual Z coordinates; select the connected downward-facing component containing the first hit.

Require consistently oriented nondegenerate projected faces, an oriented single rectangular boundary without interior exposed edges, and total projected area equal to the rectangle area within numerical tolerance.

Check other projected source triangles against the piecewise-linear cap: negative height differences, overlapping coincident sheets and unassigned interior contact reject the column.

This screens the full vertical column, not just a centre ray. A finite face budget bounds local analysis; unsupported folds, holes, obstructed or ambiguous columns are rejected.

The pad is a closed extrusion of the exact clipped top surface to a horizontal plane below its minimum height. Its post has a smaller footprint contained within the screened column and terminates at the pad bottom.

For dual-post and frame supports, test bounded symmetric layouts first, then a small local grid of independent contact columns; choose separated supports with two-dimensional spread for a frame. No shared head is generated for these adaptive supports.

Preserve the selected workpiece orientation, overall base and central-region rule. In that historical implementation widths were bounded below by 8 mm; the frozen earlier mounting algorithm below supersedes adaptive post/pad sizing. These are virtual geometric supports, not load-bearing designs.

Each conforming pad records the source face IDs, XY footprint, width and bottom height. Review independently reconstructs its contact column and compares the actual pad vertices and triangles with the reconstruction, rather than assuming a convex solid or shared contact plane.

Closed workpiece containment is checked separately; existing post/base intersection and group-clearance checks remain active. Open or inconsistently wound meshes remain UNCERTAIN. Planar fixtures continue through the existing review path. Apply remains provisional.

If adaptive proof fails, an unproved open-shell preview can remain for review; closed automatic contact without a proof is rejected. This fallback does not guarantee a feasible fixture on every mesh.

### Rotation-aware mounting (historical)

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

### Earlier mounting experimental changes (superseded)
Adaptive automatically sized contact-column supports use an 8 mm minimum post width and 10 mm minimum pad width, check the post volume, and prefer distributed central contact sets. These are geometric proposal constraints, not mechanical ratings; conventional and manual fixtures are unchanged.

Diagnostic small convex planar boundary caps can use 3–32 corners and are never definitive solid containment evidence.

Boundary-cycle and ambiguous connectivity details are recorded.

Non-manifold repair, seam reconstruction, independent adapter sizing, explicit surface-model designation, and grouped expandable reports are not implemented in this candidate.

Real-world and native Windows acceptance remain pending.

### Frozen correction algorithm (layout review)

This section supersedes the experimental earlier mounting notes and the older adaptive-post sizing and preview-eligibility descriptions.

Original imported triangles and source files are immutable reference geometry.

The reconstructed display/containment representation is separate; original source triangle IDs continue to govern contact, paint and interference checks.

**Exact topology and component reconstruction (layout review, layout review, layout review, layout review).** After exact-coordinate welding and removal of duplicate/zero-area faces, reconstruct eligible exact seams and build the edge incidence graph. Winding correction is subsequently performed per component where eligible.

At an overloaded edge, remove adjacency through overloaded edges only for analysis: a split is accepted if the remaining two-face adjacency assigns every incident face to a sheet with exactly two incidences at each original overloaded edge, without new non-manifold incidence.

Independent corner fans are separated by duplicating vertex indices at exactly the same coordinates. Geometric touching remains unresolved, even after a successful connectivity split. For an unmatched directed edge a→b, trace a unique reversed boundary chain b→p1→…→a.

The chain is monotone along the original segment, has at most 64 segments, and its points are tested for exact collinearity using rational arithmetic on the binary source coordinates.

Replace the original triangle by a fan that partitions the same triangle; propagate its source-face ID to each new triangle.

Reject competing edits, any newly overloaded edge and any batch that fails to reduce open incidence. Near seams are diagnosed using mutually unique reversed edge pairs within min(0.05 mm, 0.0001 times source diagonal, 0.02 times either local edge length).

The radius is a conservative diagnostic heuristic; no approximate welding or source movement is performed. The existing small planar convex cap procedure remains diagnostic only; large, curved or ambiguous missing surfaces are not invented.

Exact closed, positively oriented candidates still require the existing geometric containment checks; global self-intersection is not exhaustively certified.

**Working representation (layout review, layout review, layout review).** A working mesh carries source-face provenance; negative IDs identify inferred closure triangles. Exact repaired geometry is displayed in Factory; inferred caps appear as separate orange, non-pickable display-only geometry.

The paint/contact/obstacle source remains the original normalized mesh.

No inferred cap enters painting, contact masks or definitive containment.

Automatic analysis distinguishes closed-solid candidates, open-surface candidates, mixed/partial geometry and ambiguity.

Optional declared representation (Auto, Open surface, Solid) is metadata, not permission to waive a check.

Automatic Mesh Repair applies to subsequent imports only.

**Balanced fixtures (layout review, layout review, layout review, layout review).** In the final transformed frame, rank complete feasible contact sets by normalized geometric-centre displacement, support spread, footprint and imbalance. The current adaptive ranking is detailed in [Mathematical Reference §6.2](MATHEMATICAL_REFERENCE.md).

The main post width is independent of pad size: W = max(15 mm, 0.12 min(Bx, By)) for automatic base dimensions; explicit dimensions retain their original semantics. Adaptive pads use a 10 mm geometric floor.

A square convex transition joins a smaller pad to the full-width post. The adapter height is tried at bounded multiples of max(5 mm, |W−P|/2). Post, adapter and base are individually screened against original source triangles; only a complete connected support set is committed.

Pair separation and base containment use the larger of pad and post footprints.

An independent review reconstructs/checks column dimensions, base connection, adapter shape and connectivity, non-overlap, pad proof and workpiece interference.

If an initially feasible automatic configuration has normalized centre offset above 0.20, bounded alternative anchors are compared and only an improved feasible result replaces it; a score at or below 0.12 may terminate that search.

Both values are ranking heuristics, not acceptance or mechanical safety thresholds. No feasible configuration is guaranteed for arbitrary meshes. Mixed workpieces retain independent geometry and final rigid rotations; arrangement includes all physical fixtures and locked hidden instances.

**Review and Factory planning contract (layout review, layout review).** Findings carry structured codes. The report is grouped by workpiece, with expandable findings/components and full Copy Report. Only a locked review for the current workspace revision covering every workpiece is preview eligible.

VALID with no findings permits normal geometric preview eligibility. UNCERTAIN with exclusively explicit TOP-001 findings permits restricted geometric preview eligibility. Any contact, clearance, geometry-query, missing-fixture, stale-review or INVALID finding blocks preview. Text matching is used only for legacy diagnostic display, never authorization.

At the historical fixture layout checkpoint (superseded by shared generation), Factory path generation and executable OLP export were not implemented; existing Standard gates remain unchanged. No structural, coating, reachability or physical robot certification is implied.


### Frozen baseline verification

The Windows installation passed 319 targeted and 711 full strict tests. Five original STL models were evaluated in the development environment at 800 mm and XYZ 30°/30°/30° using Automatic/Pedestal and RIGHT/Dual post.

Both combined configurations had five generated mounts and no INVALID findings; four TOP-001 findings persisted. The later native report confirms the same topology findings and restricted eligibility, but does not encode pose or stand parameters.

These results do not prove global self-intersection freedom, optimum support distribution or mechanically valid fixtures. See [release evidence](RELEASE_HISTORY.md#phase-b-scope-freeze--10-december-2026).

## Current Factory shared generation generation and scaling

See [shared generation generation algorithm](FACTORY_PATH_ALGORITHMS.md), [shared generation mathematics](FACTORY_PATH_MATHEMATICS.md) and [transfer planning](TRANSFER_PLANNING.md). Automatic source detection uses metadata or a size heuristic; manual correction applies `F_new / F_old` to normalized source vertices before rebuilding geometry.

The GUI publishes complete selected batches, retains a fixed-floor conflict only as an unlocked preview, and invalidates stale paths/review. See [Factory validation](FACTORY_VALIDATION.md) for implemented limits and acceptance.


## Stabilization integration

Generation mathematics is unchanged. Coverage uses captured generation inputs; stale or superseded routes cannot authorize Standard export. Factory transfer publication rejects cancelled batches.
