# SmartGrid — Mathematical reference

[Home](../README.md) · [User guide](USER_GUIDE.md) · [Factory guide](FACTORY_GUIDE.md) · [Algorithms](ALGORITHM_REFERENCE.md) · [Technical reference](TECHNICAL_REFERENCE.md)

> Scope: committed V7.5 development checkpoint `6ac0204`. This is a geometric planning tool, not a production qualification. Historical results are not a fresh runtime test.

## V7.5 support search and cache identity

For face areas $A_i$, triangle centres $c_i$, rotation $R$, and source contact $a$, the rotated geometric surface centre relative to contact is

$$g=R\left(\frac{\sum_i A_i c_i}{\sum_i A_i}-a\right).$$

Let $p$ be the mean horizontal post centre, and $s_x,s_y$ the horizontal spans clamped to at least $10^{-6}$ mm. The score in `mount_search.support_centre_offset` is

$$J=\sqrt{((p_x-g_x)/s_x)^2+((p_y-g_y)/s_y)^2}.$$

Lower is more central. The automatic search may compare alternatives above 0.20 or when no initial support fits; it may stop at 0.12 or below. This dimensionless score is a geometric heuristic, not static equilibrium, mass balance or a guarantee of globally optimal mounting.

## Animation timing and footprint

For TCP $P$, inward unit spray direction $a$ and standoff $h$, the nominal target is $Q=P+ha$. The demonstration footprint uses radius $W/2$ for effective width $W$.

For a swept segment, project the face centre onto the target segment and clamp the fraction to $[0,1]$. Candidate distance and local visibility support approximate painting events.

At elapsed time $t$, a face side is painted when its recorded arrival time is at most $t$.

For duration $T$, FPS $F$ and speed factor $S$, video times are $t_i=\min(T,iS/F)$ with $N=\lceil TF/S\rceil+1$ frames. These formulas describe visualization, not physical deposition.

[README](../README.md) · [Technical reference](TECHNICAL_REFERENCE.md) · [Algorithms and pseudocode](ALGORITHM_REFERENCE.md) · [Factory guide](FACTORY_GUIDE.md) · [Release evidence](RELEASE_HISTORY.md)

This is the equation index for the accepted Factory C2 baseline and existing Standard engine, retained unchanged in the Plan D UI/geometric-export preview.

Use the algorithm reference for execution order, acceptance gates and historical development.

Code is authoritative; a formula is not a physical qualification.

**Conventions.** Distances are in mm after normalization, areas in mm², volumes in mm³, angles in radians unless degrees are explicitly written. Vectors below are column vectors; NumPy row arrays multiply by the transpose of the rotation matrix. $Q$ is a surface target, $T$ is a TCP, $h$ is standoff, $P$ is nominal path pitch, $n$ is regional outward unit axis, $m$ is a local unit aim, and $s,d$ are cross-pass and sweep unit directions.

## 1. Units and rigid transformations

Source: [`units.normalize_mesh_mm`](../app/factory/units.py), [`workspace.rigid_matrix`](../app/factory/workspace.py), [`mounting._build_mount`](../app/factory/mounting.py).

For STL/OBJ, $v_{mm}=k v_{source}$ with $k=0.001,1,10,1000,25.4,304.8$ for µm, mm, cm, m, in, ft respectively. STEP arrives in mm and uses $k=1$. Metadata is preferred; unknown units use a size heuristic, not measurement. For finite positive maximum raw extent $d$, the fallback suggestion is mm if $d>100$, cm if $1<d\le100$, otherwise m. Unresolved evidence falls back to mm; an explicit mesh unit overrides the estimate. Manual correction of normalized vertices uses $v_{new}=v_{old}(k_{new}/k_{old})$. Physical process parameters remain in mm. See [`rescale_normalized_mesh`](../app/factory/units.py) and [`unit_detector.py`](../app/factory/unit_detector.py).

$$M=\begin{bmatrix}R&t\\0&1\end{bmatrix},\quad p_w=Rp_l+t,\quad n_w=Rn_l.$$

Require $R^TR=I$ and $\det R=1$ within absolute tolerance $10^{-8}$; last row tolerance $10^{-9}$. Normals are not translated.

For mounting, let $n$ be the selected outward normal and $a$ a tangent hint. Set $u=\operatorname{unit}(a-(a\cdot n)n)$, $b=n\times u$, and

$$R_0=\operatorname{diag}(1,-1,-1)[u,b,n]^T,\qquad R=R_z(\gamma)R_y(\beta)R_x(\alpha)R_0.$$

The user angles are extrinsic XYZ in degrees. For source contact $q$ and world contact $c=(x_c,y_c,H)$, where $H$ is requested height,

$$t=c-Rq,\qquad p_w=R(p_l-q)+c.$$

Require $(Rn)_z\le-\cos75^\circ$ and reject floor penetration below $-10^{-7}$ mm. The limit is geometric, not a permitted industrial load angle.

## 2. Standard route generation

### 2.1 Boundary Box

Source: [`bbox_generator.generate_bbox_route`](../app/path/bbox_generator.py).

$$\Delta=0.85P.$$

Planar lanes use the nominal step and alternating direction. Standoff and coverage are not supported by this mode.

### 2.2 Adaptive

Sources: [`face_grid_generator.generate_adaptive_grid_route`](../app/path/face_grid_generator.py), [`adaptive_refinement.py`](../app/path/adaptive_refinement.py). The existing [algorithm description](ALGORITHM_REFERENCE.md#3-adaptive--regional-axis-surface-following) specifies eligibility and sampling.

$$g=\min\left(2,\sqrt{1+\left(\frac{m\cdot s}{m\cdot n}\right)^2}\right),\qquad G(u)=\int_{u_0}^{u}g(t)\,dt.$$

$g$ is a dimensionless sampled slope compensation for suitable visible normals. The integral is a mathematical interpretation of sampled accumulation, not an analytic solver.

$$T=Q+hn,\qquad \epsilon_z=\max(10^{-8},\min(0.5,0.05h))\ \mathrm{mm}.$$

The offset is along the regional axis. The depth tolerance preserves critical profile knots; it is not a coating tolerance.

### 2.3 Conform

Sources: [`face_grid_generator.generate_conform_route`](../app/path/face_grid_generator.py), [`conform_refinement.py`](../app/path/conform_refinement.py), [`r5_math.average_source_aim`](../app/path/r5_math.py).

For cross-pass span $W$, projected lower bound $s_{min}$ and positive pitch $P$:

$$N=\max(1,\lceil W/P-10^{-10}\rceil),\quad q=W/N,\quad s_k=s_{min}+(k+0.5)q,\quad 0\le k<N.$$

The generic plane/edge intersection for edge $A\to B$ and signed distances $a=s\cdot A-s_k$, $b=s\cdot B-s_k$ is $X=A+a(B-A)/(a-b)$ for a crossing with $a\ne b$. This is a geometric derivation, not a statement about library coplanar-edge handling.

$$T_i=Q_i+h m_i,\qquad l_i=\sum_{j<i}\|Q_{j+1}-Q_j\|.$$

Source-aim averaging integrates a piecewise-linear normal field over a clipped arc-length interval $[l_i-r,l_i+r]$ and normalizes the result. Here $r$ is the averaging radius. The aim correction is limited by $\min(\theta_{configured},15^\circ)$ and the original selected hemisphere. Candidate changes must pass existing visibility, standoff and continuity checks.

### 2.4 Mesh Flow

Sources: [`lane_planner.generate_lane_planes`](../app/meshflow/lane_planner.py), [`r5_math.corridor_knots`](../app/path/r5_math.py), `maximal_support_links` in the same file.

Let $p_0$ be the mean region triangle centroid and $s$ the spacing direction. The projected bounds relative to $p_0$ are $s_{min},s_{max}$.

$$W=s_{max}-s_{min},\quad N=\max(1,\lceil W/P\rceil),\quad q=W/N.$$

$$o_k=p_0+(s_{min}+(k+0.5)q)s,\quad s\cdot(X-o_k)=0.$$

The reference fit tolerance is $\min(5,0.1h)$ mm. For an increasing profile station $x_j$ and feasible support height interval $[L_j,U_j]$, a line through $(x_i,y_i)$ with slope $a$ must satisfy

$$\max_{j>i}\frac{L_j-y_i}{x_j-x_i}\le a\le\min_{j>i}\frac{U_j-y_i}{x_j-x_i}.$$

If explicitly calibrated footprint width $w$ and overlap fraction $o$ are supplied to the lane-pitch helper, $P=w(1-o)$, $0\le o<1$. This does not establish calibrated deposition or GUI exposure. Global Mesh Flow executable OLP remains preview-only under the existing gate.

### 2.5 Geodesic helper (not a fifth current GUI mode)

Source: [`geodesic_generator.generate_geodesic_route`](../app/path/geodesic_generator.py). The helper uses the optional potpourri3d heat-method distance solver and iso-contours. It is documented for future investigation, not introduced as a dependency or new mode by this patch.

For spray width $w$ and overlap percentage $O$, the helper uses $\Delta=\max(1,0.85w(1-O/100))$ mm. Let $D(v)$ be the solver distance from seed vertices and $D_{max}$ its maximum finite value. Normal contour levels are $\Delta/2+k\Delta<D_{max}$; if $D_{max}<\Delta/2$, the helper uses $\max(D_{max}/2,10^{-3})$.

Regions above 200,000 faces use the existing slicer fallback (after dependency import).

## 3. Motion and sampled coverage

Sources: [`r5_math.angle_stats`](../app/path/r5_math.py), `run_stats`; [`curvature_metrics.py`](../app/path/curvature_metrics.py); [`face_grid_coverage.py`](../app/path/face_grid_coverage.py).

$$L=\sum_i\|T_{i+1}-T_i\|,\quad \theta=\operatorname{atan2}(\|u\times v\|,u\cdot v),\quad B=\sum_i\max(0,-(T_{i+1}-T_i)\cdot d).$$

Here $u,v$ are consecutive normalized nonzero directions, $B$ is backward travel in mm, and $L$ is polyline length. At constant linear speed $v_s>0$, $L/v_s$ is an ideal duration, not actual controller cycle time.

For arc-resampled positions $q_i$ and positive sample spacing $\Delta_s$:

$$\delta^2q_i=q_{i+1}-2q_i+q_{i-1},\qquad E_{smooth}=\sum_i\|\delta^2q_i\|^2.$$

$$\kappa_i\approx\frac{\|\delta^2q_i\|}{\Delta_s^2},\qquad E_\kappa=\sum_i(\kappa_{i+1}-\kappa_i)^2.$$

These discrete diagnostics are not a continuous curvature proof. Apply within one contiguous run. Curvature has units mm⁻¹; the penalties above have units mm² and mm⁻² respectively.

Coverage uses seven barycentric samples per eligible face and nominal footprint radius $P/2$. Track sampling uses at least $\max(1,\lceil L/(P/12)\rceil)$ subdivisions per segment. Candidate checks include nearest-12 target samples and normal compatibility greater than 0.5 (unsigned where applicable).

$$A_{hit}=\sum_f A_f H_f/7,\qquad C=100\frac{A_{hit}}{\sum_f A_f}.$$

$A_f$ is eligible triangle area, $H_f$ is its number of hit samples, and $C$ is coverage percent for a nonzero denominator. Targets are conceptually recovered by $Q=T-hm$ using the mode's applicable aim. Eligibility differs between modes. This is a geometric estimator, not film thickness.

## 4. Factory arrangement and camera

Sources: [`layout.grid_plan`](../app/factory/layout.py), `group_bounds`; [`workspace.parallel_fit`](../app/factory/workspace.py).

For workpiece-group footprint width $w_i$ and depth $d_i$, with $N$ instances and $c$ columns, $r=\lceil N/c\rceil$. Column and row maxima are $W_j=\max_{i\in C_j}w_i$ and $D_k=\max_{i\in R_k}d_i$.

$$L_x=\sum_j W_j+(c-1)g_x,\quad L_y=\sum_k D_k+(r-1)g_y.$$

With positive scale $S=\max(10^{-6},\max_i(w_i,d_i))$, define numerically floored widths/depths at $S10^{-12}$. The layout score is

$$J=\frac{L_xL_y}{\max(\sum_iw_id_i,10^{-15}S^2)}+\lambda\left|\ln(L_x/L_y)-\ln(a)\right|.$$

$\lambda=0.8$ and target aspect $a=1$ are defaults, not physical constants. The score is dimensionless. Physical gaps $g_x,g_y$ are selected in mm (GUI default 300); relative preview gap is $0.15S$. This is deterministic grid packing, not a global packing optimum.

Camera half-height for aggregate AABB half-extents $e$, view-up $u$, camera-right $r$ and viewport aspect $a$:

$$S_{cam}=1.12\max(|u|\cdot e,|r|\cdot e/a,10^{-6}).$$

This is display geometry only. It cannot change physical placement.

## 5. Factory topology and reconstruction

Sources: [`topology.analyze_mesh`](../app/factory/topology.py), `_small_caps`, `_split_vertex_fans`, `_separate_sheet_groups`; [`boundary_repair.repair_exact_seams`](../app/factory/boundary_repair.py), `diagnose_near_seams`.

For triangle $a,b,c$, $A=\| (b-a)\times(c-a)\|/2$. Exact zero cross products are removed in the auxiliary repair copy. Indexed duplicate faces are detected ignoring orientation after exact coordinate deduplication. Original normalized source triangles remain authoritative for painting, contact and obstacles.

For an undirected edge $e$, incidence $N(e)$ is its number of incident faces. $N=1$ identifies a boundary; $N=2$ is ordinary edge connectivity; $N>2$ is overloaded. Two incidences alone do not prove a manifold vertex or consistently oriented closed solid.

Independent vertex fans are separated without moving coordinates. Exact seams are retriangulated only with a unique reversed collinear chain and verified incidence reduction.

For component mean vertex position $\bar v$, write $a_i,b_i,c_i$ relative to $\bar v$. Signed volume and its numerical floor are

$$V=\frac16\sum_i a_i\cdot(b_i\times c_i),\quad V_{min}=\max(10^{-15},32\epsilon_{mach}D_c^3).$$

$D_c$ is component bounding-box diagonal. Volume is checked only when boundary, overloaded-edge and singular-vertex counts are zero and winding is consistent. Negative volume beyond the floor may be reoriented during repair. This does not exhaustively check self-intersection.

Let $D$ be source bounding-box diagonal and $l_1,l_2$ the edge lengths of two candidate boundary edges. The reversed endpoint gap $g$ must satisfy

$$0<g\le\min(0.05,10^{-4}D,0.02l_1,0.02l_2),\qquad e_1\cdot e_2\le-0.995l_1l_2.$$

$e_1,e_2$ are directed edge vectors. Candidates must be mutually unique in the bounded neighbor search. **Diagnostic only:** no approximate welding is performed.

For inferred caps, maximum loop diameter $D_{cap}=\min(1,0.001D)$ mm; permitted loops have 3–32 corners, simple degree-two boundary and consistent convex planar orientation. Planarity tolerance is $\max(10^{-10},10^{-8}d_{loop})$ mm. Obstructed or ambiguous loops are rejected.

Inferred caps use negative provenance IDs and cannot be used as contact/paint surfaces or definitive source solid proof.

## 6. Contact and fixture mathematics

Sources: [`mounting.py`](../app/factory/mounting.py), [`contact_geometry.ContactAnalysis`](../app/factory/contact_geometry.py), `adaptive_fixture`; [`mount_search.support_centre_offset`](../app/factory/mount_search.py).

For a transformed triangle $a,b,c$, let $u=b-a$, $v=c-a$, and $\delta=(x,y)-a_{xy}$. With 2D determinant $[p,q]=p_xq_y-p_yq_x$,

$$\alpha=\frac{[\delta,v_{xy}]}{[u_{xy},v_{xy}]},\qquad \beta=\frac{[u_{xy},\delta]}{[u_{xy},v_{xy}]},\qquad z=a_z+\alpha u_z+\beta v_z.$$

Require nonvertical projection ($|[u_{xy},v_{xy}]|\ge10^{-14}$) and barycentric inclusion with tolerance $10^{-10}$. Lowest height is selected before normal filtering, so upper surfaces cannot hide an obstruction. Contact normal must face down within the configured 75° bound. Triangle clipping and cap proof use actual source triangles, not diagnostic closures.

For maximum source extent $D_s$, local geometry tolerance is $\tau=\max(10^{-6},\min(10^{-4},10^{-9}D_s))$ mm.

### 6.1 Nominal fixture dimensions

For rotated extents $w,d$ and $D=\max(1,\text{maximum mounted extent})$:

$$B_x=\max(100,0.45w),\quad B_y=\max(100,0.45d),\quad W=\max(15,0.12\min(B_x,B_y)).$$

The nominal planar pad width is $P_p=\max(8,\min(1.3W,0.08D))$. Automatic planar pad search can reduce the pad, never explicit dimensions. For automatic adaptive columns, retain $W=\max(8,W_{existing})$ independently of pad width; adaptive candidate pad floor is 10 mm. Standard automatic post proposals start at 15 mm.

The transition adapter uses initial height $h_a=\max(5,|W-P_p|/2)$, attempting $h_a,2h_a,4h_a$. Only complete clear assemblies are accepted. These dimensions are geometric defaults, not a strength or load calculation.

### 6.2 Current adaptive support-set objective

Let $x_i\in\mathbb R^2$ be the horizontal centre of pad $i$, $t$ the projected area-weighted source triangle centroid, $d=(d_x,d_y)$ the mounted XY spans floored at $10^{-6}$, $k$ the number of pads, and $p_*$ the preferred adaptive pad width. Division by $d$ is componentwise.

$$\bar x=k^{-1}\sum_i x_i,\qquad C=\|(\bar x-t)/d\|_2.$$

$$A=\frac{\sum_i p_i^2}{kp_*^2},\quad b=\|\max(\min_i x_i-t,t-\max_i x_i,0)/d\|_2.$$

For multiple supports add the population standard deviation of $\|(x_i-t)/d\|_2$ to $b$. Spread $S$ is zero for a pedestal, $\|(x_1-x_2)/d\|_2$ for dual post, and the smaller singular value of the centered, normalized contact coordinates for a four-post frame.

$$J=C+0.35b-0.24S-0.025A.$$

The weights are **heuristics**, not fitted or mechanically certified constants. The dual-post separation is at least 16 mm; the smaller unnormalized frame singular value is at least 8 mm. Base containment, full footprint, separation and source clearance are necessary feasibility checks.

The outer anchor search compares normalized post-centre offset with thresholds 0.20 (explore alternatives) and 0.12 (may stop). This is a separate heuristic from $J$. It does not prove a global minimum or centre of mass.

## 7. Clearance and eligibility

Source: [`validation.validate_layout`](../app/factory/validation.py), `validate_model`, `preview_eligibility`.

For XY bounds of groups $A$ and $B$, $s_x=\max(l_{Ax}-h_{Bx},l_{Bx}-h_{Ax})$ with analogous $s_y$. A pair fails conservative clearance when $s_x<g_x-\epsilon$ and $s_y<g_y-\epsilon$; default numerical epsilon $10^{-7}$ mm. Bounds include fixtures and locked hidden instances. This is not an exact distance calculation.

Source-triangle contact, pad proof, convex-solid penetration and component containment are checked separately. No formula alone authorizes a robot trajectory. Only a locked report covering the current workspace revision and all workpieces permits preview eligibility.

VALID without findings permits normal eligibility; UNCERTAIN with only explicit TOP-001 findings permits restricted eligibility; all other states block it.

## 8. Verification and future formulas

The frozen baseline passed 319 targeted and 711 full strict Windows tests. Read [release evidence](RELEASE_HISTORY.md#phase-b-scope-freeze--10-december-2026) for the exact test conditions and real-model limitations.

C2 implements bounded geometric transfer planning and known polyline lengths, not globally optimal cell-wide routing. See [C2 mathematics](C2_MATHEMATICAL.md) and [transfer planning](C22_TRANSFERS.md). Trigger timing, robot kinematics, full tool swept volume and coating deposition are **not implemented Factory mathematics**. Keep proposed equations labelled as proposals until their implementation and regression evidence exist. See [Phase C handover](PHASE_C_HANDOVER.md).


## Identity invariant

A route and its coverage context must refer to the same captured geometry and generation parameters. Changing these inputs invalidates export eligibility; no change to existing numerical formulas is intended.
