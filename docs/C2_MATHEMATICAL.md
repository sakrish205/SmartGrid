# Factory C2 — mathematical contract

For a proper rigid transform `T=(R,t)`, a TCP point is transformed as `p_world = R p_local + t`. Surface normals and tangents use only `R`; translation never changes orientations. Route length and source-face area are invariant. Validate finite points, unit and orthogonal TCP axes, a proper frame determinant, exact connector endpoints, immutable arrays, identity and operation revision. A discontinuity contains no invented motion coordinates.

Pitch is the existing nominal lane spacing. Do not apply an additional Factory overlap factor. Existing automatic waypoint spacing is represented by zero in generator calls. Standoff is applied by the existing generators, not offset again by Factory.

## Coverage

Both modes call the same existing coverage estimator: visible eligible reference for Adaptive/Conform, and owned candidate masks for Mesh Flow.

Width uses Standard's current pitch-as-estimator-width convention; this is not a calibrated spray cone or deposition model.

Adaptive/Conform use the union of original and refined classification for requested scope; known mounting exclusions and sampled visibility can reduce eligible scope.

Mesh Flow uses owned masks.

Source face states: 0 grey excluded/unselected, 1 red uncovered, 2 yellow partial, 3 green covered.

The original estimator uses area-weighted seven-point triangle sampling and normal-compatible track proximity, not full occlusion or film thickness.

`requested = eligible + excluded/uncertain`; `eligible = covered + uncovered`.

`coverage_i = 100 * covered_i / eligible_i` when eligible is positive and an estimate exists. For combined coverage, sum covered and eligible areas over current known estimates, then divide; never average percentages. Missing/stale estimates are explicitly omitted and the report identifies how many models contributed. If coverage is unavailable, pre-visibility candidate area is labelled candidate, not measured coverage or a zero result.

## Source scale and transfer length

For a source-unit correction, `p_new = p_old * F_new / F_old`, where both point arrays are in mm; STEP kernel output is already in mm. Apply the ratio to geometry, not pitch, standoff, stand dimensions or floor gaps. Geometry is not a rigid-pose edit; invalidate affected derived routes and review.

For a checked transfer polyline `p_0, ..., p_n`, length is `sum(||p_i - p_(i-1)||)` in mm. Known total travel is the sum of accepted paint, local transit and inter-workpiece transit lengths; unresolved gaps have no invented coordinates or length. See [transfer planning](C22_TRANSFERS.md).


---

## V7.5 documentation audit annotation — 24 December 2026

C2 equations and units are retained as historical reference; current V7.5 performance or physical qualification cannot be inferred from them.

**Evidence and limits:** Based on the uploaded local source snapshot, not a fresh Windows runtime execution. Historical version references elsewhere in this document are retained as history. The final hidden-bug audit, local working-tree comparison, commit and push remain pending.
