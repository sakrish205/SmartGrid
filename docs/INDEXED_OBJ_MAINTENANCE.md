# V7.2B.1 maintenance — indexed OBJ preservation

> Historical maintenance record; current Factory baseline is documented in [C2 closeout](C2_CLOSEOUT.md).

Baseline: published `v7.2B`, commit `d86d4a09adefe6b1dbdd453b783d766d736c648e`.
This maintenance release is not a Phase C implementation. The original v7.2B tag remains unchanged.

## Confirmed failure and correction

The R5.7 car-body OBJ had 160,052 indexed vertices, 322,104 triangles, no boundary or overloaded edges, and five negative-volume shells.

The previous loader merged 43 vertex identities, introduced two overloaded edges and reoriented the five negative shells.

Coordinate coincidence is not the same as indexed connectivity.

Factory Mode now opts in to preservation for closed, consistently wound, finite, nondegenerate OBJ sources.

The loader retains their indexed representation and winding, and tags that representation for Factory topology analysis.

Unit normalization preserves the marker.

The analysis does not merge, split, cap, or reorient that representation; all source triangles remain authoritative.

Standard Mode, STL, STEP and open or damaged OBJ sources keep their previous paths.

## Conservative containment contract

Repeated coordinates within or between shells remain ambiguous, even if all local vertex links are valid. The existing `nonmanifold_vertices` report field includes unresolved geometric coincidence; it is not a pure indexed vertex-link count. Where local topology supports a signed volume, it is reported without reorienting the shell. A negative signed volume remains unresolved, not a certified positive solid. No nested cavity containment proof, global self-intersection proof, or automatic Boolean repair is added. Existing positive-component containment queries may conservatively report material inside a potential cavity. No export or preview gate has been relaxed.

## Verification and handover

Run the eight new regression cases and the full baseline regression suite (719 expected tests in total).

Audit the R5.7 OBJ through the actual Factory loader, normalization and topology pipeline, then reimport in the GUI and repeat the mounting/review configurations.

A topology-only UNCERTAIN result is acceptable; VALID is not a required outcome.

Keep the original v7.2B release immutable.

Phase C can use the verified maintenance baseline and continue to distinguish topology, geometry, containment and executable authorization.

Windows verification: 327 targeted tests and 719 full strict tests passed; the actual R5.7 OBJ audit passed and a GUI review returned the expected UNCERTAIN classification.

Remaining manual mounting configurations and Standard Mode smoke testing were not separately confirmed.

No complete cavity or global self-intersection qualification is claimed.


---

## V7.5 documentation audit annotation — 24 December 2026

Indexed OBJ maintenance remains a compatibility task; any geometry preprocessing change requires import, normals, units and path-regression verification.

**Evidence and limits:** Based on the uploaded local source snapshot, not a fresh Windows runtime execution. Historical version references elsewhere in this document are retained as history. The final hidden-bug audit, local working-tree comparison, commit and push remain pending.
