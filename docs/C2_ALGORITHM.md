# Factory C2 — shared generation algorithm

Standard and Factory both call `app/path/generation_service.py`. Adaptive uses the existing refined raster and Standard merge/frame restoration, Conform uses the existing raster/R5 adaptation and guarded merge, and Mesh Flow uses the existing global planner once for the normalized set of paint regions. Standard's exclusion selection convention for Mesh Flow remains unchanged. Factory uses positive paint-region selection and Automatic selects all eligible named directions. No separate extracted meshes or Factory-specific lane mathematics are used. Unsupported Adaptive/Conform `both` direction must be changed to horizontal or vertical; Mesh Flow keeps its automatic direction and sweep.

```mermaid
flowchart LR
 A[Standard / Factory] --> B[Normalize inputs]
 B --> C[Existing Adaptive / Conform / Mesh Flow]
 C --> D[Existing Standard merge]
 D --> E[Shared coverage estimate]
```

For each Factory workpiece, the worker reconstructs the immutable source snapshot with identical vertex and triangle ordering.

It excludes known mounting face IDs from target masks.

The original whole mesh remains available to existing first-surface logic.

Nozzle radius and orientation limits are captured at operation start.

Mesh Flow receives the captured profile through its existing C2 hook; Conform's optional R5 stage uses a thread-context profile rather than re-reading mutable configuration.

Adaptive/Conform positive-standoff connectors are checked using the existing Standard automatic segment clearance routine.

Blocked or unverified connections are omitted; paint intervals are not bridged by newly invented straight lines.

At zero standoff the connection clearance check is not applicable and unverified connections are omitted.

Mesh Flow retains its existing verified global connectors.

Discontinuities are explicit adjacent paint pass IDs.

Sampling mounting contact rays rejects a known hit on an excluded mounting face; unresolved rays are counted, reported, and remain unverified rather than causing blanket preview rejection.

No continuous contact, coating, fixture, cell, robot, or execution certification is asserted.

## Future updates

Change the original algorithm module or the shared orchestration once, and both modes consume it. Keep Standard display and export separate from Factory workspace scheduling. C2 implements bounded gun-OFF inter-workpiece transfer previews (see [transfer planning](C22_TRANSFERS.md)); full cell-wide validation and robot execution qualification remain later tasks.


---

## V7.5 documentation audit annotation — 24 December 2026

The retained C2 path contracts coexist with V7.5 region generation and Factory review gates. Avoid treating preview-only results as production acceptance.

**Evidence and limits:** Based on the uploaded local source snapshot, not a fresh Windows runtime execution. Historical version references elsewhere in this document are retained as history. The final hidden-bug audit, local working-tree comparison, commit and push remain pending.
