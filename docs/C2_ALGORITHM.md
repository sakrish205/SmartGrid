# Factory C2 — shared generation algorithm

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
