# Mounting engineering requirements

[Factory guide](FACTORY_GUIDE.md) · [Layout algorithms](FACTORY_LAYOUT_ALGORITHMS.md) · [Mathematics](FACTORY_LAYOUT_MATHEMATICS.md)

## Purpose

Mounting creates a virtual support for a workpiece. The original requirement was to preserve the source geometry while allowing independent placement and fixture review.

## Current design

Mounting accepts a common specification or individual specifications. Source identity and mounting specification determine reusable preparation. A picked triangle belongs to one workpiece.

Candidate supports are evaluated geometrically. With automatic dimensions, bounded alternative anchors may be considered when the initial support is infeasible or off-centre. Named contact sides remain fixed; Automatic can examine eligible sides.

```mermaid
flowchart LR
 A[Contact specification] --> B[Prepare candidate] --> C{Geometric checks}
 C -->|Pass| D[Provisional fixture]
 C -->|Fail| E[Try eligible alternative or report failure]
```

## Review contract

Lock and Validate is separate from mounting. It reviews the physical layout, including hidden instances. Uncertainty must be reported; a provisional stand is not proof of mechanical safety.

## Improvement opportunities

Benchmark contact search on varied meshes. Expand feasible support configurations and investigate load-aware fixture evaluation separately from geometric checks. Preserve immutable source geometry, existing clearances and explicit cancellation behavior.

## Verification

Check individual and shared source instances, named and automatic sides, manual contact, cancellation, invalid support and arrangement conflicts. Mechanical load capacity requires separate engineering qualification.
