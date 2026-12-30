# Factory layout — Algorithm reference

[Home](../README.md) · [User guide](USER_GUIDE.md) · [Factory guide](FACTORY_GUIDE.md) · [Algorithms](ALGORITHM_REFERENCE.md) · [Technical reference](TECHNICAL_REFERENCE.md)

> Scope: geometric planning and review, not production qualification.

## Identity and mutation algorithm

1. Construct physical keys per instance from geometry identity, transform, fixture, source unit and surface intent.
2. Construct independent path keys from settings, regions and individual path overrides.
3. Build a cell fingerprint from physical keys, configuration, lock state and instance order; unlocked visibility contributes to identity, locked visibility does not.
4. Synchronize at mutation boundaries. Advance revision on changes; stale affected routes and combined trajectory, clear physical review when the cell changes.
5. Capture a one-shot operation ticket and immutable arrays before work; accept only the active current ticket.

```mermaid
flowchart LR
 A[Mutation] --> B[Recompute keys] --> C{Changed?}
 C -->|Yes| D[Advance revision and invalidate]
 C -->|No| E[Keep current state]
```

The layout layer does not generate paths or authorize executable output. shared generation consumes the identity contract. See [source](../app/factory/c1_state.py) and [shared generation algorithm](FACTORY_PATH_ALGORITHMS.md).
