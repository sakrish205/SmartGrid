# Factory layout — State Machine reference

[Home](../README.md) · [User guide](USER_GUIDE.md) · [Factory guide](FACTORY_GUIDE.md) · [Algorithms](ALGORITHM_REFERENCE.md) · [Technical reference](TECHNICAL_REFERENCE.md)

> Scope: geometric planning and review, not production qualification.

## Route state lifecycle

```mermaid
stateDiagram-v2
 [*] --> EMPTY
 EMPTY --> GENERATING: eligible request
 GENERATING --> READY: current successful result
 GENERATING --> FAILED: current failed result
 GENERATING --> CANCELLED: cancelled or interrupted
 GENERATING --> STALE: changed identity
 READY --> STALE: input change
 STALE --> GENERATING: eligible request
 FAILED --> GENERATING: retry
 CANCELLED --> GENERATING: retry
```

`StateManager` owns the active ticket and review identity. `begin_route` first checks workspace generation eligibility. `finish_route` rejects a foreign ticket; the active completion consumes the ticket and marks the combined trajectory stale if it exists. Profile changes stale nonempty routes. Removing an instance removes its route state. Nonfinite or unsupported fingerprint inputs invalidate review and stale routes.

The trajectory enum includes EMPTY, PLANNING, VERIFYING, READY, RESTRICTED, STALE, FAILED and CANCELLED; layout defines identity rather than implementing every later trajectory transition. See [source](../app/factory/c1_state.py), [shared generation lifecycle](FACTORY_PATH_STATES.md).
