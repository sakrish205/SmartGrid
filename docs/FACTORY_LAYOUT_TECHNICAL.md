# Factory layout — Technical reference

[Home](../README.md) · [User guide](USER_GUIDE.md) · [Factory guide](FACTORY_GUIDE.md) · [Algorithms](ALGORITHM_REFERENCE.md) · [Technical reference](TECHNICAL_REFERENCE.md)

> Scope: geometric planning and review, not production qualification.

## Ownership and interfaces

`Workspace` owns a GUI-thread `StateManager`. `geometry_key` preserves vertex and face order. `keys` caches geometry hashing within a single key calculation but keeps separate instance physical and path identities. `immutable_array` constructs a bytes-backed ndarray; `Snapshot` captures instance identity, vertices, faces, transform and settings key.

`Ticket` is frozen and carries workspace ID, operation ID, revision, signature, kind and optional model ID. `begin` disallows concurrent active operations; `finish` checks identity and always clears the consumed active ticket. `bind_review` binds only a report with matching input fingerprint and workspace revision; `review_current` additionally checks report object identity. Controller sender checks complement this authority.

Relevant sources: [state manager](../app/factory/c1_state.py), [workspace](../app/factory/workspace.py), [controller](../app/factory/controller.py), [snapshots](../app/factory/c2_snapshots.py). layout is not a standalone planner or robot exporter. Historical shared generation acceptance is recorded in [closeout](FACTORY_VALIDATION.md).
