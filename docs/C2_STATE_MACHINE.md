# Factory C2 — operation lifecycle

C1 is the authority for workspace, physical review, profile, operation and per-model revisions.

Capture immutable source snapshots on the GUI thread.

Start a single batch ticket; process one workpiece at a time.

Result and progress signals return to the GUI thread.

Validate each result's identity, ticket, revision, frame, area, target mask, discontinuities and transform before READY.

A valid completed model is displayed immediately.

An ordinary per-model error does not prevent the remaining workpieces from generating.

```mermaid
flowchart TD
 A[Current review and immutable batch] --> B[Generate next workpiece]
 B --> C{Current accepted result?}
 C -->|Yes| D[Publish READY]
 C -->|No| E[Record error / stale]
 D --> F{More jobs and not cancelled?}
 E --> F
 F -->|Yes| B
 F -->|No| G[Finalize batch ticket]
```

Cancellation prevents accepting later queued/incomplete results.

Previously published READY results are retained if the batch signature is still current and shutdown has not started.

Mutation or profile changes invalidate stale evidence.

Shutdown interrupts, waits for the native operation and then finalizes; no worker owns renderer objects.

Selection and display preferences do not alter route inputs.

Removing the last workpiece resets the lock, layout configuration, arrangement plan, selection and review. Global paint settings persist. Removing one model from a nonempty locked workspace retains the layout lock and invalidates the previous review. Actors for removed/stale models are pruned.

## Source-unit transaction and layout

The selected models and revision are captured before the worker runs.

Queued signals deliver complete candidates; selection/revision changes, cancellation and worker failure prevent publication.

Workspace and renderer changes are staged; commit failure restores previous state.

Successful physical change invalidates affected routes and review.

Automatic Floor may repack; fixed-floor infeasibility is an editable preview, not lock eligibility.

Locked or mounted geometry must be unlocked/unmounted before rescaling.

No unit-confidence confirmation state is required.

Arrangement settings commit on edit; mount drafts are explicitly executed once. Inter-workpiece transfer results publish incrementally for adjacent ready routes, with identity checks; unresolved pairs remain gaps. See [C2 closeout](C2_CLOSEOUT.md).


---

## V7.5 documentation audit annotation — 24 December 2026

V7.5 adds readiness and review-freshness checks beyond the historical C2 state machine.

**Evidence and limits:** Based on the uploaded local source snapshot, not a fresh Windows runtime execution. Historical version references elsewhere in this document are retained as history. The final hidden-bug audit, local working-tree comparison, commit and push remain pending.
