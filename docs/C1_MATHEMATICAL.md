# C1 MATHEMATICAL reference (historical foundation)

> Historical C1 foundation. Current implemented C2 behavior and evidence: [C2 closeout](C2_CLOSEOUT.md) and [state lifecycle](C2_STATE_MACHINE.md).

StateManager is owned by Workspace.

Baseline mutation methods retain their legacy revisions; outer mutation boundaries compare content and advance independent instance counters and a workspace revision.

Controller uses sender checks and one-shot tickets for mounting and review, with cancellation and current content checks.

Existing preview eligibility is retained; generation eligibility additionally requires a bound physical review and no pending drafts or busy operation.

Source indexing and signed winding are hashed without repair.

Numeric snapshot arrays use immutable bytes-backed storage.

Physical review hashes all physical members when locked, including hidden workpieces.

Individual changes stale affected route states; combined state becomes stale.

Ticket acceptance requires identity, revision, fingerprint and non-cancelled completion.

No robot executable authority or actual generation is introduced.

Limitations: full transition and result stores, full immutable worker payloads and native GUI verification remain outstanding; see INSTALL.md.


---

## V7.5 documentation audit annotation — 24 December 2026

Historical C1 formulas remain the mathematical baseline. Current Factory geometry uses normalized millimetres; do not infer physical stability from geometric support-centre calculations.

**Evidence and limits:** Based on the uploaded local source snapshot, not a fresh Windows runtime execution. Historical version references elsewhere in this document are retained as history. The final hidden-bug audit, local working-tree comparison, commit and push remain pending.
