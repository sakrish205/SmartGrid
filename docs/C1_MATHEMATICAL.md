# Factory C1 — Mathematical reference

[Home](../README.md) · [User guide](USER_GUIDE.md) · [Factory guide](FACTORY_GUIDE.md) · [Algorithms](ALGORITHM_REFERENCE.md) · [Technical reference](TECHNICAL_REFERENCE.md)

> Scope: committed V7.5 development checkpoint `6ac0204`. This is a geometric planning tool, not a production qualification. Historical results are not a fresh runtime test.

## Fingerprints and invariants

Let $H$ denote the typed, length-framed SHA-256 encoding in `fingerprint`. Arrays encode dtype, shape and contiguous little-endian bytes; mappings sort string keys, while sequences retain order. Floating-point values must be finite. The geometry key includes indexed vertices and faces, up-axis, preservation metadata and topology report. Reordering triangles changes identity even when the visible shape is unchanged.

For instance $i$, use $P_i=H(G_i,T_i,F_i,U_i,I_i)$ for geometry, transform, fixture, unit and intent; $S_i=H(s_i,r_i,o_i)$ for path settings, regions and override. The cell key $C$ hashes physical keys, layout config, lock state and ordered IDs, plus visible IDs only when unlocked. The operation signature is $H(C,S,profile)$.

Acceptance requires matching signature and revision, the active ticket object, and absence of cancellation, closing or interruption. These are equality predicates, not geometric tolerances. Immutable bytes-backed snapshots prevent in-place mutation of captured numeric arrays. See [implementation](../app/factory/c1_state.py) and [geometric mathematics](MATHEMATICAL_REFERENCE.md).
