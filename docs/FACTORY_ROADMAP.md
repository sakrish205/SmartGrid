# Factory development roadmap

[Factory guide](FACTORY_GUIDE.md) · [Transfer planning](TRANSFER_PLANNING.md) · [Validation](FACTORY_VALIDATION.md)

## Current foundation

Factory manages independent workpieces, virtual fixtures, arrangement and geometric review. It shares path generation with Standard and can publish checked inter-workpiece transfers and geometric exports.

## Future development

- Improve continuous paths across complex regions and investigate additional flow patterns.
- Extend mounting and arrangement optimization without weakening contact checks.
- Develop full-cell robot-aware clearance, reachability and joint-limit validation.
- Investigate executable Factory output only after the necessary validation and controller-specific qualification.
- Complete project Save/Open and AutoSave integration if the internal storage foundation is retained.

These are improvement opportunities, not available features. Geometric coverage is not physical coating thickness, and virtual fixtures are not load-rated designs.

## Acceptance approach

Use representative parts, explicit failure cases, measured before/after comparisons and regression tests. Validate external OLP imports and physical robot behavior independently.
