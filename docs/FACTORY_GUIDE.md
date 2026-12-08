# Factory workspace guide

[README](../README.md) · [User guide](USER_GUIDE.md) · [Technical reference](TECHNICAL_REFERENCE.md)

Factory Mode prepares several workpieces in one independent preview workspace. Standard Mode remains the single-model path generation and export workspace. Factory preview is not a production cell layout or collision/reachability validation.

## Prepare workpieces

```mermaid
flowchart LR
 A[Ctrl+M: Factory] --> B[Open files and quantities] --> C[Confirm source up-axis and units] --> D[Preview arrangement]
```

Open STL, OBJ or STEP files using Open, Ctrl+O, drag and drop, or Load Models in the viewport menu. Set each quantity with the up/down arrows or type an integer (1–99). Confirm the source up-axis and units; coordinates are not automatically rescaled. The import progress dialog supports cooperative cancellation between native loading operations.

## Manage and configure

Use Workpieces on the full-width ribbon to display or hide the fixed left sidebar. It cannot float, move or resize. Search filters the list, not model visibility. Left-click selects; Ctrl+click extends/toggles selection; Shift+click selects a range in the list. Double-click a list entry to fit the selection. Right-click opens actions for the current selection without selecting a different model.

Visibility checkboxes act on individual rows. Hide / Show acts on selected workpieces, Show All restores all in the sidebar, and Isolate / Restore preserves prior visibility. Remove or Delete removes selected workpieces after confirmation. Rename preserves the instance identity. Visible models are compacted after visibility or removal changes; showing models restores their ordered sequence. This is preview placement only, not physical stand or fixture positioning.

Select one workpiece to edit its stored path mode (Adaptive, Conform, Mesh Flow), pitch and standoff. Multiple selection disables individual parameter editing. Settings and model identity survive arrangement and mode switching. The geometry is not merged.

## View and shortcuts

Home restores LEFT–TOP–FRONT; Fit All frames visible workpieces and Fit Selected frames the visible selection. The workspace camera states are independent. Use the ViewCube for directional navigation; right-click menus omit rotation and directional view entries.

| Shortcut | Action |
|---|---|
| Ctrl+O | Open model(s) |
| Ctrl+H | Recent Models |
| Ctrl+Home | Fit All |
| Ctrl+M | Switch Standard / Factory |
| F11 | Maximize / restore mesh view |
| Delete | Factory selection removal with confirmation, not during field editing |

The sidebar is toggled only by its ribbon button. Standard right-click actions include Load Model, Generate Path, Clear Path, Show / Hide Connectors, Show / Hide Arrows, Fit All and Maximize / Restore. Factory right-click actions include Load Models, Rename, Hide / Show, Isolate / Restore, Remove, Fit Selected, Fit All and Maximize / Restore. Show All is in the sidebar.

## Scope boundary

Factory stands, mounting faces and heights, physical spacing, individual and combined painting trajectories, inter-body transfers and Factory exports are not yet implemented. Use Standard Mode for supported trajectory generation and export, retaining its existing coverage and validation gates. Neither workspace certifies physical robot safety.
