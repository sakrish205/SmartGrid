# SmartGrid — Animation and MP4 guide

**Version:** V7.4B.0-preview.8.3 · demonstration preview.

## Start a preview

1. Generate a current path in Standard or Factory Mode.
2. Open the bottom chevron or choose Animation → Open Animation (Ctrl+Shift+A).
3. In Factory, select All or Selected.
4. Press Play or Space. Space pauses and resumes active playback.

```mermaid
flowchart LR
 A[Generate] --> B[Open animation] --> C[Prepare] --> D[Play]
 D --> E[Pause or seek]
```

## Controls

- **Stop:** restore normal scene; retain valid preparation for replay.
- **Restart:** reset the demonstration to the beginning.
- **Close:** end the preview; the chevron remains available.
- **Collapse:** hide controls without stopping playback.
- **Spray / Path / Arrows / Loop:** control the demonstration display.
- **Speed:** change playback rate, not the generated robot path.

## Painted surface

Green paint follows the gun on the original mesh. Surface approximation uses triangle centres, sampled poses and up to nine representative visibility rays per pose.

Swept footprints and bounded adjacency filling improve continuity. Front and rear colours remain independent. Narrow or folded surfaces may still show gaps or approximate paint.

Boundary Box at zero standoff is path-only. Animation paint is not the official coverage estimator or calibrated deposition.

## Factory transfers

Local connectors are orange; checked inter-workpiece transfers are blue and gun-off. Generate fresh routes after changes to geometry, layout or settings.

Mesh Flow compares checked exterior alternatives by length. A checked low fallback can carry a warning. No unchecked shortcut is fabricated.

A missing or stale transfer stops the preview at the gap. Check Factory Coverage / Route Report for the reason and candidate information.

Existing local connectors excluded by clearance checks may appear in the visualization with a persistent warning. This is not execution clearance.

## Export MP4

1. Set the camera and visibility (including mounts, platforms and floor).
2. Choose Export Video, filename, 720p/1080p/4K, FPS and video speed.
3. Watch the live workspace progress as frames are rendered.
4. Cancel if needed; the previous playback state is restored when possible.

```mermaid
flowchart LR
 A[Current View] --> B[Live frames] --> C[Scale and pad] --> D[H.264 MP4]
```

The exporter captures the actual viewport without requesting a new window size for each frame. FFmpeg scales and pads the image; higher resolutions can be upscaled from the viewport.

FFmpeg with libx264 on PATH, or a compatible existing imageio-ffmpeg installation, is required. No encoder is installed automatically.

The video is a geometric demonstration, not a robot program. Full gun-body swept clearance, robot reachability and deposition are not certified.

[User guide](USER_GUIDE.md) · [Factory guide](FACTORY_GUIDE.md) · [Release history](RELEASE_HISTORY.md)


---

## V7.5 documentation audit annotation — 24 December 2026

V7.4 animation documentation is retained as a historical feature guide; painted-surface visualization is approximate and does not certify coverage, collision clearance or executable robot safety.

**Evidence and limits:** Based on the uploaded local source snapshot, not a fresh Windows runtime execution. Historical version references elsewhere in this document are retained as history. The final hidden-bug audit, local working-tree comparison, commit and push remain pending.
