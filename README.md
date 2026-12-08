# ProximityMesh

## Rendering

Nearby surface samples are drawn as camera-facing quads, one mesh per point style
(`far`, `mid`, `near`, `danger`). Each style is backed by a `LowLevelMesh` (visionOS 2+)
that is allocated once with room for `ProximityConfig.maxPointCount` points and refilled
in place on every update, so no `MeshResource` is regenerated per tick.

- `maxPointCount` caps the visible points and sizes those buffers
  (4 vertices and 6 indices per point and style).
- `updateInterval` sets how often the buffers are refilled (default: 0.1 s).
