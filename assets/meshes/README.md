# Mesh inventory

This directory contains only mesh files required by current robot assets. URDF/MJCF paths are relative to `assets/`; per-file hashes are recorded in [`../manifest.json`](../manifest.json).

## Mesh groups

| Directory | Role |
| --- | --- |
| `tron2/` | TRON2 visuals and selected collisions |
| `hands/` | Official Revo3 hand visuals and collision geometry for both sides |
| `adapter_v2/` | Current bilateral adapter geometry |
| `wrist_camera_brackets/` | Aligned camera bracket geometry |
| `cameras/` | D405/D455 visuals |

## Collision and provenance notes

The full URDF references 716 unique mesh URIs; the reduced right-arm URDF references 198. Collision geometry follows the official hand model and may contain multiple meshes per link; the `rl_convex` filename is historical and does not assert that every collision shape is convex. Two official DAE visual meshes are converted to derived MuJoCo STL files for scene compilation.

Bilateral palm and thumb collisions (2026-12-19): in the old set, the thin concave `{left,right}_palm_backtrim_v2.obj`, `{left,right}_palm_rubber_link.STL` and `{left,right}_palm_touch_link.STL` each became a single convex hull 6.7-32x their own volume. The thumb CMR/MCP started 6-19 mm inside the palm, blocking thumb motion in Isaac Sim and MuJoCo. Both `{left,right}_hand_base_link` and all 5 `{left,right}_thumb_*` links now use the pieces under `hands/collision/{left,right}/` (with the right side mirrored across Y with reversed face winding from the verified left set, 0.0000 mm Hausdorff symmetry):
- `coacd_20261219/`: CoACD decomposition of the three meshes (deviation at most 1.09 mm).
- `backtrim_erode1mm_*_20261219/`: back-trim pieces moved 1 mm inward so the thumb sweep clears them.
- `hull60_20261219/`: hulls reduced to at most 60 vertices, which keeps PhysX from inflating them past its 64-vertex limit (inward error at most 0.72 mm).

The old meshes stay on disk. Left-hand generator: `scripts/left/` in the dex-rl repository; right-hand meshes are exact Y-mirrors of the left set. The source-to-derived mapping and source hashes are recorded in `assets/manifest.json` and `assets/official_revo3_migration.json`.

The official source revision and unresolved license status are documented in [`../../THIRD_PARTY_NOTICES.md`](../../THIRD_PARTY_NOTICES.md). These assets do not certify mechanical properties or hardware safety.
