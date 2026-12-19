# Robot assets

[English](README.md) | [简体中文](README.zh-CN.md)

Use `assembly.urdf` and `scene.xml` for the bilateral physical assembly (BrainCo Revo3 MT `UTL1` left / `UTR1` right hardware geometry, without tactile marker links). Use `assembly_mt_touch.urdf` for bilateral visualization with the 534×2 MT piezoresistive tactile markers, and `revo3_mt_tactile_points.json` for programmatic per-point MT tactile transforms (upstream `BrainCoTech/brainco-description@e85cf1f`, 2026-12-09 layout). Use the two URDFs under `training/` for the model5200 training lineage:

- model5200_official_aligned_20261023_icp.source.urdf is the source model for retargeting and asset binding.
- model5200_official_aligned_20261023_importer_runtime.urdf is the Isaac importer input.

Both training URDFs retain the merged base/wrist topology, adapter flange, and PACE hand `<limit effort>`, while adding upstream TRON2 right-arm limits and `DACH_TRON2A` collision meshes, upstream 2026-11-07 Revo3 right-hand joint limits, and the 144-hull `revo3_system/optimized/right_20261027` hand collision set. All URDFs omit `<dynamics>` tags to avoid Isaac Sim 5.x importing legacy unitless `physxJoint:jointFriction`; joint friction and viscous damping are supplied via actuator config from the sidecar JSONs. training/manifest.json records both the current and the original model5200 SHA-256. Their relative mesh references resolve under training/meshes/; training/manifest.json verifies every file. The runtime model has 28 moving joints and 153 collisions.

From the repository root, run:

```bash
python3 -m unittest discover -s tests -v
```

This verifies hashes and closure. Importer overrides are documented in the training manifest; per-joint Revo3 hand dynamics from PACE identification are in training/revo3_pace_sysid.json, and TRON2 right-arm PD gains (aligned with robot config.yaml) and upstream armature/friction/damping are in training/tron2_arm_dynamics.json. Neither is a hardware limit.
