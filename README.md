# TRON2 + Revo3 Assembly Models

This repository preserves the unchanged full visual assembly and packages new robot assets for a fresh run using the original model_5200 training framework. The new 6e/8e URDF asset set is incompatible with the historical model_5200.pt checkpoint, which was bound to earlier 2776/f898 assets.

[English](README.md) | [简体中文](README.zh-CN.md)

## Contents

- [Choose a model](#choose-a-model)
- [Preview and verification](#preview-and-verification)
- [Limits](#limits)

## Choose a model

| Model | Use it for | Moving joints |
| --- | --- | ---: |
| [Full assembly](assets/assembly.urdf) | Bilateral visualization and full robot description (Revo3 MT `UTL1`/`UTR1` physical geometry, no tactile marker links) | 58 |
| [Full assembly with MT tactile markers](assets/assembly_mt_touch.urdf) | Bilateral visualization with BrainCo Revo3 MT (`UTL1`/`UTR1`) 534×2 piezoresistive tactile markers | 58 |
| [Training source](assets/training/model5200_official_aligned_20261023_icp.source.urdf) | Retargeting and source-side asset binding | 28 |
| [Isaac runtime](assets/training/model5200_official_aligned_20261023_importer_runtime.urdf) | Reproducing the model5200 Isaac import | 28 |

Target dexterous hands are **BrainCo Revo3 MT (`UTL1` left / `UTR1` right)**, which share identical physical geometry, inertials, and 21-DoF joint kinematics with the base Revo3 model in upstream `BrainCoTech/brainco-description@e85cf1f`. Per-point MT tactile sensor frames (534 points per hand: 71 palm, 265 fingerpad main, 83 fingerpad sub-points, 115 fingertip from the 2026-12-09 MT layout) are stored in [revo3_mt_tactile_points.json](assets/revo3_mt_tactile_points.json) and visualized in [assembly_mt_touch.urdf](assets/assembly_mt_touch.urdf), while `assembly.urdf` and the training URDFs omit visual tactile marker links to keep simulation fast.

The training source and runtime URDF are distinct files. Both preserve static rigid-body merging in `base_Link`, the wrist camera bracket/D405 in `wrist_roll_R_Link`, the right adapter flange, flattened `_Link` topology, and PACE hand `<limit effort>`, while updating the 7 right-arm joints with `DACH_TRON2A` limits and collision meshes, updating the 21 hand joints to upstream 2026-11-07 limits, and adopting the 144-hull `revo3_system/optimized/right_20261027` hand collision geometry (153 collisions total). All URDFs intentionally omit `<dynamics>` tags so Isaac Sim 5.x does not import legacy unitless `physxJoint:jointFriction`; per-joint friction and viscous damping (along with PD gains and armature) live in [tron2_arm_dynamics.json](assets/training/tron2_arm_dynamics.json) and [revo3_pace_sysid.json](assets/training/revo3_pace_sysid.json) for actuator configuration. The runtime URDF removes five empty fixed tip links for importer compatibility; their sensor frames remain documented in [runtime derivation](assets/training/runtime_derivation.json). The [training manifest](assets/training/manifest.json) records hashes, mesh closure, geometry counts, mount height, and simulation overrides.

## Preview and verification

Install dependencies and run:

```bash
python3 -m pip install -r requirements.txt
./viewers/view_assembly.sh --model full
./viewers/view_assembly.sh --model training
python3 -m unittest discover -s tests -v
```

The training viewer sets joint positions directly and calls MuJoCo mj_forward for forward kinematics; it does not step dynamics. The frame contract fixes the tabletop to physical-base gap at 0.45 m.

## Limits

The package records a model and preview configuration. It does not certify trajectory clearance, dynamics, task success, hardware operation, or hardware limits. Revo3 hand gains, torque limits, armature and friction are per-joint PACE identification values in [revo3_pace_sysid.json](assets/training/revo3_pace_sysid.json) (see [training model](docs/training_model.md#hand-dynamics-from-pace-identification)); the importer keeps a 6.28 rad/s velocity override. These are simulation-equivalent values, not SDK gains or hardware limits. The 1 kg world importer mass is separate from the 1.105000027 kg total mass of the 22 Revo3 hand bodies before startup DR.
