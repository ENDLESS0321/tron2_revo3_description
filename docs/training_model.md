# Model5200 training robot

[English](training_model.md) | [简体中文](training_model.zh-CN.md)

The repository packages source and Isaac runtime robot URDFs for a fresh run using the original model_5200 training framework. The new 6e/8e URDF asset set is incompatible with the historical model_5200.pt checkpoint, which was bound to the earlier 2776/f898 assets. Both new files and the complete relative mesh/texture closure are hash-verified in [assets/training/manifest.json](../assets/training/manifest.json).

## Contents

- [Select the URDF](#select-the-urdf)
- [Mount and simulation values](#mount-and-simulation-values)
- [Hand dynamics from PACE identification](#hand-dynamics-from-pace-identification)
- [Verify](#verify)

## Select the URDF

| File | Purpose | SHA-256 |
| --- | --- | --- |
| assets/training/model5200_official_aligned_20261023_icp.source.urdf | Retargeting/source binding | 0fc29e6a155f1f070cf5d02a36384f554d559411cc6116b21d433bb97dbaec3e |
| assets/training/model5200_official_aligned_20261023_importer_runtime.urdf | Isaac runtime import and preview | 003ca04c2aadc121f675e91edc6b7e568ba8ed2d00b6221e2ca112c27cc34b41 |

The source has 37 links and 28 moving joints. The runtime has 32 bodies including world and 28 moving joints; it removes five empty fixed tip links while preserving their virtual sensor frames in [runtime_derivation.json](../assets/training/runtime_derivation.json). Target hand hardware is BrainCo Revo3 MT (`UTR1` right / `UTL1` left), which shares identical physical geometry, inertials, and 21-DoF joint kinematics with the upstream base Revo3 model; MT tactile point coordinates live in [revo3_mt_tactile_points.json](../assets/revo3_mt_tactile_points.json) rather than adding visual marker links to the training URDFs. Static rigid-body merging in `base_Link`, the wrist camera bracket/D405 visuals and inertia in `wrist_roll_R_Link`, the right adapter flange, uppercase `_Link` naming, and flattened fixed hand sub-links are all preserved. Both URDFs contain 153 collisions: 42 palm convex hulls and 102 finger convex hulls from upstream `revo3_system/optimized/right_20261027` (90 unique compact OBJs), plus 9 arm/base/adapter collisions (upstream `DACH_TRON2A` arm/base STLs and `right_adapter_single_convex.obj`). All 21 right-hand joint position limits are aligned with upstream `right_joint_limits_20261107.json` (including `right_thumb_CMR_joint` at `0..106 deg`).

## Mount and simulation values

The tabletop top is 0.507 m, the physical base origin is 0.957 m, and the URDF root is -0.24335 m in the authored world frame. The physical-base to tabletop gap is exactly 0.45 m. The complete model and its mesh closure are unchanged.

The hand importer keeps the 6.28 rad/s velocity override. Per-joint hand gains, torque limits, armature and friction now come from the PACE identification below; the earlier uniform 0.35 Nm effort and PD gains 3/0.1 are kept in the manifest only as superseded values. The 1 kg world importer mass is separate from the 1.105000027 kg total mass of the 22 Revo3 hand bodies before startup DR. These values do not establish hardware limits.

## Hand dynamics from PACE identification

[assets/training/revo3_pace_sysid.json](../assets/training/revo3_pace_sysid.json) holds simulation-equivalent dynamics for the 21 right-hand joints, transcribed from the PACE identification report dated 2026-11-01:

| Field | Unit | Meaning |
| --- | --- | --- |
| kp, kd | N·m/rad, N·m·s/rad | Torque-domain PD gains of the simulated controller. These are not SDK gains: the capture ran with SDK Kp 3.0 / Kd 0.1. |
| armature | kg·m² | Added joint-space inertia |
| friction | N·m | Dry friction torque |
| viscous_damping | N·m·s/rad | Passive viscous loss, separate from kd |
| effort_limit | N·m | Fitted torque clip, not a hardware rating |

The fit assumed a 15 ms shared command delay, a 5 ms PD update, a 2.5 ms physics step, asset link masses, a fixed palm and self-collision on. Keep the 5 ms PD period when reusing the values; the report shows the predictions are sensitive to it.

The values are one parameter set: the fit_03 baseline, with the 7 fields that report section 17 refit (candidate balanced_20261101_01) replacing their fit_03 values. The report tables round for display; the full-precision best_parameters.json files are not in this repository and are identified by SHA-256 in the sidecar. Velocity limits, the current-to-torque constant, other SDK gain settings and contact parameters were not identified.

### Load the parameters

```python
from revo3_pace_profile import load_profile
joints = load_profile()   # fit_03 with the 7 section-17 fields replaced
```

`load_profile()` returns `{joint_name: {kp, kd, armature, friction, viscous_damping, effort_limit}}` for all 21 hand joints. There is no profile argument.

### What changed relative to fit_03

Only these 7 values differ from fit_03; the other 18 joints and every friction, damping and torque-limit value are fit_03 values. The sidecar keeps the replaced values under `parameters.replaced_from_fit_03`.

| Joint | Field | fit_03 (replaced) | Current value |
| --- | --- | ---: | ---: |
| thumb CMP | armature (kg·m²) | 0.00532 | 0.004364 |
| thumb CMP | kp (N·m/rad) | 7.151 | 23.543235 |
| thumb CMP | kd (N·m·s/rad) | 0.339 | 0.698884 |
| thumb CMR | kp (N·m/rad) | 0.785 | 1.10393 |
| thumb CMR | kd (N·m·s/rad) | 0.033 | 0.042304 |
| ring PIP | kp (N·m/rad) | 2.29 | 4.652494 |
| ring PIP | kd (N·m·s/rad) | 0.134 | 0.120927 |

fit_03 made the step response of these three joints worse than the initial model. The section 17 refit fixes that at the cost of thumb periodic tracking:

| Replay of the recorded commands (RMSE, °) | fit_03 | Current |
| --- | ---: | ---: |
| All 21 joints, step stages | 1.228 | 1.034 |
| Five fingers, 4 Hz stages | 1.164 | 1.352 |
| Thumb, 4 Hz | 1.605 | 2.303 |
| Ring finger, 4 Hz | 1.241 | 1.086 |

The section 17 refit reused the old step data and has not been validated on new captures.

### Values written into the URDFs

Both training URDFs carry `<limit effort>` (`effort_limit`) and `<limit lower/upper>` aligned with upstream `right_joint_limits_20261107.json` on the 21 hand joints. `<dynamics>` tags are intentionally omitted from all URDFs because Isaac Sim 5.x URDF import maps `<dynamics friction>` to legacy unitless `physxJoint:jointFriction` (which PhysX falls back to whenever axis friction params are zero); `kp`, `kd`, `armature`, `friction`, `viscous_damping` and the command delay come exclusively from the sidecar via Isaac Lab actuator configuration. `velocity="0"`, origins, inertials and visual meshes are unchanged; the manifest keeps the original model5200 SHA-256 of each file.

## Arm dynamics and robot PD gains

[assets/training/tron2_arm_dynamics.json](../assets/training/tron2_arm_dynamics.json) holds per-joint simulation dynamics and controller gains for the 7 right-arm joints:

- `kp`, `kd`: aligned with the physical robot `DACH_TRON2A` `config.yaml` (`kp`: `[420, 420, 400, 400, 300, 200, 150]`, `kd`: `[12, 12, 15, 15, 10, 10, 10]`).
- `armature`, `viscous_damping`, `friction`: taken from upstream `limxdynamics/tron2-robot-description` (`6c01fc07`) `tron2a/DACH_TRON2A/xml/robot.xml`.
- Both training URDFs omit `<dynamics>` on the 7 right-arm joints (leaving `<limit effort velocity>` intact) so Isaac Sim 5.x does not import legacy unitless `physxJoint:jointFriction`; `kp`, `kd`, `armature`, `friction`, and `viscous_damping` all live in the sidecar and can be exported via:

```bash
python3 scripts/tron2_arm_profile.py              # table of the 7 right-arm joints
python3 scripts/tron2_arm_profile.py --isaaclab   # Isaac Lab actuator field dicts
```

From the command line:

```bash
python3 scripts/revo3_pace_profile.py              # table of the 21 hand joints
python3 scripts/revo3_pace_profile.py --isaaclab   # DelayedPDActuatorCfg field dicts
```

In Isaac Lab, map kp/kd/effort_limit/armature/friction/viscous_damping to the `stiffness`/`damping`/`effort_limit`/`armature`/`friction`/`viscous_friction` fields of `DelayedPDActuatorCfg`. With `sim.dt = 0.005` the 15 ms delay is `min_delay = max_delay = 3` steps. The fit's 2.5 ms physics substep has no direct PhysX equivalent.

## Verify

From the repository root, run:

```bash
python3 -m unittest discover -s tests -v
./viewers/view_assembly.sh --model training --check
```

The training viewer sets joint positions directly and calls MuJoCo mj_forward for forward kinematics; it does not step dynamics. These checks verify packaged bytes, relative URI closure, topology, and kinematic preview. They do not verify training replay, policy performance, dynamics, or hardware behavior.
