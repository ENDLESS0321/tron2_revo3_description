# Model5200 训练机器人模型

[English](training_model.md) | [简体中文](training_model.zh-CN.md)

仓库现包含使用原 model_5200 框架从零训练所需的源 URDF 与 Isaac 运行时 URDF。新的 6e/8e URDF 资产与历史 model_5200.pt 检查点不兼容；该检查点绑定较早的 2776/f898 资产。两个新文件及其完整相对 mesh/texture 闭包均由[assets/training/manifest.json](../assets/training/manifest.json)进行哈希校验。

## 目录

- [URDF 选择](#urdf-选择)
- [安装与仿真参数](#安装与仿真参数)
- [PACE 辨识的手部动力学参数](#pace-辨识的手部动力学参数)
- [验证](#验证)

## URDF 选择

| 文件 | 用途 | SHA-256 |
| --- | --- | --- |
| assets/training/model5200_official_aligned_20261023_icp.source.urdf | 重定向/源侧绑定 | 0fc29e6a155f1f070cf5d02a36384f554d559411cc6116b21d433bb97dbaec3e |
| assets/training/model5200_official_aligned_20261023_importer_runtime.urdf | Isaac 运行时导入与预览 | 003ca04c2aadc121f675e91edc6b7e568ba8ed2d00b6221e2ca112c27cc34b41 |

源模型包含 37 个 link 和 28 个可动关节。运行时模型包含 32 个 body（含 world）和 28 个可动关节；它移除了五个空的固定指尖 link，并在[runtime_derivation.json](../assets/training/runtime_derivation.json)中保留虚拟传感器坐标系。目标灵巧手硬件为 BrainCo Revo3 MT（右手 `UTR1` / 左手 `UTL1`），其物理几何、惯量与 21 关节运动学与上游基础版一致；MT 压阻触觉点位存放在 [revo3_mt_tactile_points.json](../assets/revo3_mt_tactile_points.json) 中，不在训练 URDF 里额外挂载视觉触点 link。`base_Link` 的静态刚体合并、`wrist_roll_R_Link` 中的腕部相机支架与 D405 可视/质量、右侧法兰转接件、大写 `_Link` 命名以及扁平化手部子 link 结构均保持不变。两者均包含 153 个碰撞元素：手部采用上游 `revo3_system/optimized/right_20261027` 的 144 个预分解凸包（掌部 42 个、手指 102 个，对应 90 份紧凑 OBJ），手臂/基座/转接件共 9 个（上游 `DACH_TRON2A` 基座与右臂碰撞 STL 及 `right_adapter_single_convex.obj`）。右手 21 个关节限位已同步至上游 `right_joint_limits_20261107.json`（其中 `right_thumb_CMR_joint` 为 `0° ~ 106°`）。

## 安装与仿真参数

统一世界坐标系中，桌面顶面为 0.507 m，物理基座原点为 0.957 m，URDF root 为 -0.24335 m。物理基座到桌面的高度差精确为 0.45 m。完整模型及其 mesh 闭包保持原样。

手部导入器保留 6.28 rad/s 速度覆盖。手部逐关节增益、力矩限幅、附加惯量和摩擦改用下文的 PACE 辨识结果；原先统一的 0.35 Nm 力矩与 3/0.1 PD 增益仅作为已被替代的值保留在 manifest 中。1 kg 世界导入器质量与 1.105000027 kg Revo3 手部 22 个 body 在启动 DR 前的总质量分开记录。这些参数不构成硬件限值。

## PACE 辨识的手部动力学参数

[assets/training/revo3_pace_sysid.json](../assets/training/revo3_pace_sysid.json) 记录右手 21 个关节的仿真等效动力学参数，摘自 2026-11-01 的 PACE 辨识报告：

| 字段 | 单位 | 含义 |
| --- | --- | --- |
| kp, kd | N·m/rad, N·m·s/rad | 仿真控制器的力矩域 PD 增益，不是 SDK 增益；采集时 SDK 为 Kp 3.0 / Kd 0.1 |
| armature | kg·m² | 附加关节空间惯量 |
| friction | N·m | 干摩擦力矩 |
| viscous_damping | N·m·s/rad | 被动黏性损失，与 kd 分开 |
| effort_limit | N·m | 拟合得到的力矩限幅，不是硬件额定值 |

拟合假设：共享指令延迟 15 ms、PD 更新 5 ms、物理步长 2.5 ms、连杆质量取资产值、固定手掌、开启自碰撞。复用这些参数时应保持 5 ms PD 周期；报告显示预测结果对该周期敏感。

这些值是一套参数：以 fit_03 为基线，其中报告第 17 节重新拟合的 7 个字段（新候选 balanced_20261101_01）替换了 fit_03 的原值。报告表格为四舍五入后的显示值；完整精度的 best_parameters.json 不在本仓库中，sidecar 记录了其 SHA-256。速度限制、电流到力矩常数、其他 SDK 增益设置及接触参数均未辨识。

### 加载参数

```python
from revo3_pace_profile import load_profile
joints = load_profile()   # fit_03，其中第 17 节的 7 个字段已替换
```

`load_profile()` 返回全部 21 个手部关节的 `{关节名: {kp, kd, armature, friction, viscous_damping, effort_limit}}`，不再有参数集选项。

### 相对 fit_03 的改动

只有下面 7 个数与 fit_03 不同；其余 18 个关节，以及所有摩擦、黏性阻尼和力矩限幅都是 fit_03 的值。被替换的原值保留在 sidecar 的 `parameters.replaced_from_fit_03` 中。

| 关节 | 字段 | fit_03（已替换） | 当前值 |
| --- | --- | ---: | ---: |
| 拇指 CMP | armature (kg·m²) | 0.00532 | 0.004364 |
| 拇指 CMP | kp (N·m/rad) | 7.151 | 23.543235 |
| 拇指 CMP | kd (N·m·s/rad) | 0.339 | 0.698884 |
| 拇指 CMR | kp (N·m/rad) | 0.785 | 1.10393 |
| 拇指 CMR | kd (N·m·s/rad) | 0.033 | 0.042304 |
| 无名指 PIP | kp (N·m/rad) | 2.29 | 4.652494 |
| 无名指 PIP | kd (N·m·s/rad) | 0.134 | 0.120927 |

fit_03 使这三个关节的阶跃响应比初始模型更差。第 17 节的重新拟合修正了这一点，代价是拇指周期跟踪变差：

| 按原记录指令回放（RMSE，°） | fit_03 | 当前 |
| --- | ---: | ---: |
| 全 21 关节阶跃阶段 | 1.228 | 1.034 |
| 五指 4 Hz 阶段 | 1.164 | 1.352 |
| 拇指 4 Hz | 1.605 | 2.303 |
| 无名指 4 Hz | 1.241 | 1.086 |

第 17 节的重新拟合复用了旧阶跃数据，尚未在新采集数据上验证。

### 写入 URDF 的值

两个训练 URDF 的 21 个手部关节写入了 `<limit effort>`（effort_limit）和对齐上游 `right_joint_limits_20261107.json` 的 `<limit lower/upper>`。所有 URDF 均有意移除 `<dynamics>` 标签，以避免 Isaac Sim 5.x 导入器将 `<dynamics friction>` 写入旧版无量纲 `physxJoint:jointFriction`（新参数为 0 时 PhysX 会回退至旧模型）；`kp`、`kd`、`armature`、`friction`、`viscous_damping` 和指令延迟均仅存于 sidecar，通过 Isaac Lab 执行器配置注入。`velocity="0"`、origin、惯性参数和可视 mesh 均未改动；manifest 保留了每个文件原 model5200 版本的 SHA-256。

## 机械臂动力学与实机 PD 增益

[assets/training/tron2_arm_dynamics.json](../assets/training/tron2_arm_dynamics.json) 记录 TRON2 右臂 7 个关节的仿真动力学与控制器 PD 增益：

- `kp`、`kd`：与真机 `DACH_TRON2A` `config.yaml` 对齐（`kp`：`[420, 420, 400, 400, 300, 200, 150]`，`kd`：`[12, 12, 15, 15, 10, 10, 10]`）。
- `armature`、`viscous_damping`、`friction`：取自上游 `limxdynamics/tron2-robot-description`（`6c01fc07`）的 `tron2a/DACH_TRON2A/xml/robot.xml`。
- 两个训练 URDF 的右臂 7 个关节仅保留 `<limit effort velocity>`、有意省略 `<dynamics>`，以避免 Isaac Sim 5.x 导入旧版无量纲 `physxJoint:jointFriction`；`kp`、`kd`、`armature`、`friction`、`viscous_damping` 全部存放在 sidecar 中，通过执行器配置注入，可通过以下命令查看或导出：

```bash
python3 scripts/tron2_arm_profile.py              # 右臂 7 关节参数表
python3 scripts/tron2_arm_profile.py --isaaclab   # Isaac Lab 执行器字段字典
```

命令行查看：

```bash
python3 scripts/revo3_pace_profile.py              # 21 个手部关节参数表
python3 scripts/revo3_pace_profile.py --isaaclab   # DelayedPDActuatorCfg 字段字典
```

在 Isaac Lab 中，kp/kd/effort_limit/armature/friction/viscous_damping 分别对应 `DelayedPDActuatorCfg` 的 `stiffness`/`damping`/`effort_limit`/`armature`/`friction`/`viscous_friction` 字段。`sim.dt = 0.005` 时，15 ms 延迟即 `min_delay = max_delay = 3` 步。拟合中的 2.5 ms 物理子步在 PhysX 中没有直接对应项。

## 验证

在仓库根目录运行：

```bash
python3 -m unittest discover -s tests -v
./viewers/view_assembly.sh --model training --check
```

训练查看器直接设置关节位置并调用 MuJoCo mj_forward 计算正向运动学，不执行动力学步进。这些检查验证打包字节、相对 URI 闭包、拓扑和运动学预览，不验证训练回放、策略性能、动力学或硬件表现。
