# TRON2 + Revo3 总成模型

本仓库保留未修改的完整可视化总成，并为使用原 model_5200 训练框架的新一轮从零训练提供机器人资产。新的 6e/8e URDF 资产与历史 model_5200.pt 检查点不兼容；该检查点绑定较早的 2776/f898 资产。

[English](README.md) | [简体中文](README.zh-CN.md)

## 目录

- [模型选择](#模型选择)
- [预览与验证](#预览与验证)
- [限制](#限制)

## 模型选择

| 模型 | 用途 | 可动关节 |
| --- | --- | ---: |
| [完整总成](assets/assembly.urdf) | 双臂可视化与完整机器人描述（Revo3 MT `UTL1`/`UTR1` 物理几何，不含触点标记 link） | 58 |
| [完整总成（含 MT 触觉点位）](assets/assembly_mt_touch.urdf) | 带 BrainCo Revo3 MT（`UTL1`/`UTR1`）双侧 534×2 压阻触觉标记的双臂可视化模型 | 58 |
| [训练源模型](assets/training/model5200_official_aligned_20261023_icp.source.urdf) | 重定向及源侧资产绑定 | 28 |
| [Isaac 运行时模型](assets/training/model5200_official_aligned_20261023_importer_runtime.urdf) | 复现 model5200 的 Isaac 导入 | 28 |

目标灵巧手型号为 **BrainCo Revo3 MT（左手 `UTL1` / 右手 `UTR1`）**，其本体几何、惯量及 21 自由度关节运动学与上游 `BrainCoTech/brainco-description@e85cf1f` 基础版完全一致。2026-12-09 版 MT 全手压阻触觉点位（每只手 534 点：71 掌部主点、265 指腹主点、83 指腹子点、115 指尖点）已导出至 [revo3_mt_tactile_points.json](assets/revo3_mt_tactile_points.json) 并在 [assembly_mt_touch.urdf](assets/assembly_mt_touch.urdf) 中挂载；`assembly.urdf` 与训练 URDF 保持不含多余视觉触点 link，以兼顾仿真导入与运行效率。

训练源 URDF 和运行时 URDF 是两个不同文件。两者保留 `base_Link` 静态刚体合并、`wrist_roll_R_Link` 腕部相机支架/D405、右侧法兰转接件、扁平化 `_Link` 拓扑以及 21 个手部关节的 PACE `<limit effort>`；同时为右臂 7 关节更新 `DACH_TRON2A` 限位与碰撞网格，将手部 21 关节限位更新至上游 2026-11-07 版本，并切换为上游 `revo3_system/optimized/right_20261027` 的 144 凸包碰撞几何（整机共 153 个碰撞体）。所有 URDF 均有意移除 `<dynamics>` 标签，避免 Isaac Sim 5.x 导入旧版无量纲 `physxJoint:jointFriction`；机械臂与手部的摩擦、黏性阻尼以及 PD 增益、`armature` 统一记录在 [tron2_arm_dynamics.json](assets/training/tron2_arm_dynamics.json) 和 [revo3_pace_sysid.json](assets/training/revo3_pace_sysid.json) 中，由执行器配置注入。运行时模型为兼容导入器移除了五个空的固定指尖 link；对应传感器坐标系记录在[运行时派生信息](assets/training/runtime_derivation.json)中。[训练 manifest](assets/training/manifest.json)记录哈希、mesh 闭包、几何数量、安装高度和仿真覆盖参数。

## 预览与验证

安装依赖后运行以下命令：

```bash
python3 -m pip install -r requirements.txt
./viewers/view_assembly.sh --model full
./viewers/view_assembly.sh --model training
python3 -m unittest discover -s tests -v
```

训练查看器直接设置关节位置并调用 MuJoCo mj_forward 计算正向运动学，不执行动力学步进。坐标系约定规定桌面到物理基座的高度差固定为 0.45 m。

## 限制

此仓库记录模型与预览配置，不代表轨迹净空、动力学、任务成功、硬件运行或硬件限位认证。Revo3 手部的增益、力矩限幅、附加惯量和摩擦采用 [revo3_pace_sysid.json](assets/training/revo3_pace_sysid.json) 中的逐关节 PACE 辨识值（见[训练模型说明](docs/training_model.zh-CN.md#pace-辨识的手部动力学参数)）；导入器保留 6.28 rad/s 速度覆盖。这些是仿真等效值，不是 SDK 增益，也不是硬件限值。1 kg 世界导入器质量与 1.105000027 kg Revo3 手部 22 个 body 在启动 DR 前的总质量分开记录。
