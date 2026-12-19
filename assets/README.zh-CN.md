# 机器人资产

[English](README.md) | [简体中文](README.zh-CN.md)

双臂物理总成使用 `assembly.urdf` 与 `scene.xml`（对应 BrainCo Revo3 MT 左手 `UTL1` / 右手 `UTR1` 本体几何，不含触点标记 link）。需要可视化 534×2 MT 压阻触觉点位时使用 `assembly_mt_touch.urdf`，程序查询逐点触觉局部坐标时使用 `revo3_mt_tactile_points.json`（源自上游 `BrainCoTech/brainco-description@e85cf1f` 的 2026-12-09 版 MT 点位）。model5200 训练溯源使用 `training/` 中的两个 URDF：

- model5200_official_aligned_20261023_icp.source.urdf 用作重定向与资产绑定的源模型。
- model5200_official_aligned_20261023_importer_runtime.urdf 是 Isaac 导入器的输入。

两个训练 URDF 保留了静态刚体合并、腕部相机支架/D405、法兰转接件和 PACE 手部 `<limit effort>`，同时加入了上游 TRON2 右臂限位与 `DACH_TRON2A` 碰撞网格、上游 2026-11-07 版 Revo3 右手关节限位，以及 144 凸包的 `revo3_system/optimized/right_20261027` 手部碰撞模型。所有 URDF 均移除 `<dynamics>` 标签，避免 Isaac Sim 5.x 导入旧版无量纲 `physxJoint:jointFriction`；关节摩擦与黏性阻尼由 sidecar JSON 通过执行器配置注入。training/manifest.json 同时记录当前 SHA-256 和 model5200 原始 SHA-256。相对 mesh 引用在 training/meshes/ 下解析；training/manifest.json 校验全部文件。运行时模型包含 28 个可动关节和 153 个碰撞元素。

在仓库根目录运行以下命令，可验证哈希与闭包：

```bash
python3 -m unittest discover -s tests -v
```

导入器覆盖参数记录在训练 manifest 中；PACE 辨识的 Revo3 手部逐关节动力学参数记录在 training/revo3_pace_sysid.json 中；与真机 config.yaml 对齐的 TRON2 右臂 PD 增益及上游 armature/摩擦/阻尼记录在 training/tron2_arm_dynamics.json 中。这些参数都不是硬件限值。
