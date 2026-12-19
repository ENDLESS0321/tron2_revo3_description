# Mesh 清单

本目录仅包含当前机器人资产需要的网格文件。URDF/MJCF 路径相对于 `assets/`；逐文件哈希记录在[`../manifest.json`](../manifest.json)。

## Mesh 分类

| 目录 | 用途 |
| --- | --- |
| `tron2/` | TRON2 视觉网格和选定碰撞网格 |
| `hands/` | 官方左右 Revo3 手部视觉与碰撞几何 |
| `adapter_v2/` | 当前双侧转接件几何 |
| `wrist_camera_brackets/` | 已对齐的相机支架几何 |
| `cameras/` | D405/D455 视觉网格 |

## 碰撞与来源说明

完整 URDF 引用 716 个唯一 mesh URI；降阶右臂 URDF 引用 198 个。碰撞几何遵循官方手部模型，每个 link 可能包含多个网格；`rl_convex` 文件名属于历史命名，并不表示所有碰撞体都是凸形。两个官方 DAE 视觉网格转换为派生 MuJoCo STL 文件，以便场景编译。

双侧手掌与拇指碰撞体（2026-12-19）：旧碰撞集中，`{left,right}_palm_backtrim_v2.obj`、`{left,right}_palm_rubber_link.STL`、`{left,right}_palm_touch_link.STL` 是薄而凹的网格，各自只被包成一个凸包，体积是网格本身的 6.7–32 倍。拇指 CMR/MCP 在初始姿态就陷进手掌 6–19 mm，在 Isaac Sim 和 MuJoCo 里都动不了。现在双侧 `{left,right}_hand_base_link` 和全部 5 个 `{left,right}_thumb_*` 连杆均改用 `hands/collision/{left,right}/` 下的凸块（右侧由已验证的左侧按 Y 轴精确镜像并翻转面绕序生成，对称 Hausdorff 误差 0.0000 mm）：
- `coacd_20261219/`：上述三块网格的 CoACD 凸分解，偏差不超过 1.09 mm。
- `backtrim_erode1mm_*_20261219/`：backtrim 凸块向内收 1 mm，给拇指的运动路径留出间隙。
- `hull60_20261219/`：凸包削到不超过 60 个顶点，避免 PhysX 因超过 64 顶点上限而外扩凸包（向内误差不超过 0.72 mm）。

旧网格仍保留在磁盘上。左手生成脚本在 dex-rl 仓库的 `scripts/left/` 下，右手网格由左手精确镜像得到。源文件到派生文件的映射和源哈希记录在 `assets/manifest.json` 与 `assets/official_revo3_migration.json`。

官方源版本与尚未解决的许可状态见[`../../THIRD_PARTY_NOTICES.md`](../../THIRD_PARTY_NOTICES.md)。这些资产不证明机械性能或硬件安全。
