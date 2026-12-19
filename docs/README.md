# docs 目录

> 最后更新：2026-12-19。顶层合并为 **6 个目录**：`architecture / runbooks / dev / learn / superpowers / archive`。
> 文档约定见 [`dev/docs-conventions.md`](dev/docs-conventions.md)。

## 核心摘要

- **当前持久地图/定位方案**：[`architecture/SCHEME_PERSISTENT_MAP.md`](architecture/SCHEME_PERSISTENT_MAP.md)。
- **运维入口**：[`runbooks/map_import_export.md`](runbooks/map_import_export.md)（地图导出/xzmap/导入/切图验证，已合并原两份地图手册）、[`runbooks/ros1_deploy_runbook.md`](runbooks/ros1_deploy_runbook.md)。
- **最新技术结论**：[`dev/slam-loop-closure.md`](dev/slam-loop-closure.md)（回环、批量精化、长航时底部叠图修复与 v7 结果）。
- **ROS1 专项**：`dev/ros1/`；**图表现场实验数据**：`dev/artifacts/`。
- **设计/计划历史**：`superpowers/specs/`、`superpowers/plans/`；**交接快照**在 `archive/handover/`；**被取代方案**在 `archive/`。
- **学习资料**：[`learn/slam/README.md`](learn/slam/README.md)。

## 目录结构

| 目录 | 内容 |
|---|---|
| `architecture/` | 当前有效方案总纲 |
| `runbooks/` | 可执行运维手册 + `deploy/` 脚本与 launch 模板 |
| `dev/` | 开发调查、专项实验、ROS1 专项（`dev/ros1/`）与文档图表（`dev/artifacts/`） |
| `learn/` | SLAM 学习文档系列 |
| `superpowers/` | 设计规格 `specs/` 与实施计划 `plans/` |
| `archive/` | 已被取代/过期的方案与历史交接快照（`archive/handover/`） |

## 架构与方案

| 文档 | 内容 |
|---|---|
| [`architecture/SCHEME_PERSISTENT_MAP.md`](architecture/SCHEME_PERSISTENT_MAP.md) | **持久度底图方案总纲**：三层地图、计票 w 账本、锚定状态机、ELite 对照、落地路线 |

## 运维手册（`runbooks/`）

| 文档 | 内容 |
|---|---|
| [`runbooks/map_import_export.md`](runbooks/map_import_export.md) | **地图导出/导入合一手册**：xzmap 硬约定、关键帧整片点云、原点地面 z 锚、导入 `database.db`、切图与 fitness 验证；含 2026-12-18 v7 xzmap 重建与 14004950 导入实测 |
| [`runbooks/ros1_deploy_runbook.md`](runbooks/ros1_deploy_runbook.md) | rosiwit_slam_ros1 部署/回滚/版本/现场配置（含假锁事故、设备版本差异） |
| `runbooks/deploy/` | 导航后端切换脚本与 launch 模板 |

## 开发调查（`dev/`）

| 文档 | 内容 |
|---|---|
| [`dev/slam-loop-closure.md`](dev/slam-loop-closure.md) | **回环与建图问题完整记录**：2D 匹配验证、批量精化、长航时底部叠图修复（2026-12-18/19）、安全网与结果 |
| [`dev/fast-livo2-ros2.md`](dev/fast-livo2-ros2.md) | FAST-LIVO2 ROS2 Humble 移植与验证 |
| [`dev/2026-12-01-localization-optimization-review.md`](dev/2026-12-01-localization-optimization-review.md) | 定位/建图子系统优化评审（原 `analysis/`） |
| [`dev/2026-12-14-map-140004361-20260908.md`](dev/2026-12-14-map-140004361-20260908.md) | `map_140004361_20260908.bag` fastlio2 重跑记录 |
| [`dev/2026-11-23-turn-in-place-tracking-loss.md`](dev/2026-11-23-turn-in-place-tracking-loss.md) | 原地转丢弃定位排查复盘 |
| [`dev/2026-10-28-hardening-wave.md`](dev/2026-10-28-hardening-wave.md) / [`dev/2026-10-29-audit-wave.md`](dev/2026-10-29-audit-wave.md) | 2026-10 加固与审计两轮记录 |
| [`dev/map-quality-investigation.md`](dev/map-quality-investigation.md) | 建图质量问题调查 |
| [`dev/narrow-door-075-investigation.md`](dev/narrow-door-075-investigation.md) | 0.80 m 窄通道通过性调查 |
| [`dev/relocalization-speedup.md`](dev/relocalization-speedup.md) | 重定位加速实验记录 |
| [`dev/GLOBAL_RELOC_2026-11-26.md`](dev/GLOBAL_RELOC_2026-11-26.md) | 全局重定位基础设施与 ScanContext 召回 |
| [`dev/LOCALIZATION_THREADS_2026-11-27.md`](dev/LOCALIZATION_THREADS_2026-11-27.md) | 线程模型修订与实时优先级实测（RT 已撤回） |
| [`dev/reflector_pair_plugin.md`](dev/reflector_pair_plugin.md) | 反光板对观测插件与配对模块 |
| [`dev/slam-ros1-architecture.md`](dev/slam-ros1-architecture.md) / [`dev/slam-ros1-slimming.md`](dev/slam-ros1-slimming.md) | ROS1 接口层架构与精简过程 |
| `dev/ros1/` | ROS1 专项：导航架构、线程模型、接口审计、代码评审、替换测试报告（入口 [`dev/ros1/README.md`](dev/ros1/README.md)） |
| `dev/artifacts/` | 文档引用的实验图表/数据产物 |
| [`dev/docs-conventions.md`](dev/docs-conventions.md) | 文档写作约定 |

## 学习与设计

- [`learn/slam/README.md`](learn/slam/README.md)：SLAM 系统学习系列（00~12 章 + 附录）。
- `superpowers/specs/`：设计规格（`YYYY-MM-DD-<topic>-design.md`）；`superpowers/plans/`：实施计划。保留当时设计/执行上下文，当前行为以源码、配置和 `dev/` 结论为准。

## 历史归档（`archive/`）

- 交接快照：[`archive/handover/README.md`](archive/handover/README.md)（`HANDOVER_2026-11-21 ~ 11-27`）
- 已被覆盖的方案：[`archive/README.md`](archive/README.md)
  - `ephemeral_voxel_map_plan.md`、`anchor_submap_design.md`、`LOCALIZATION_ANCHOR_2026-11-25.md`、`overlay_single_map_plan.md`

## 旧路径对照（本次合并）

- `map_import_runbook.md` + `robot_map_export.md` → `runbooks/map_import_export.md`
- `SCHEME_PERSISTENT_MAP.md` → `architecture/SCHEME_PERSISTENT_MAP.md`
- `ros1_deploy_runbook.md` → `runbooks/ros1_deploy_runbook.md`；其余 `ros1_*.md` → `dev/ros1/`
- `HANDOVER_*.md` → `archive/handover/`
- `GLOBAL_RELOC_*`、`LOCALIZATION_THREADS_*`、`reflector_pair_plugin.md` → `dev/`
- `anchor_submap_design.md`、`ephemeral_voxel_map_plan.md`、`LOCALIZATION_ANCHOR_2026-11-25.md`、`overlay_single_map_plan.md` → `archive/`
- `analysis/*` → `dev/`；`artifacts/` → `dev/artifacts/`；`deploy/` → `runbooks/deploy/`
