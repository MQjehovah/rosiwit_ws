# docs 目录索引

> 最后更新：2026-12-19。目录按“架构 / 运维手册 / ROS1 / 交接 / 开发调查 / 归档 / 学习 / 设计计划”分类。
> 文档约定见 [`dev/docs-conventions.md`](dev/docs-conventions.md)。

## 快速入口

- **当前持久地图/定位方案总纲**：[`architecture/SCHEME_PERSISTENT_MAP.md`](architecture/SCHEME_PERSISTENT_MAP.md)
- **地图导出/导入运维手册**：[`runbooks/map_import_export.md`](runbooks/map_import_export.md)
- **ROS1 部署/回滚手册**：[`runbooks/ros1_deploy_runbook.md`](runbooks/ros1_deploy_runbook.md)
- **回环/长航时建图调查与修复**：[`dev/slam-loop-closure.md`](dev/slam-loop-closure.md)
- **最近交接（历史快照）**：[`handover/HANDOVER_2026-11-27.md`](handover/HANDOVER_2026-11-27.md)

## 目录结构

| 目录 | 用途 |
|---|---|
| `architecture/` | 当前有效的系统方案总纲 |
| `runbooks/` | 可现场执行的部署、地图导出/导入手册 |
| `ros1/` | ROS1 接口层、线程模型、接口审计与替换测试记录 |
| `handover/` | 按日期保留的交接快照（时序历史） |
| `dev/` | 现场问题调查、专项实验、回环/定位/导航技术记录 |
| `analysis/` | 系统级优化评审报告 |
| `learn/slam/` | SLAM 学习文档系列 |
| `superpowers/` | 设计规格（specs）与实施计划（plans），按日期归档 |
| `archive/` | 已被新方案取代、仅作历史参考的设计/实验文档 |
| `deploy/` | 部署辅助脚本/launch 模板 |
| `artifacts/` | 文档引用的实验图表/数据产物 |

## 架构与方案

| 文档 | 内容 |
|---|---|
| [`architecture/SCHEME_PERSISTENT_MAP.md`](architecture/SCHEME_PERSISTENT_MAP.md) | **持久度底图方案总纲（当前唯一有效方案）**：三层地图、计票 w 账本、锚定状态机、ELite 对照、落地路线 |

## 运维手册

| 文档 | 内容 |
|---|---|
| [`runbooks/map_import_export.md`](runbooks/map_import_export.md) | **地图导出/导入合一手册**：xzmap 硬约定、关键帧整片点云、原点地面 z 锚、导入 `database.db`、切图与定位验证；含 2026-12-18 v7 xzmap 重建与 14004950 导入实测 |
| [`runbooks/ros1_deploy_runbook.md`](runbooks/ros1_deploy_runbook.md) | rosiwit_slam_ros1 部署/回滚/版本/现场配置；含假锁事故、设备版本差异、配置项改名迁移 |

## ROS1 专项

| 文档 | 内容 |
|---|---|
| [`ros1/README.md`](ros1/README.md) | ROS1 文档入口 |
| [`ros1/ros1_navigation_architecture.md`](ros1/ros1_navigation_architecture.md) | ROS1 导航架构（`rosiwit_navigation_ros1`） |
| [`ros1/ros1_thread_model.md`](ros1/ros1_thread_model.md) | `rosiwit_slam_ros1` 线程模型（2026-11-20 设计） |
| [`ros1/ros1_interface_audit.md`](ros1/ros1_interface_audit.md) | 与设备厂家 `xz_3d_slam` 接口兼容审计 |
| [`ros1/ros1_code_review.md`](ros1/ros1_code_review.md) | ROS1 接口层代码评审（2026-11-20） |
| [`ros1/ros1_replacement_test_report.md`](ros1/ros1_replacement_test_report.md) | 替换厂家 SLAM 测试报告（2026-11-19/20） |

## 交接记录

按日期归档于 [`handover/`](handover/README.md)，从早到晚：

- `HANDOVER_2026-11-21.md`：线程模型重构、arm64 编译链、剥洋葱
- `HANDOVER_2026-11-22.md`：锚判据 v1/会话地图仿真验证
- `HANDOVER_2026-11-25.md`：评分诚实化、工作图、初值 TF、子图桥接
- `HANDOVER_2026-11-25_device_sync.md`：设备与仓库版本/配置差异同步
- `HANDOVER_2026-11-27.md`：驾驶中丢定位根因修复、自更新侵蚀底图、帧耗时治理等

> 交接文档是历史快照，旧参数以当前配置和架构总纲为准。

## 开发调查与技术记录

| 文档 | 内容 |
|---|---|
| [`dev/slam-loop-closure.md`](dev/slam-loop-closure.md) | **回环与建图问题完整记录**：2D 匹配验证、批量精化、长航时底部叠图修复（2026-12-18/19）、安全网与结果 |
| [`dev/fast-livo2-ros2.md`](dev/fast-livo2-ros2.md) | FAST-LIVO2 ROS2 Humble 移植、验证与本地改动说明 |
| [`dev/map-quality-investigation.md`](dev/map-quality-investigation.md) | 建图质量问题调查（2026-11-02） |
| [`dev/2026-12-14-map-140004361-20260908.md`](dev/2026-12-14-map-140004361-20260908.md) | `map_140004361_20260908.bag` fastlio2 重跑记录 |
| [`dev/2026-11-23-turn-in-place-tracking-loss.md`](dev/2026-11-23-turn-in-place-tracking-loss.md) | 原地转丢弃定位排查复盘 |
| [`dev/narrow-door-075-investigation.md`](dev/narrow-door-075-investigation.md) | 0.80 m 窄通道通过性调查 |
| [`dev/relocalization-speedup.md`](dev/relocalization-speedup.md) | 重定位加速实验记录 |
| [`dev/nav-ros1-thread-model.md`](dev/nav-ros1-thread-model.md) | 导航节点 ROS1 线程模型 |
| [`dev/nav2-rpp-reference.md`](dev/nav2-rpp-reference.md) | nav2 参考实现摘录 |
| [`dev/controller-comparison-2026-11.md`](dev/controller-comparison-2026-11.md) | 控制器对比记录 |
| [`dev/2026-10-28-hardening-wave.md`](dev/2026-10-28-hardening-wave.md) | 2026-10-28 加固轮 |
| [`dev/2026-10-29-audit-wave.md`](dev/2026-10-29-audit-wave.md) | 2026-10-29 第二轮审计 |
| [`dev/GLOBAL_RELOC_2026-11-26.md`](dev/GLOBAL_RELOC_2026-11-26.md) | 全局重定位：基础设施、ScanContext 召回与现场配置 |
| [`dev/LOCALIZATION_THREADS_2026-11-27.md`](dev/LOCALIZATION_THREADS_2026-11-27.md) | 线程模型修订：地图更新线程、实时优先级（已撤回）与账本变化 |
| [`dev/reflector_pair_plugin.md`](dev/reflector_pair_plugin.md) | 反光板对观测插件与配对模块 |
| [`dev/slam-ros1-architecture.md`](dev/slam-ros1-architecture.md) | `rosiwit_slam_ros1` 架构与问题清单（现状基线） |
| [`dev/slam-ros1-slimming.md`](dev/slam-ros1-slimming.md) | ROS1 接口层“剥洋葱”过程记录 |
| [`dev/docs-conventions.md`](dev/docs-conventions.md) | 文档写作约定（Mermaid、参数表、数字可复现等） |
| [`analysis/2026-12-01-localization-optimization-review.md`](analysis/2026-12-01-localization-optimization-review.md) | 定位/建图子系统优化评审（2026-12-01） |

## 学习资料

- [`learn/slam/README.md`](learn/slam/README.md)：SLAM 系统学习文档系列（00~12 章 + 附录）

## 设计规格与实施计划

- `superpowers/specs/YYYY-MM-DD-<topic>-design.md`：设计规格
- `superpowers/plans/`: 对应的实施计划

这些文档保留当时的设计/执行上下文，当前行为以源码、配置和 `dev/` 中的调查结论为准。

## 历史归档

见 [`archive/README.md`](archive/README.md)。已被总纲覆盖或废弃的文档：

- `archive/ephemeral_voxel_map_plan.md`（滚动子图+锚定 v2，已并入总纲 §2/§4）
- `archive/anchor_submap_design.md`（车底贴地/桥接/zip-up，已并入总纲；雕刻图章节已废弃）
- `archive/LOCALIZATION_ANCHOR_2026-11-25.md`（可观测性实验报告，已并入总纲 §7）
- `archive/overlay_single_map_plan.md`（overlay 单一栅格方案，未实施）

## 旧路径对照

原 `docs/` 根目录下的地图导入/导出、ROS1 手册、交接记录与旧方案已按上表移动到子目录；
`map_import_runbook.md` 与 `robot_map_export.md` 合并为 `runbooks/map_import_export.md`。
历史文档中的旧路径已同步更新；旧文件名仅作为历史提交记录保留在 git 历史中。
