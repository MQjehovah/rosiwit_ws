# docs 目录

> 最后更新：2026-12-19。顶层分为 **6 类**：`architecture / runbooks / dev / learn / superpowers / archive`。
> 文档约定见 [`dev/docs-conventions.md`](dev/docs-conventions.md)。

## 核心摘要

- **当前方案总纲**：[`architecture/SCHEME_PERSISTENT_MAP.md`](architecture/SCHEME_PERSISTENT_MAP.md)。
- **运维手册**：[`runbooks/map_import_export.md`](runbooks/map_import_export.md)（地图导出/xzmap/导入/切图验证）、[`runbooks/ros1_deploy_runbook.md`](runbooks/ros1_deploy_runbook.md)。
- **技术主题汇总（活跃）**：
  - [`dev/mapping.md`](dev/mapping.md)：Fast-LIO2、ScanContext 回环、批量精化、长航时底部叠图修复与 v7 结果
  - [`dev/localization.md`](dev/localization.md)：定位链路、原地转丢定位、全局重定位、线程/帧耗时、优化评审
  - [`dev/navigation.md`](dev/navigation.md)：导航/规划/控制、窄通道、线程模型与加固记录
  - [`dev/ros1.md`](dev/ros1.md)：ROS1 接口兼容层结构与验证汇总
- **学习资料**：[`learn/slam/README.md`](learn/slam/README.md)（SLAM 00~12 章 + 附录）、[`learn/navigation/README.md`](learn/navigation/README.md)（导航 00~12 章 + 附录）。
- **设计/计划历史**：`superpowers/specs/`、`superpowers/plans/`。
- **历史与详细归档**：`archive/`（旧方案）、`archive/handover/`（交接快照）、`archive/details/`（合并前的详细调查记录）。

## 顶层目录

| 目录 | 内容 |
|---|---|
| `architecture/` | 当前有效方案总纲 |
| `runbooks/` | 可执行运维手册 + `deploy/` 脚本与 launch 模板 |
| `dev/` | 活跃主题汇总（mapping/localization/navigation/ros1）、文档约定、图表（`dev/artifacts/`） |
| `learn/` | SLAM 与导航学习文档系列（`slam/`、`navigation/`） |
| `superpowers/` | 设计规格 `specs/` 与实施计划 `plans/` |
| `archive/` | 旧方案、交接快照（`archive/handover/`）、详细调查原文（`archive/details/`） |

## 活跃文档

### 架构
- [`architecture/SCHEME_PERSISTENT_MAP.md`](architecture/SCHEME_PERSISTENT_MAP.md)：持久度底图方案总纲（三层地图、计票 w 账本、锚定状态机、ELite 对照、路线）。

### 运维手册
- [`runbooks/map_import_export.md`](runbooks/map_import_export.md)：xzmap 硬约定、关键帧整片点云、原点地面 z 锚、导入 `database.db`、切图与 fitness 验证；含 v7 xzmap 重建与 14004950 导入实测。
- [`runbooks/ros1_deploy_runbook.md`](runbooks/ros1_deploy_runbook.md)：rosiwit_slam_ros1 部署/回滚/版本/现场配置。
- `runbooks/deploy/`：导航后端切换脚本与 launch 模板。

### 开发主题汇总（`dev/`）
- [`dev/mapping.md`](dev/mapping.md)：建图/回环/导出总览。
- [`dev/localization.md`](dev/localization.md)：定位/重定位/线程与优化总览。
- [`dev/navigation.md`](dev/navigation.md)：导航与覆盖规划总览。
- [`dev/ros1.md`](dev/ros1.md)：ROS1 接口兼容层总览。
- [`dev/docs-conventions.md`](dev/docs-conventions.md)：文档写作约定。

### 学习
- [`learn/slam/README.md`](learn/slam/README.md)：SLAM 系统学习系列（00~12 章 + 附录）。
- [`learn/navigation/README.md`](learn/navigation/README.md)：导航系统学习系列（00~12 章 + 附录）。

## 历史归档

- [`archive/README.md`](archive/README.md)：已被取代的方案/实验（ephemeral voxel、anchor submap、LOCALIZATION_ANCHOR、overlay single map）。
- [`archive/handover/README.md`](archive/handover/README.md)：`HANDOVER_2026-11-21 ~ 11-27` 交接快照。
- `archive/details/`：合并前详细调查原文，按 `mapping / localization / navigation / ros1` 分组保留；每个主题的汇总文档中均有直达链接。

## 本次合并对照

- 原根目录地图 `map_import_runbook.md` + `robot_map_export.md` → `runbooks/map_import_export.md`
- 原根目录方案/手册/ROS1/交接文档 → `architecture/`、`runbooks/`、`archive/`、`archive/handover/`、`dev/ros1.md`
- 原 `dev/*.md` 详细记录 → 汇总为 `dev/mapping.md`、`dev/localization.md`、`dev/navigation.md`、`dev/ros1.md`；原文移入 `archive/details/`
- 原 `analysis/`、`artifacts/`、`deploy/` → 并入 `dev/`、`dev/artifacts/`、`runbooks/deploy/`
