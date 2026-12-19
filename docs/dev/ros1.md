# ROS1 接口兼容层汇总

> 汇总自原 `docs/archive/details/ros1/` 下的 ROS1 专项文档及 `slam-ros1-architecture.md`、
> `slam-ros1-slimming.md`；部署/回滚操作见
> [`../runbooks/ros1_deploy_runbook.md`](../runbooks/ros1_deploy_runbook.md)。
> 最后更新：2026-12-19。

## 1. 结构与职责

- 代码位置：`ros1_ws/src/rosiwit_slam_ros1`（ROS1 薄接口层）+ `src/rosiwit_slam`（算法核心）。
- 一个进程、一个算法核心实例、一个对外接口：
  - `SlamEngine`：核心持有者/输入泵/配置桥接/模式重建；
  - `SlamRos1Interface`：复刻旧 `xz_3d_slam` 的话题/服务/TF 形状，只做状态粘合与定时发布；
  - 算法全部在核心 `rosiwit_slam`，接口层不做算法。
- 接口层按职责拆分为 `engine/`、`interface/`、`config/`、`io/`、`monitor/`、`node/`
  等单一职责文件；线程/接口/服务清单见归档。

## 2. 关键验证与结论

- **接口替换验证（2026-11-19/20）**：可替换厂家 `xz_3d_slam`，地图与定位 fitness 通过；
  驾驶/转弯期间的稳定性问题见归档测试报告与现场复盘。
- **接口审计**：对比设备在运行厂家节点与本仓库接口，接口消息、服务、参数兼容性记录在归档。
- **代码评审（2026-11-20）**：P0/P1/P2 清单及修复记录见归档。
- **线程模型（2026-11-20）**：主线程、srv spinner、IO/发布线程与锁序设计见归档；
  后续统一到核心 `rosiwit_slam` 的线程模型。
- **内聚重构（2026-10-27/28）**：按“一个文件只做一件事”重组接口层与引擎，
  避免跨文件隐式共享状态。

> 这些文档记录 ROS1 主线在 2026-11 的状态；ROS2 迁移与最新行为以 `ros2_ws/`、配置、
> `dev/` 主题汇总和 `runbooks/` 为准。

## 3. 详细记录（归档）

- [`../archive/details/ros1/README.md`](../archive/details/ros1/README.md)：原 ROS1 文档入口
- [`../archive/details/ros1/ros1_thread_model.md`](../archive/details/ros1/ros1_thread_model.md)
- [`../archive/details/ros1/ros1_interface_audit.md`](../archive/details/ros1/ros1_interface_audit.md)
- [`../archive/details/ros1/ros1_code_review.md`](../archive/details/ros1/ros1_code_review.md)
- [`../archive/details/ros1/ros1_replacement_test_report.md`](../archive/details/ros1/ros1_replacement_test_report.md)
- [`../archive/details/ros1/ros1_navigation_architecture.md`](../archive/details/ros1/ros1_navigation_architecture.md)
- [`../archive/details/ros1/slam-ros1-architecture.md`](../archive/details/ros1/slam-ros1-architecture.md)
- [`../archive/details/ros1/slam-ros1-slimming.md`](../archive/details/ros1/slam-ros1-slimming.md)
