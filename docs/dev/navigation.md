# 导航与覆盖规划汇总

> 汇总自 `nav-ros1-thread-model.md`、`nav2-rpp-reference.md`、`controller-comparison-2026-11.md`、
> `narrow-door-075-investigation.md`、`2026-10-28-hardening-wave.md`、`2026-10-29-audit-wave.md`
> 及 `ros1_navigation_architecture.md`；最后更新：2026-12-19。
> 系统原理与工程方法见 [`../learn/navigation/README.md`](../learn/navigation/README.md)。

## 1. 模块与默认架构

- 包：`ros1_ws/src/rosiwit_navigation_ros1`（ROS1 导航）与
  `src/rosiwit_navigation` / `src/rosiwit_coverage_planner` 等核心模块。
- 主要规划/控制组件：planner（astar/hybrid）、controller=rpp、path_controller=rpp；
  覆盖规划与动态覆盖由 coverage planner 负责。
- 导航线程模型：代价地图构建/发布移出 ROS spinner，采用后台 worker 与队列；
  详细线程/锁/实时性验证见归档。
- 参考实现：`nav2-rpp-reference.md` 摘录 nav2 RPP 速度命令、曲率约束、终点接近、原地转等逻辑，
  仅作实现对照。

## 2. 关键验证结果

### 2.1 窄通道通过性（2026-11-01/02）

- 最终结果：0.80 m 窄通道 **3/3 干净通过**（`world/doorway.world` + 可复现地图生成脚本）。
- Footprint：真实碰撞体 0.87 × 0.70 m（x 偏移 0.119 m）；门洞安全判定余量约 3.9~4.8 cm。
- 关键结论：最后难点在**定位精度**而非控制——轮式编码器积分横向漂移让安全层误判门框；
  修正定位后 3 次均 PASS。详细数据见归档。

### 2.2 控制器对比与导航加固

- 控制器对比（2026-11-01）为第一轮结果，仍有 doorway 未通过等项，需在目标场景复测；
  具体对比表见归档。
- 2026-10-28 / 10-29 两轮加固与审计覆盖规划、控制、安全层、接口和现场问题；
  遗留项与验收记录见归档。

## 3. 详细记录（归档）

- [`../archive/details/ros1/ros1_navigation_architecture.md`](../archive/details/ros1/ros1_navigation_architecture.md)
- [`../archive/details/navigation/nav-ros1-thread-model.md`](../archive/details/navigation/nav-ros1-thread-model.md)
- [`../archive/details/navigation/nav2-rpp-reference.md`](../archive/details/navigation/nav2-rpp-reference.md)
- [`../archive/details/navigation/controller-comparison-2026-11.md`](../archive/details/navigation/controller-comparison-2026-11.md)
- [`../archive/details/navigation/narrow-door-075-investigation.md`](../archive/details/navigation/narrow-door-075-investigation.md)
- [`../archive/details/navigation/2026-10-28-hardening-wave.md`](../archive/details/navigation/2026-10-28-hardening-wave.md)
- [`../archive/details/navigation/2026-10-29-audit-wave.md`](../archive/details/navigation/2026-10-29-audit-wave.md)
