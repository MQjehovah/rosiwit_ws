# 历史归档

以下文档保留当时的实验数据和设计上下文，但结论已被新方案覆盖或未实施，不再作为当前实现依据。

| 文档 | 状态 / 替代 |
|---|---|
| [`ephemeral_voxel_map_plan.md`](ephemeral_voxel_map_plan.md) | 滚动子图+锚定 v2（2026-11-21）；已并入 `architecture/SCHEME_PERSISTENT_MAP.md` §2/§4 |
| [`anchor_submap_design.md`](anchor_submap_design.md) | 车底贴地/桥接/zip-up 设计；已并入总纲，其中“雕刻图”章节已废弃（并集/压制组合改为工作图直更） |
| [`LOCALIZATION_ANCHOR_2026-11-25.md`](LOCALIZATION_ANCHOR_2026-11-25.md) | 方向可观测性实验报告；已并入总纲 §7（现场配置差异/冻结逃逸） |
| [`overlay_single_map_plan.md`](overlay_single_map_plan.md) | overlay 单一栅格方案（2026-11-24），未实施 |

## 详细调查原文（`details/`）

合并前的开发/调查文档原文保留在 `details/`，按主题分组：

- `details/mapping/`：回环/建图/地图质量/FAST-LIVO2 等详细调查
- `details/localization/`：定位/重定位/线程/优化评审/反光板插件等详细调查
- `details/navigation/`：导航线程/控制器/nav2 参考/窄通道/加固审计
- `details/ros1/`：ROS1 接口/线程/评审/测试/架构/精简文档

活跃汇总文档见 `docs/dev/` 下的 `mapping.md / localization.md / navigation.md / ros1.md`。

旧参数值以当前配置文件（如 `ros1_ws/src/rosiwit_slam_ros1/config/default.yaml`）和
`architecture/SCHEME_PERSISTENT_MAP.md` 为准。
