# 定位工作图 W/V 升级：P0 基线记录

基线提交 `c7943705`（代码与 `462ea4bc` 相同，之后只增加了文档）。记录日期 2026-12-26。

本文件是后续每个批次回归时比对的基准。批次结束时跑同样的命令，逐目标与这里对照，不允许出现新的失败。

## 1. 环境

| 项目 | 做法 |
| --- | --- |
| 核心 | WSL `Ubuntu-22.04`，独立构建树 `src/rosiwit_slam/build`，C++17。新增测试文件后要重新配置 CMake（按 `test/test_*.cpp` 通配，配置期生效） |
| ROS1 | WSL `Ubuntu-18.04`（melodic，GCC 7，PCL 1.8，gtest 1.8）。`catkin_make -j3` 构建库；catkin 的 gtest 目标不在默认构建里，要 `make -C build <目标>` 单独构建 |
| ROS2 | （2026-12-26 更正）`Ubuntu-22.04` 里装有 ROS2 humble 与 colcon。`rosiwit_slam_ros2` 用 WSL 文件系统内的独立构建目录编译并运行它自己的测试。此前只查了 `Ubuntu-24.04`（那里确实没有 ROS2，也没有 Docker）就写下“编译不了”，是错的 |
| 实车数据 | 没有。仓库里没有旧格式的工作图文件，也没有录包包 |

## 2. 核心套件结果

命令：构建全部 `test/test_*.cpp` 目标（出错继续），再 `ctest -j2 --timeout 900`。

目标总数 68，通过 58，未通过 10。未通过的全部不是这次工作引起的：

| 目标 | 状态 | 类别 | 说明 |
| --- | --- | --- | --- |
| `test_ceres_backend` | 失败 | 既有失败 | 被测代码不依赖工作图相关头文件 |
| `test_grid_map_generator` | 失败 | 既有失败 | 同上 |
| `test_gicp_localization` | 失败 1 例 | 既有失败 | `GicpLocalizationTest.GetPoseSucceedsWhenInit`：没有地图时 `getPose` 返回 false，其余 6 例通过 |
| `test_ieskf_noise_scaling` | 未运行 | 环境缺项 | 这棵独立构建树缺 Sophus 头文件路径，编不过 |
| `test_ieskf_planar` | 未运行 | 环境缺项 | 同上 |
| `test_ieskf_wheel_speed` | 未运行 | 环境缺项 | 同上 |
| `test_lidar_genz_p2p` | 未运行 | 环境缺项 | 同上 |
| `test_lidar_ground` | 未运行 | 环境缺项 | 同上 |
| `test_lidar_reuse_correspondences` | 未运行 | 环境缺项 | 同上 |
| `test_lidar_wheel_fusion` | 未运行 | 环境缺项 | 同上 |

七个编不过的目标只包含 FAST-LIO2 的头文件，与工作图无关。

与工作图直接相关、在基线上通过的目标：`test_working_map_io`、`test_map_model`、`test_map_files`、`test_overlay_map_maintainer`、`test_w_channel`、`test_map_update_worker`、`test_map_policy`、`test_session_map`、`test_slam_pipeline`、`test_localization_debug_state`、`test_base_reanchor_arbiter`。

## 3. ROS1 结果

| 项目 | 结果 |
| --- | --- |
| `rosiwit_slam_ros1_lib` | 编译通过，无错误 |
| `test_working_map_save` | 1/1 通过 |
| `test_fitness_base_background` | 4/4 通过 |
| `test_map_switch_rules` | 4/4 通过 |

## 4. 基线夹具与等价性证明方法

任务书要求固定一份旧工作图、原始扫描、参数和回放轨迹。没有实车数据，夹具只能合成：

- 旧格式工作图用测试里一个独立的最小 PCD 写入器产生（`test/legacy_working_map_fixture.h`），它直接拼文件头和原始字节，不经过生产的读写代码。三代格式各一份，并包含任务书点名的极端情况：只有 0 和 1 的旧图、全是 1 的新图、非整数的浮点 W。
- 原始扫描序列沿用现有维护器测试里的合成点云（墙、地面、新货架），参数沿用这些测试的配置。
- 决策记录的方式是把旧程序在这些输入上的输出写成黄金用例：每个计票单位后的 W（格数）、升格与拒绝、判死、保存重载后的结果。

归一化前后决策等价靠四件事证明：

1. 证据内核的穷举用例：W 从 0 到 255、步长从 −8 到 8 共 256×17 种组合，归一化后还原成整数完全一致（任务书 T01）。
2. 既有维护器用例按格数重新表述，期望的数字一个都不改。136 还是 136，判死的帧数不变。
3. 黄金用例：旧格式夹具的读法、非整数 W 的第一次计票仍按旧规则截断。
4. 流水线与 ROS1 的端到端保存用例：`test_slam_pipeline` 的工作图用例和 ROS1 的 `test_working_map_save` 连续三次落盘。
