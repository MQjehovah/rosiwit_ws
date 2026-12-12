# vendor: teb_local_planner 0.8.4

来源: `ros1_ws/src/teb_local_planner`（原本是工作区里的独立 catkin 包）。
位置: 仓库根目录 `vendor/teb_local_planner`。这是**原样 vendor** 的代码：
只改了消息/配置的命名空间，没有做 ROS 解耦。

为什么不做私有化: TEB 的核心文件（`teb_config` / `optimal_planner` /
`timed_elastic_band` / `homotopy_class_planner`）长在 ROS、
dynamic_reconfigure 和 g2o 上；要放进 `src/rosiwit_navigation/src/algorithms`
就得重写优化器（引入或替换 g2o），那是另一个量级的工程。

## 谁来构建

`ros1_ws/src/rosiwit_navigation_ros1/CMakeLists.txt`：

- `add_message_files(DIRECTORY <本目录>/msg ...)`
- `generate_dynamic_reconfigure_options(<本目录>/cfg/TebLocalPlannerReconfigure.cfg)`
- `catkin_package(...)`
- `add_subdirectory(<本目录> ...)`

本目录的 `CMakeLists.txt` 只是**构建片段**：不调用 `project()` /
`catkin_package()`，也不生成 msg 和 cfg（都由宿主包生成），因此目标名
`teb_local_planner` 和头文件路径 `<teb_local_planner/...>` 对下游完全不变。

## 相对上游的改动

消息和 dynamic_reconfigure 改由宿主包生成，所以类型命名空间从
`teb_local_planner` 变成 `rosiwit_navigation_ros1`：

| 文件 | 改动 |
|---|---|
| `msg/TrajectoryMsg.msg` | `teb_local_planner/TrajectoryPointMsg` → `rosiwit_navigation_ros1/TrajectoryPointMsg` |
| `msg/FeedbackMsg.msg` | `teb_local_planner/TrajectoryMsg` → `rosiwit_navigation_ros1/TrajectoryMsg` |
| `cfg/TebLocalPlannerReconfigure.cfg` | `gen.generate("teb_local_planner", ...)` → `gen.generate("rosiwit_navigation_ros1", ...)` |
| `include/teb_local_planner/teb_config.h` | 配置头 include 与 `reconfigure()` 形参类型改到宿主包命名空间 |
| `src/teb_config.cpp` | `TebConfig::reconfigure()` 形参类型同上 |
| `include/teb_local_planner/optimal_planner.h` | `TrajectoryMsg.h` include 改到宿主包 |
| `src/visualization.cpp` | `FeedbackMsg.h` include、`using rosiwit_navigation_ros1::FeedbackMsg;`、`advertise<>` 类型 |
| `cmake_modules/FindG2O.cmake` | 头文件搜索加上 `${CMAKE_PREFIX_PATH}` / `${G2O_ROOT}`：`ros-melodic-libg2o` 把 g2o 装在 `/opt/ros/melodic`，原模块只找 `/usr`、`/usr/local`，会直接 FATAL |

## 已移除的文件

- `CMakeLists.txt` / `package.xml` / `teb_local_planner_plugin.xml`（不再是独立包）
- `src/teb_local_planner_ros.cpp`、`include/teb_local_planner/teb_local_planner_ros.h`
  （move_base / mbf 插件入口；工作区里没人用，且它是 costmap_2d/mbf/nav_core 的依赖源）
- `src/test_optim_node.cpp`、`launch/test_optim_node.launch`
  （上游调试节点，依赖 dynamic_reconfigure server）
- `.travis.yml` / `.gitlab-ci.yml` / `docker/`

保留 `scripts/`、`test/` 作为上游参考，不参与构建。

## 依赖

编译期需要（Ubuntu 18.04 / ROS Melodic）：

```
ros-melodic-base-local-planner ros-melodic-costmap-converter
ros-melodic-dynamic-reconfigure ros-melodic-libg2o ros-melodic-tf
libsuitesparse-dev libboost-{system,thread,graph}-dev
```

`FindG2O.cmake` / `FindSUITESPARSE.cmake` 随本目录 `cmake_modules/` 提供。

## 更新上游时

重新拷贝后，按上表把相应位置改回来；`msg` 和 `cfg` 里的包名也别忘了，
否则 `generate_messages` 会去找一个不存在的 `teb_local_planner` 包。
