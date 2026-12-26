# 清洁导航复审、进阶功能与实机验证说明

> 下文保留第一轮实现与对照实验记录。后续对任务隔离、双频控制、连续进度、换行、贴边和复检的实现、默认值与验收边界，见[分项开关与验证记录](navigation-cleaning-switches-and-verification.md)。第一轮的 U 弯数据不代表新增开关的实测效果。

当前工作区以 GLM 导航分支 `c4099076` 相对 `71d010f0` 的九个提交为起点。原分支保持不变。本文用于交接 [三种模式设计](navigation-cleaning-offset-drive-design.md)、[进阶技术选型](navigation-cleaning-advanced-techniques.md) 和 [整改任务书](navigation-remediation-implementation.md) 的实现。范围为共享 C++ 核心、ROS1 任务接线与 ROS2 兼容构建。ROS2 没有增加 ROS1 专用清洁消息或任务入口。

## 1. 复审结果

GLM 版本独立构建后原有 36 个 CTest 目标全部通过。以下缺口在复审中另行处理。

| 发现 | 当前处理 | 核对入口 |
| --- | --- | --- |
| 贴边间隙原以轴心计，错把轴心距当刷沿距。贴边停止、TF 和传感器失败可能继续上一拍 | 车身多边形沿墙法向投影，工作侧刷具外缘独立计算，实测净空不足停止。只接收精确 left/right，其余命令结束活动贴边。失边、过期和停止走硬停 | [贴边控制器](../../src/rosiwit_navigation/include/rosiwit_navigation/nav_core/edge_cleaning.hpp)、[ROS1 主节点](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp) |
| 低速点被用作旋转标记，阻塞位置始终取第 20 点，掉头或回环会误判 | 依据同址航向变化识别事件，以本段进度和前方 0.5 m 弧长选择阻塞点。预测控制每次仅载入下一个停转事件前的段 | [运动辅助函数](../../src/rosiwit_navigation/include/rosiwit_navigation/nav_core/cleaning_motion.hpp) |
| 关闭舒适减速连带取消接近预测。安全层或限速改写命令后整形器内部仍保留原速度 | 将接近预测独立计算，保留最终限制。整形器按实际发布值同步。新增关闭舒适减速时的预测回归 | [安全监控](../../src/rosiwit_navigation/src/nav_core/safety_monitor.cpp) |
| 遥测时效、无效点云、错帧与重复数据。仅有 x 字段就能更新时间 | 检查时间、XYZ 布局、变换与有效点，成功后更新。扫描、点云时间与数据受相应锁保护。激光和里程计要求非零、递增的源时间戳。点云要求小端、紧凑、单值 FLOAT32 XYZ |
| 覆盖配置遗漏 NMPC 参数、周期、软障碍列表。速度插值使用了错误的区间，实测停滞可被上拍命令替代 | 统一参数与障碍输入，按实例选择原始或膨胀栅格。修复轨迹插值，求解失败、非有限数据、超预算触发停机，取消停滞速度替代 | [NMPC](../../src/rosiwit_navigation/src/algorithms/local_planner/nmpc_controller.cpp) |
| 覆盖区触及地图边缘会缺少距离场边界，单栅格短行可能死循环，转场搜索失败时直穿障碍 | 补边界种子，有限遍历短行，过滤不可达外环，转场未连通拒绝路线。换图终止旧覆盖任务，同图跳变打断扫掠并清旧线 | [覆盖栅格](../../src/rosiwit_navigation/src/nav_core/coverage_grid.cpp) |

现场兼容性需要单独核对。消息时钟回退后要重新建立时间基准，不能沿用旧订阅历史。无有效回波按失效处理。旧驱动如果没有源时间戳，先修驱动时间或在已验证的适配器补采样时间。现有 movebase 协议的业务结果仍位于结果字段，部分覆盖另看覆盖状态、面积和 completion_reason。不能仅凭 actionlib 的终态推出清洁已完成。

## 2. 功能、启用方式和局限

生产入口见 [default.yaml](../../ros1_ws/src/rosiwit_navigation_ros1/config/default.yaml)。保留默认覆盖 Pure Pursuit。先使用速度话题完全隔离的仿真或回放，按组打开，逐项比较。清洁动作仍由上层业务控制，导航没有直接向泵、刷盘和电机发作业指令。

| 能力 | 参数及默认值 | 作用与边界 |
| --- | --- | --- |
| 工具跟踪 | `coverage_controller_name=pure_pursuit`，切至 `nmpc` 后可设 `coverage_tool_weight=0`、`coverage_wheel_jerk_weight=0` | 轴心轨迹推导工具参考，位置和航向联合反馈。七状态 iLQR 纳入上一拍线角加速度。轮 jerk 为软代价。只有单轮速度上限是单独的硬限幅，尚无轮端加速度与 jerk 硬约束求解器 |
| 有限候选进度优化 | `coverage_contouring=false`，`coverage_nmpc_budget_ms=0` ms | 每拍在保留、加快、放慢之间选，倍率 0.5～1，10 Hz 时单步至多改变 0.05。只在预测域推进，面积和路径进度由观测决定。属于有限候选近似，尚未连续联合优化每步进度。预算为求解返回后的拒发门槛，不能中断求解 |
| 换行 | `coverage_overlap=0` m、`coverage_skip_rows=false`、`coverage_turn_radius=0` m、`coverage_headland_width=0` m | 均分后行距不超过工具宽度减重叠的栅格下取整，最小一格。试隔行需非零半径和足够空间，比较转弯长度、曲率平方积分与水扒外侧缺口。保留原停转兜底。仍为半圆候选，未实现回旋线和完整时序最优换行 |
| 贴边 | `edge_cleaning_enabled=false`、`edge_predictive=false`，间隙 0.05 m，车体净空 0.04 m | 可选 3 档速度 × 25 个角速，每个预测 12 步。使用局部拟合直墙，预测各顶点和刷沿。不具备门洞语义或任意角点自动接续，丢墙停车。贴边单独命令与覆盖互斥 |
| 自由导航 | `mppi_smooth_weight=0` | 正值启用相关控制增量及加速度变化代价。为现有 MPPI 的工程变体，未复现论文完整分布校正。不要在发布端叠加滞后低通 |
| 轮端与负载 | `drive_track=0` m、`drive_wheel_limit=0` m/s、左右 m/tick 和 gyro 比例默认 0，滑移阈值 0 rad/s，电流阈值默认 0 | 零关闭对应能力。取 robot_info 编码器增量与 IMU，按有符号比例换算，支持 32 位回绕。连续 3 拍异常，将自主候选 v、ω 同比缩至 60%，10 拍正常解除。刷盘电流独立判定。两轮等量空转无法由偏航差识别，缺数据不证明地面无滑移 |

## 3. 清洁反馈和质量检测

- **工具几何**。轴心为原点，前为 x 正，左为 y 正。工具中心 `coverage_tool_x/y` 默认 0 m，有效直径取 `coverage_sweep_width`，默认 0.5 m。水扒中心 `coverage_recovery_x/y` 默认 0 m，横向有效宽度 `coverage_recovery_width` 默认 0 m，正值表示湿洗。当前模型为一个有效刷盘和一条刚性横向水扒。两侧偏置反向换行的完整补偿、随动摆角、液体扩散、胶条变形仍需实测。不可直接照搬仿真尺寸。
- **工作状态**。默认 `clean_feedback_required=false`，按移动估计覆盖。设为 true 后，订阅相对话题 `clean_info`，消息 [CleanInfo](../../ros1_ws/src/xzrobot_ros_dependency/msg/CleanInfo.msg)。必须设置真实 `clean_brush_down`，湿洗还要 `clean_bar_down`。默认 -1000 为无效哨兵。无 Header，只能按收包时间判断，默认有效期 0.5 s。故障或失联硬停，刷盘抬起或未转不计刷洗。刷盘有效区近似布水区，水扒落下且吸风工作经过已布水单元后才计收水经过，同时布水保留待回收。空帧或位姿跳变断开插值。单次任务内存数据，不写定位 PCD。
- **质量标记**。启用 `coverage_quality_feedback` 后，订阅相对话题 `cleaning_defect`，geometry_msgs/PointStamped，header 为采样时间及全局坐标系，x/y 单位 m，本接口约定 z=1 为确认污渍、z=2 为确认水痕。仅处理活动任务的新鲜已覆盖点。水痕告警保留到任务结束，不能触发补水。另开 `coverage_resweep_dirt` 后确认污渍可将对应格重开一次，在后续规划中优先保留相关作业带。只限制每格重开次数，尚未建立整机复扫时间预算。不可达和未核验收水需复查。报告字段包括 `feedback_required`、`pending_recovery_m2`、`collected_pass_m2`、`wet_alert_cells`、`dirt_alert_cells`、`retry_cells`、`slip_limited`、`load_limited`。收水经过和真实干燥分别验收。
- **独立后视候选节点**。[rear_inspection_node](../../ros1_ws/src/rosiwit_navigation_ros1/src/rear_inspection_node.cpp) 不随导航默认启动。输入 `rear_floor_bev` 为已经校正到地面的 mono8 图像，图像 frame 为 base_frame，列从左至右，行从近到远，中心列对准车体中线。私有参数 `pixel_m` 为 m/像素，`front_x_m` 为首行前缘在车体系的负 x 值，均须实际标定。默认 `contrast=35` 灰度、`min_area_px=12` 像素。通过双侧对比和连通域形状提取纵向水痕、暗色污渍候选，以图像采样时间查询 TF，发布 `cleaning_candidate`。地砖缝、反光和阴影会误检。此输出与确认话题隔离，不要直接重映射驱动复扫。真实光照、视场、准确率和跨帧确认尚未验证。
- **打滑观测**。相对话题 `robot_info` 使用 [RobotInfo](../../ros1_ws/src/xzrobot_ros_dependency/msg/RobotInfo.msg)。编码器和陀螺仪有符号比例、有效轮距及阈值需全套标定。无 Header 的收包抖动可能影响短时速度估计。当前仅能降低候选速度，不能代替驱动安全保护。

## 4. 验证记录

### 4.1 闭环 U 弯对照

[CleaningTurnComparison](../../src/rosiwit_navigation/test/test_nmpc_controller.cpp) 采用同一条 1 m 直线、半径 0.4 m 的 180° 弯、2 m 直线。控制周期 0.1 s，积分步长 0.05 s，参考速度 0.4 m/s，轴距参数取左右轮间距 0.467 m，工具中心前伸 0.38 m。下表从 13 组中列出基线及代表性组合。

| 变体 | 工具权重 | 轮 jerk 权重 | 进度 | 到位时间 s | 车轴横差 P95 cm | 工具中心偏差 P95 cm | 轮端指令 jerk P95 m/s³ |
| --- | ---: | ---: | --- | ---: | ---: | ---: | ---: |
| 0 | 0 | 0 | 固定 | 12.4 | 2.65 | 4.72 | 0.835 |
| 7 | 20 | 0.03 | 固定 | 12.5 | 2.34 | 3.98 | 0.558 |
| 8 | 20 | 0.03 | 可变 | 13.7 | 1.89 | 3.19 | 0.488 |
| 9 | 20 | 0.10 | 固定 | 12.6 | 2.40 | 4.31 | 0.412 |
| 11 | 20 | 0.30 | 固定 | 12.8 | 2.60 | 4.80 | 0.346 |

建议先回放变体 7，时间增加 0.8%，工具偏差降约 16%，轮端指令 jerk 降约 33%。变体 8 更准，但耗时增加约 10.5%。变体 11 很平滑，工具偏差略高于基线。默认部署仍保留原控制器。第一版直接在 1、0.75 和 0.5 倍间切换，轮端指令 jerk P95 达 1.342 m/s³，已改为相邻周期限变化的候选。

这些比较使用本次修改后关闭工具项的 NMPC 作为基线，并未比较 ROS1 默认 PP。工具偏差是模拟工具中心至对应参考折线的最短距离，轮端 jerk 是每拍左右轮缘指令二阶差分绝对值取较大者，再统计行驶阶段 P95。没有电机、地面、真实延迟、硬停、清洁负载、ROS 限速和安全整形，不能推断实车同等改善。结果参与参数筛选，仍需独立路线验证。

### 4.2 构建与测试

- Ubuntu 22.04，Release，37/37 个核心 CTest 目标通过。清洁进阶、NMPC、覆盖、贴边、安全、速度整形六个目标重复三次通过。新增 [进阶清洁测试](../../src/rosiwit_navigation/test/test_cleaning_advanced.cpp) 涵盖反馈断点、水扒时间顺序、告警/补扫、镜像贴边、轮速限制、计数器回绕、合成图像、外圈路线、超时停车与控制闭环。
- Ubuntu 18.04 / ROS Melodic，独立 catkin 构建 `rosiwit_navigation_ros1_node` 和 `rear_inspection_node` 成功。Ubuntu 22.04 / ROS Humble，`rosiwit_navigation_node` 构建成功。没有启动真实底盘、清洁机构或相机，也没有做实机录包、长时负载、并发消毒器与全 ROS 故障注入测试。

```bash
cmake -S src/rosiwit_navigation -B build/nav-check -DCMAKE_BUILD_TYPE=Release
cmake --build build/nav-check --parallel 4
ctest --test-dir build/nav-check --output-on-failure
build/nav-check/test_nmpc_controller --gtest_filter='*CleaningTurn*'
ctest --test-dir build/nav-check --repeat until-fail:3 --output-on-failure -R 'test_(cleaning_advanced|nmpc_controller|coverage_grid|edge_cleaning|safety_monitor|velocity_shaper)$'
```

### 4.3 上机前

先核对轴心 TF、轮径、轮距、刷具有效区、水扒摆动包络、传感器时钟及驱动反馈枚举。保留现有硬件停车链与地图禁区。对照同一速度上限下的旧 PP、工具 NMPC 及可变进度，覆盖左右掉头、试验墙、狭道、门洞和带载湿地。同步记录实发命令、编码器、IMU、刷具反馈与人工测量的残水。出现过期非零命令、碰撞、越界或未通过停车距离验收时停止试验。回退控制实验可将覆盖控制器改回 pure_pursuit，关闭可选采样和预测项，保留安全修复。
