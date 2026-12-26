# 清洁导航分项开关与验证记录

未完成的算法、异常排查及 V01–V17 验收见[清洁导航 TODO](TODO-navigation-cleaning.md)。

配套 [整改任务书](navigation-remediation-implementation.md)、[偏心差速设计](navigation-cleaning-offset-drive-design.md)、[进阶技术](navigation-cleaning-advanced-techniques.md) 和[首轮复审](navigation-cleaning-advanced-review.md)。共享算法在 `src/rosiwit_navigation`，清洁任务接线在 ROS1。ROS2 验证共享库编译和链接，没有移植厂商任务协议。

## 先确认哪些行为始终生效

- 任务结果、反馈、撤销按 action goal ID 匹配。超长和非有限数值请求在抢占前拒绝。老客户端仍读取 `tracking_path_result`。接受后的覆盖任务只完成部分时发布 `PARTIAL`，结果码为 `-16`。严格终点对齐连续无进展超过 `final_rotate_timeout` 也返回失败。独立 180° 任务采用自身的进展检查。
- 控制回调在同一拍使用一次扫描快照。局部代价地图和障碍集合由工作线程交给控制线程，工作线程不写控制器。地图、禁区变更会更新版本，旧规划结果不得直接接管。健康检查包括 ROS 时间戳及里程计、激光等的单调时钟接收时间。不同传感器没有做硬件级时间同步。
- 看门狗与控制回调只在复制整形状态、提交速度时短暂共享输出锁。CBF、车体预测和安全计算在锁外。超时后两个速度话题归零，过期计算按代次丢弃，恢复要求新观测。保留已有安全参数，不能通过切换规划算法绕过停车。
- 覆盖用配置轮廓的轴对齐外包矩形做保守扫掠检查。按平移量和角度乘外接半径细分，在格心加上投影半格与采样间补偿。检查静态、未知、禁区、动态和越图，含原地旋转。覆盖区域边界限制参考点，硬禁区单独栅格化。过窄通道可能因此拒绝整条候选，应检查实际车体尺寸与禁区，禁止缩小车体换通过。

## 独立开关

参数从 [default.yaml](../../ros1_ws/src/rosiwit_navigation_ros1/config/default.yaml) 在启动时读取。每项按默认值关闭，单独试验时只改该项及必要的标定或输入。回退时恢复对应参数并重启节点。运行中修改参数服务器不会热切换算法。

| 功能 | 启用条件 | 独立验证与回退观察 |
|---|---|---|
| 左右轮动力学 | `drive_wheel_dynamics=true`，标定 `drive_track`、`drive_wheel_limit`、`drive_wheel_accel`、`drive_wheel_jerk` | 以 v ± ωB/2 重建左右轮速度。测直线、反向、进出弯。jerk 取 0 只关闭该约束。安全减速、CBF、外部限速、硬停优先，历史以实际下发为准。关闭动力学后独立轮速上限仍生效 |
| MPPI 采样 | `mppi_increment_sampling=true` | 归一化控制增量采样，裁剪前加高斯提议分布的对数比。与 `mppi_smooth_weight` 的 0/正值交叉试验。观察有效样本、ESS、失效回退和首步碰撞 |
| MPPI 双频 | `mppi_async_hz>0`，控制频率不低于采样频率。有效期 `mppi_command_ttl` 大于一个采样周期且不超过 0.5 s | 例如 30 Hz 控制、10 Hz 采样、0.1 s 步长。单个后台任务持有求解器副本。快环按新鲜度、位姿偏差、路径、运动代次、地图和当前障碍检查短时速度。无结果立即零速。异步频率取 0 恢复同步 |
| 覆盖异步规划 | `coverage_async_plan=true` | 栅格快照只读，在途至多一份。任务、地图或起点失配则作废。等待时停车。接纳前复核扫掠，长路径复核耗时仍要测 |
| 连续进度 | `coverage_controller_name=nmpc`、`coverage_continuous_progress=true` | 对预测状态逐步求解有界进度增量，再做 iLQR。优先于三档 `coverage_contouring`。工具误差权重、轮端 jerk 权重、求解时限分别设置。预测进度不计入清扫面积 |
| 换行 | `coverage_turn_radius>0` 和 `coverage_smooth_turns=true` | 曲率按升余弦变化，两端趋零。可用 `coverage_max_turn_curvature` 约束峰值。空间或曲率不足时保留停车转向，扫掠不通过拒绝路线 |
| 行序、偏心 | `coverage_optimize_order`、`coverage_skip_rows`、`coverage_compensate_tool` 分别开关 | 行序在各分区比较相邻、隔行及有限步距遍历的连接总代价。按行驶方向反算刷具偏置，移位不可通行时保留原行。关闭路径补偿不影响按工具实际位置记账 |
| 贴边 | 独立任务用 `edge_cleaning_enabled` 与 `/edge_cleaning_cmd`。边界环用 `coverage_headland_width>0`、`coverage_edge_side=1/-1` 选择左/右，0 关闭 | `edge_predictive` 选预测跟踪。独立任务可开 `edge_supervision`，嵌入覆盖时强制监督。三帧不同时间戳确认，墙方向突变重新捕获，空窗停车。超时后独立任务退出，覆盖回到已验证的环线路径。未实现门洞语义识别 |
| 纵向打滑 | `drive_slip_linear_limit>0` 与左右轮有符号米/脉冲 | `ground_velocity` 为机器人坐标系下的 `TwistStamped`，linear.x 单位 m/s，必须来自独立地速测量。只消费 150 ms 内且未使用的样本。偏航差和刷盘电流分别由原有阈值控制，异常降速不叠乘 |
| 摆动水扒 | 启用清洁反馈、标定刷盘和水扒下放枚举，设置 `coverage_recovery_width`、中心偏移、`coverage_recovery_arm`，开启 `coverage_swing_feedback` | `squeegee_angle` 为机器人坐标系的 `PointStamped`，z 表示相对车体逆时针弧度，限 ±π/2。收水按铰点和摆角插值。超时断开面积插值并停车。关闭时按刚性水扒估算 |

## 质量闭环

1. `coverage_quality_feedback` 允许消费已确认的 `cleaning_defect`。消息为全局坐标系 `PointStamped`，x、y 是地图米制坐标，z 的 1、2 分别表示污渍和残水。过期、任务前、定位异常等数据不受理。未开启刷盘真实反馈时，面积仅代表几何扫过。
2. `coverage_confirm_candidates` 单独控制 `cleaning_candidate` 接入。同位置一格内、1 s 内、至少三帧、跨度不小于 80 ms，最多维护 256 个候选。跨帧确认只能减少孤立误检。后视灰度检测仍需按地材、光照和拼缝标注评估。
3. `coverage_resweep_dirt` 允许在已扫可达区域登记污渍复扫。每格最多一次，任务最多 `coverage_retry_cells` 格，只剩复扫格时才启动 `coverage_retry_seconds` 附加时间预算。残水和待回收格不触发复扫，后到的残水可撤销未执行的污渍复扫。导航不控制喷淋硬件。
4. `coverage_verify_clean` 启用显式复检。z=0 表示上游确实复检干净，要求重新扫过且无待收水。没有检测结果不会清除告警。报告中 `verified_cells`、`unresolved_cells`、`retry_cells` 与几何覆盖面积分别统计。结束时仍有待回收或要求复检而未通过，返回部分完成。当前后视节点只报候选，明确干净需要独立观测源。

## 验证步骤

在仓库根目录运行。两套 ROS 环境分别使用已构建的 Melodic 和 Humble 工作空间。ROS1 脚本仅用于隔离的本地 master，使用模拟 TF、里程计、激光和定位状态。组合测试配置中的轮距、速度、臂长等不应当作出厂标定。

```bash
cmake -S src/rosiwit_navigation -B /tmp/rw-nav -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/rw-nav -j4
ctest --test-dir /tmp/rw-nav --output-on-failure
/tmp/rw-nav/test_cleaning_advanced

pkg=ros1_ws/src/rosiwit_navigation_ros1
bash "$pkg/scripts/smoke_movebase.sh" 12178
NAV_TEST_CONFIG="$PWD/$pkg/test/cleaning_async_smoke.yaml" bash "$pkg/scripts/smoke_movebase.sh" 12179
NAV_TEST_CLOCK=1 NAV_TEST_CONFIG="$PWD/$pkg/test/cleaning_async_smoke.yaml" bash "$pkg/scripts/smoke_movebase.sh" 12180
NAV_TEST_CONFIG="$PWD/$pkg/test/cleaning_edge_smoke.yaml" bash "$pkg/scripts/smoke_movebase.sh" 12181
```

[专项测试](../../src/rosiwit_navigation/test/test_cleaning_advanced.cpp) 包含四个路线开关的 16 种组合，连续和离散进度的 4 种组合，MPPI 增量与平滑权重的 4 种组合，以及异步过期、换图、车角碰撞、轮端限幅、丢墙、反馈、复检和预算检查。组合测试验证启停和边界条件，不能据此推断生产现场的清洁率或舒适性。

## 验收边界

| 最终离线测试 | 通过情况 |
|---|---|
| Movebase 协议、多段路径和进度 | 25/25 |
| ROS1 默认配置 | 25/25 |
| ROS1 三线程，30 Hz 控制与 10 Hz 异步采样 | 25/25 |
| ROS1 独立贴边和受阻覆盖 | 29/29 |
| ROS1 三线程组合配置，暂停和恢复模拟时钟 | 连续三轮各 28/28 |

本次 Release 构建通过 37/37 个核心 CTest 目标，其中清洁专项 19/19。Melodic 构建导航与后视节点，Humble 构建导航节点。默认和组合配置都检查 20,001 点超限拒绝、迟到取消、激光断流后两路速度归零、任务抢占与覆盖启停。独立贴边测试增加左墙捕获、丢墙停车和车头被墙阻挡的覆盖任务。阻挡用例返回 `-16`，记录 0.200 m² 和 3.39% 的实际几何进度。

故障排查中发现过一次模拟时钟下的节点异常退出。当时的临时日志未保留，原因尚未确认。脚本已增加节点存活检查和失败日志输出。另一次 RViz 单发目标没有抵达订阅者，测试现在等待订阅连接建立才发目标。模拟时钟测试在运动时暂停时钟 0.85 s，检查两路速度，暂停中取消，恢复后再次检查。该测试不测物理制动距离。

- V01–V03、V06–V08、V11–V16 有核心算法回归或部分故障注入。仍需真实扫描缺失、弧退侧后突入、动态禁区及双话题时间序列回放。
- V04、V05、V09、V10 重点验证异步任务失效、迟到取消、双话题停车与并发开关。未完成 TSAN 长稳压力测试、所有阻塞点故障注入和跨楼层实测。
- V17 需实机、独立真值与不同地面场景。保留同一轮廓、安全参数和控制频率对照，测最小净空、停车延迟、轮端 jerk P95、刷沿横向偏差、漏扫率、残水、重复面积与任务耗时。先验收单项，再比较组合。
- 连续进度为分步有界优化，行序为有限候选搜索，双频 MPPI 采用限时速度。完整联合状态 MPCC、全局最优行序、逐地材视觉模型和实机闭环效果均没有得到验证。
