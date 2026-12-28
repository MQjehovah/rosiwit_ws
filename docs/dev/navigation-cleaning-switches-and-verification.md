# 清洁导航分项开关与验证记录

未完成的算法、异常排查及 V01–V17 验收见[清洁导航 TODO](TODO-navigation-cleaning.md)。

配套 [整改任务书](navigation-remediation-implementation.md)、[偏心差速设计](navigation-cleaning-offset-drive-design.md)、[进阶技术](navigation-cleaning-advanced-techniques.md) 和[首轮复审](navigation-cleaning-advanced-review.md)。共享算法在 `src/rosiwit_navigation`，清洁任务接线在 ROS1。ROS2 验证共享库编译和链接，没有移植厂商任务协议。

## 先确认哪些行为始终生效

- 任务结果、反馈、撤销按 action goal ID 匹配。超长和非有限数值请求在抢占前拒绝。老客户端仍读取 `tracking_path_result`。接受后的覆盖任务只完成部分时发布 `PARTIAL`，结果码为 `-16`。严格终点对齐连续无进展超过 `final_rotate_timeout` 也返回失败。独立 180° 任务采用自身的进展检查。
- 控制回调在同一拍使用一次扫描快照。局部代价地图和障碍集合由工作线程交给控制线程，工作线程不写控制器。地图、禁区变更会更新版本，旧规划结果不得直接接管。健康检查包括 ROS 时间戳及里程计、激光等的单调时钟接收时间。不同传感器没有做硬件级时间同步。
- 看门狗与控制回调只在复制整形状态、提交速度时短暂共享输出锁。CBF、车体预测和安全计算在锁外。超时后两个速度话题归零，过期计算按代次丢弃，恢复要求新观测。保留已有安全参数，不能通过切换规划算法绕过停车。
- 覆盖用配置轮廓的轴对齐外包矩形做保守扫掠检查。按平移量和角度乘外接半径细分，在格心加上投影半格与采样间补偿。检查静态、未知、禁区、动态和越图，含原地旋转。覆盖区域边界限制参考点，硬禁区单独栅格化。过窄通道可能因此拒绝整条候选，应检查实际车体尺寸与禁区，禁止缩小车体换通过。

## 业务层接口迁移

防撞、急停、跌落和设备故障由业务层处理。触发后应在所有速度源共用的出口禁止运动并取消导航任务，解除和重新派单也由业务层决定。单独调用 `/nav_stop` 无法拦住调试桥或其他发布端。导航不解析底盘状态位、刷盘枚举、原始电流或编码器计数。

以下为相对话题名。原接入 `clean_info`、`robot_info` 等的部署需要同步迁移，不能靠改话题名转换消息类型。默认不开启这些可选输入。

| 话题 | 合约 |
| --- | --- |
| `nav/coverage_permit` | [CoveragePermit](../../ros1_ws/src/rosiwit_navigation_ros1/msg/CoveragePermit.msg) 使用车体系和采样时间。业务层确认本帧是否有效，以及主覆盖、湿作业、收水面积是否可计入。启用 `clean_feedback_required` 后必须收到本任务开始后的有效新样本，超时停车。负载通道独立开启。 |
| `nav/motion_feedback` | [MotionFeedback](../../ros1_ws/src/rosiwit_navigation_ros1/msg/MotionFeedback.msg) 使用车体系，业务层完成标定、时间对齐和故障剔除。仅启用滑移检测时需要。 |
| `nav/coverage_offset` | 业务层确认的覆盖几何偏角，见下表。 |
| `nav/revisit_candidate`、`nav/cell_status` | 业务层确认可进入规划的候选点、格子状态，见质量闭环。感知节点的原始输出留给业务层审核。 |

旧参数 `clean_brush_down`、`clean_bar_down`、`drive_left_m_per_tick`、`drive_right_m_per_tick`、`drive_gyro_scale`、`drive_brush_current_limit` 移到业务层处理。启用负载限制时改用 `drive_load_feedback`。业务层缺少标定或数据无效时不得伪造授权和零负载。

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
| 纵向打滑 | `drive_slip_linear_limit>0` 与 `nav/motion_feedback` | `ground_velocity` 为机器人坐标系下的 `TwistStamped`，linear.x 单位 m/s，必须来自独立地速测量。只消费 150 ms 内且未使用的样本。偏航差和归一化负载分别由独立开关控制，异常降速不叠乘 |
| 摆动水扒 | 启用业务层覆盖授权，设置 `coverage_recovery_width`、中心偏移、`coverage_recovery_arm`，开启 `coverage_swing_feedback` | `nav/coverage_offset` 为机器人坐标系的 `PointStamped`，z 表示相对车体逆时针弧度，限 ±π/2。收水按铰点和摆角插值。超时断开面积插值并停车。关闭时按刚性水扒估算 |

## 质量闭环

1. `coverage_quality_feedback` 允许消费业务层确认的 `nav/cell_status`。消息为全局坐标系 `PointStamped`，x、y 是地图米制坐标，z 的 1、2 分别表示污渍和残水。过期、任务前、定位异常等数据不受理。未开启刷盘真实反馈时，面积仅代表几何扫过。
2. `coverage_confirm_candidates` 单独控制业务层 `nav/revisit_candidate` 接入。同位置一格内、1 s 内、至少三帧、跨度不小于 80 ms，最多维护 256 个候选。跨帧确认只能减少孤立误检。后视灰度检测仍需按地材、光照和拼缝标注评估。
3. `coverage_resweep_dirt` 允许在已扫可达区域登记污渍复扫。每格最多一次，任务最多 `coverage_retry_cells` 格，只剩复扫格时才启动 `coverage_retry_seconds` 附加时间预算。残水和待回收格不触发复扫，后到的残水可撤销未执行的污渍复扫。导航不控制喷淋硬件。
4. `coverage_verify_clean` 启用显式复检。z=0 表示上游确实复检干净，要求重新扫过且无待收水。没有检测结果不会清除告警。报告中 `verified_cells`、`unresolved_cells`、`retry_cells` 与几何覆盖面积分别统计。结束时仍有待回收或要求复检而未通过，返回部分完成。默认后视灰度检测只报候选。明确干净需要独立观测源，可通过下文的语义标签接口接入。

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

| 基线离线测试（`36fdcc97`） | 通过情况 |
|---|---|
| Movebase 协议、多段路径和进度 | 25/25 |
| ROS1 默认配置 | 25/25 |
| ROS1 三线程，30 Hz 控制与 10 Hz 异步采样 | 25/25 |
| ROS1 独立贴边和受阻覆盖 | 29/29 |
| ROS1 三线程组合配置，暂停和恢复模拟时钟 | 连续三轮各 28/28 |

本次 Release 构建通过 37/37 个核心 CTest 目标，其中清洁专项 19/19。Melodic 构建导航与后视节点，Humble 构建导航节点。默认和组合配置都检查 20,001 点超限拒绝、迟到取消、激光断流后两路速度归零、任务抢占与覆盖启停。独立贴边测试增加左墙捕获、丢墙停车和车头被墙阻挡的覆盖任务。阻挡用例返回 `-16`，记录 0.200 m² 和 3.39% 的实际几何进度。

基线的一次覆盖阶段异常退出没有留下堆栈，后续记录见下方 P0 回归。RViz 单发目标测试会等待订阅连接建立。

- V01–V03、V06–V08、V11–V16 有核心算法回归或部分故障注入。仍需真实扫描缺失、弧退侧后突入、动态禁区及双话题时间序列回放。
- V04、V05、V09、V10 的 P0 回归覆盖部分并发及故障场景。仍需处理 TSan 告警，验证恢复、绕障及节点销毁组合并发和跨楼层实测。
- V17 需实机、独立真值与不同地面场景。保留同一轮廓、安全参数和控制频率对照，测最小净空、停车延迟、轮端 jerk P95、刷沿横向偏差、漏扫率、残水、重复面积与任务耗时。先验收单项，再比较组合。
- 上述基线采用分步进度优化和分区内行序搜索。后续新增的联合求解、跨分区搜索与复检见下文 P1。逐地材识别和实机效果仍待验证。

## P0 稳定性回归

### 运行方法

使用独立的 Melodic 工作空间。先构建正式节点。需要注入阻塞时在同一构建目录额外构建 `rosiwit_navigation_stall_test_node`。该目标不参与默认构建或安装，正式节点没有阻塞订阅入口。加载对应的 `devel/setup.bash` 后从仓库根目录运行。

```bash
pkg=ros1_ws/src/rosiwit_navigation_ros1
cfg="$PWD/$pkg/test/cleaning_async_smoke.yaml"
test_nav="$pkg/scripts/smoke_movebase.sh"

# 生产节点，三线程传感器回调，30 Hz 控制，10 Hz 异步采样
NAV_TEST_CONFIG="$cfg" NAV_TEST_CLOCK=1 NAV_TEST_ROUNDS=60 NAV_TEST_TIMEOUT=210 \
  bash "$test_nav" 12462

# 单独验证磁盘阻塞。只在新建的本轮 ROS_HOME 下创建 FIFO
NAV_TEST_DISK=1 bash "$test_nav" 12465

# 测试专用节点，依次注入控制队列、状态锁和规划阻塞
NAV_TEST_CONFIG="$cfg" NAV_TEST_CLOCK=1 NAV_TEST_DISK=1 NAV_TEST_STALLS=1 \
  NAV_TEST_ROUNDS=5 bash "$test_nav" 12463

# 禁用独立队列，验证原有控制流程
NAV_TEST_ACTION_THREADS=0 bash "$test_nav" 12466
```

- `movebase_action_threads` 只控制兼容接口的 Action 队列。默认 2，目标和取消可以并发。设为 1 时独立串行，设为 0 时复用传感器队列。关闭兼容接口不会启动额外线程。共享队列在所有回调线程等待同一状态锁时，取消可能晚于感知超时。
- `NAV_TEST_ACTION_THREADS` 只覆盖私有 master 的参数。`NAV_TEST_SENSOR_HZ` 设定模拟里程计、定位状态、TF 和扫描发布频率，默认 20 Hz。`NAV_TEST_ROUNDS` 默认为 0，正数开启切图和 A 覆盖、B 单点、C 旋转抢占压力测试。每轮交错更新限速区、控制器和地图，向已结束的 A、B 发送迟到取消，核对 C 的归属及原始结果消息。60 轮加两次切图共 182 个目标。
- `NAV_TEST_CLOCK`、`NAV_TEST_DISK` 和 `NAV_TEST_STALLS` 均默认关闭。注入时控制队列、持有状态锁的输出前计算、异步主规划分别等待 1 s。输出前的暂停点位于最后一次代号检查之前。CSV 测试推迟打开 FIFO 读端，确认零速先于文件写入完成，随后读取数据并检查取消终态。
- 两个话题均记录 Twist 六轴。在最后一条非零命令和第一条全零命令之间计时，继续检查恢复窗口内有无非零命令。Melodic 的 Python 2 使用 Linux 已运行时间，粒度约 10 ms。看门狗判定上限为 600 ms 超时、20 ms 检查周期和 30 ms 测试余量之和。该余量用于本机测试，不能当作实测调度误差。计时点位于订阅端，不能代替底盘实测制动距离。
- 默认保留在 `${XDG_CACHE_HOME:-$HOME/.cache}/rosiwit-nav-smoke/run.*`，可用 `NAV_TEST_LOG_DIR` 指定根目录。对照 `config.yaml`、`driver.log`、`movebase_smoke_node.log`、`movebase_smoke_core.log` 和 `status`。要求驱动退出码和节点退出码均为 0，且节点在请求关闭时仍存活。脚本先向节点发送 SIGINT，等待最多 10 s 后才强制回收。节点先于驱动退出、关闭超时或检测器返回非零均算失败。

### 修复和实测结果

下列目录位于本机 WSL Ubuntu-18.04 的 `~/.cache/rosiwit-nav-smoke/`。测试使用合成输入和本地私有 master。

| 场景 | 观测结果 | 日志目录 |
|---|---|---|
| 退出回归 | 旧版驱动通过后节点退出码为 134。栈经过 `ros::Timer::~Timer`、`TimerManager::remove` 和 `CallbackQueue::removeByID`，抛出 `boost::lock_error`。修复后先停控制定时器和回调线程，再回收工作线程，确保队列比定时器晚析构 | `run.8KElsPeX`，修复后见下列正常退出轮次 |
| 取消与状态锁竞争 | 共享队列时阻塞 1 s 后感知超时 `-6` 抢先结束任务。独立队列时输出阻塞及控制队列阻塞均返回 PREEMPTED，恢复后无旧命令 | `run.ddJK8fBn`、`run.qdYS6leB` |
| 180° 转向 | 旧版第 50 轮未观察到正角速度。单测复现相反方向的微小里程计变化导致角速度翻转。仅对明确的正负半周命令，在起点附近按指令符号消除歧义，范围不超过旋转完成容差和 0.05 rad。终点超调和非半周仍按最短角纠偏 | `run.pk4RkVwQ`、`test_action_task` |
| 正式节点 60 轮 | 221 项断言通过，182 个目标各有一次结果。切换栅格宽度、同尺寸切换地图名分别返回 `-2`、`-1`。旧任务保留实际面积，实时面积清零，未观察到尺寸和数据混用。模拟时间暂停后双话题 600 ms 归零，节点退出码 0 | `run.4usfGOiZ` |
| 故障注入与 5 轮抢占 | 87 项断言通过。双话题归零间隔分别为 CSV 阻塞 30 ms、控制队列 600 ms、状态锁 610 ms、暂停时钟 610 ms。异步规划阻塞期间新旋转任务生效，迟到规划未覆盖旋转。节点退出码 0 | `run.qdYS6leB` |
| 队列配置对照 | 关闭独立队列的常规冒烟通过。单线程独立队列、60 Hz 合成传感器和 10 轮抢占通过，32 个目标各有一次结果 | `run.G4dXp72G`、`run.p1MWs899` |
| 其他回归 | 默认 25/25、异步配置 25/25、独立贴边与受阻覆盖 29/29。半周修复后重新构建 Melodic 和 Humble，核心 CTest 37/37 | `run.LPr9qhig`、`run.4GHNzkBf`、`run.obVKMkhl` |

旧记录中的**覆盖过程中异常退出**缺原始堆栈。已定位的退出时崩溃发生在请求关闭之后，不能据此认定两次事故同源。地图几何不变且上游没有提供变化的地图名时，目前仍按同图刷新处理。磁盘测试证明零速在阻塞写入之前发出，写入仍可能延迟终态和后续任务。

### ThreadSanitizer 未通过

在独立的 Melodic 构建目录中给节点和核心库均加 `-fsanitize=thread -O1 -g1 -fno-omit-frame-pointer`，可执行文件链接加 `-fsanitize=thread -no-pie`。环境为 GCC 7，已安装的 ROS 动态库未重新插桩。WSL 上首次遇到 `unexpected memory mapping`，本次仅对隔离测试进程使用 `setarch x86_64 -R`。加载该构建的环境后，在上文示例变量下运行。

```bash
TSAN_OPTIONS=history_size=5:halt_on_error=0:second_deadlock_stack=1 \
  NAV_TEST_CONFIG="$cfg" NAV_TEST_CLOCK=1 NAV_TEST_ROUNDS=60 NAV_TEST_TIMEOUT=230 \
  setarch x86_64 -R bash "$test_nav" 12464
```

`run.BvztqgzH` 第 51 轮收到覆盖目标后约 1.5 s 输出 262 点路线，随后返回感知超时 `-6`。日志中 ROS 时间依次为 1045.234、1046.739、1046.745 s。驱动未等到运动，检测器退出码 66，共报告 54 条数据竞争与 54 条潜在锁顺序反转。已有堆栈涉及 ROS 消息序列化、引用计数、定时器和 log4cxx。仅凭这些帧无法判定归属，不能排除导航自身的问题。

下一步按访问栈和锁环分组，在同样插桩的 ROS 依赖环境中复核。分别记录传感器消息时间、到达回调时间、获得状态锁时间、覆盖任务快照复制及 `coveragePlanTick` 逐段碰撞复核耗时，定位超时源。继续保留超时硬停和检测器退出码。

## P1 算法验证

五个主开关独立读取，默认均为 `false`。以下参数接在 ROS1 导航节点，后视接口接在独立的 `rear_inspection_node`。ROS2 本轮只检查共享核心的构建兼容性。回退单项时关闭对应开关并重启，其他开关和硬停链路保持原值。

| 项目 | 主开关与依赖 | 关闭和异常行为 |
|---|---|---|
| NAV-03 | `coverage_joint_progress`，需 `coverage_controller_name=nmpc`。配置 `coverage_tool_weight`、工具偏置、`coverage_wheel_jerk_weight` 和有效轮距 | 优先级从高到低为联合、连续分步、离散、常规。正的 `coverage_nmpc_budget_ms` 限制求解时间，超时、非有限解或首段碰撞要求停车。默认 0 不限制求解时间 |
| NAV-04 | `coverage_joint_order`，`coverage_order_budget_ms` 默认 20 ms。与异步规划、平滑换行、偏置补偿分别控制 | 超时、无完整解、规模超限或整条路线扫掠失败时回到原行序策略，包括已开启的隔行或分区内优化。回退路线仍需通过扫掠 |
| NAV-05 | `edge_boundary_transitions`，需车体轮廓。独立任务开启 `edge_cleaning_enabled`，覆盖环配置 `coverage_edge_side` 与正的地头宽度 | 自动要求连续三帧确认，方向突变重捕获。观测不足停车，超时独立任务退出，覆盖环回到已验证路径。关闭后恢复原贴边控制和监督配置 |
| NAV-06 | `drive_adaptive_limits`，至少配置一个正的 `drive_slip_yaw_limit`、`drive_slip_linear_limit` 或开启 `drive_load_feedback` 并提供对应输入 | 取各通道限制最严者。未配置通道不参与，已配置但缺样本会限速。关闭后沿用固定降速。遥控沿用原有处理 |
| NAV-07 | `coverage_post_pass_inspection` 需 `clean_feedback_required`、业务层覆盖授权、`coverage_quality_feedback` 与 `coverage_verify_clean`。复扫另开 `coverage_resweep_dirt` | 配置不全拒绝任务。关闭后恢复仅对已报缺陷的显式复检。后视节点的 `semantic_bev` 独立控制标签输入，默认仍用灰度候选 |

### NAV-03 控制对照

联合求解在同一次预测中搜索纵向加速度、角加速度和进度速度。按测量位置初始化弧长，沿预测时域积分进度。控制增量采用重叠三角基函数，联合计入路径、刷具、滞后、速度、轮端 jerk 和障碍代价。保留分段停转边界与首步车体检查。预测进度仅用于求解，实际面积由测量位姿和工具状态累计。

[专项测试](../../src/rosiwit_navigation/test/test_cleaning_p1.cpp) 使用 0.1 s 控制步长、0.467 m 轮距、前偏 0.32 m 的工具和 0.04 m 初始横向偏差。下表采用同一轮端 jerk 权重 0.001，统计到首次到达目标容差。两轮指令差分合并计算 P95，刷沿误差为相对最近参考点的工具横向误差。这里没有下游整形、真实轮胎、激光障碍或最终停车过程。

| 场景 | 求解 | 耗时 s | 轮端 jerk P95 m/s³ | 刷沿误差 P95 mm | 单次计算 P95 ms | 超过 100 ms |
|---|---|---:|---:|---:|---:|---:|
| 直线 | 分步 | 9.2 | 0.498 | 34.9 | 0.048 | 0/92 |
| 直线 | 联合 | 8.5 | 0.782 | 37.7 | 0.567 | 0/85 |
| U 弯 | 分步 | 28.0 | 0.416 | 26.0 | 0.099 | 0/280 |
| U 弯 | 联合 | 21.0 | 0.405 | 29.4 | 0.629 | 0/210 |

联合控制的 U 弯耗时降低 25%，直线冲击更大。把权重提高到 0.02 后，U 弯的分步和联合 jerk P95 分别为 0.155 和 0.297 m/s³。优先保留原配置做对照。另测原地不累计进度、近障硬停和极小预算拒绝输出。仍需记录目标机密集障碍和强制停转下的周期分布。

### NAV-04 行序和连接

每个分区构造步距 1 至 3、正反遍历及两种起始方向。用子集动态规划解开放路径，代价包含直连或栅格绕行、转向、曲率、工具偏置及弧线收水缺口估计。相同有向端点复用代价，同一起点复用 BFS 树，缓存只在本次规划内有效。最多 9 个分区、108 个候选，预算只约束搜索阶段。报告字段为 `order_groups`、`order_ms`、`order_selected`、`order_timeout`、`order_fallback` 和 `order_cost`。仅在选中时解释代价，原行序和回退用路线结果核对可行性。

四分区各两种方向的独立算例与 384 种穷举组合最小代价一致。另一个 100×80 格、中央障碍的四分区地图用 1000 ms 测试预算，搜索约 9.5 ms，代价 13.1545，逐段扫掠通过。最优性限于给定候选和代价模型。

| 单分区 5×4 m 用例 | 转场 m | 总长度 m | 几何覆盖率 | 重复面积 m² |
|---|---:|---:|---:|---:|
| 蛇形 | 1.155 | 41.52 | 76.60% | 0.44 |
| 隔行 | 1.155 | 44.54 | 77.76% | 1.24 |
| 联合 | 1.155 | 44.54 | 77.76% | 1.24 |
| 联合，零预算回退 | 1.155 | 41.52 | 76.60% | 0.44 |

重复面积按 1 cm 间距内插工具圆盘，统计离开后再次进入的格子，每格只算一次。转场只计 Transit 标签。该用例联合搜索与隔行结果相同，换来更多重复面积，不能据此推断大图效率。

### NAV-05 边界观测

左右侧镜像处理，每帧重新找有支撑的侧墙。缺口大于 0.18 m 时检查两侧门框，宽度超过 1.05 m 或缺少支撑时停车。车尾完全离开后不再要求旧门框可见。内角减速向外转，外角要求垂直回折证据，近侧障碍引导向外避让。对两侧点集做 0.6 s 的车体包围盒预测检查。观测原因见 `edge_observation`。阈值为当前局部几何假设，需随雷达密度和车体标定复核。

专项测试覆盖左右镜像内外角、障碍、无支撑端点和缺帧停车。沿 0.8 m 门洞两侧各输入 61 帧合成扫描，验证 0.05 m 刷沿间隙和回接直墙。位姿由测试提供，未验证真实转弯动力学或遮挡后的整岛绕行。

### NAV-06 滑移和负载

业务层负责原始编码器、陀螺仪与电流的标定和转换。导航在 `nav/motion_feedback`（`MotionFeedback`）接收车体系 m/s 轮速、rad/s 轮速差换算的角速度与独立惯性角速度，使用 150 ms 内的新样本。纵向差依赖轮速与独立地速。`nav/coverage_permit`（`CoveragePermit`）提供归一化负载 `load_ratio`，1 为额定负载，负值表示不可用。按各自阈值归一化，0.75 倍至 2.25 倍之间线性映射严重度，升降时间常数为 0.12 和 1.5 s。置信度按样本数和时效估计，超过 0.5 s 无新样本降为零。没有新证据时保留已有严重度，并施加缺测限制。

诊断中查看 `drive_severity`、`drive_confidence`、`drive_speed_scale`、`drive_turn_scale` 与 `drive_accel_scale`。加速度限制只作用于提速请求，制动和硬停沿用原链路。专项测试分别注入偏航、线速和电流异常，覆盖断流和恢复。该方法根据实时残差调节，不能识别具体地材或测出摩擦系数。

### NAV-07 视觉输入和复检

1. 语义节点配置 `semantic_bev=true`、`pixel_m` 和负的 `front_x_m`。输入 `rear_floor_labels` 是已校正的后视地面俯视图，`mono8`，header 为底盘坐标系和曝光时间。像素 0 未知、1 污渍、2 残水、3 干净。禁止把普通灰度图重映射到此话题。
2. 默认 `label_tile_px=8`，一帧最多 128 块，超限整帧拒绝。残水占至少一半报残水，无残水且污渍过半报污渍，全部干净才报干净。其他情况不输出。按曝光时刻 TF 投影每块中心，输出 `cleaning_defect` 供业务层审核，再由业务层发布 `nav/cell_status`，**此处干净编码改为 z=0**。仅确认投影中心所在格，按地图分辨率、车速和相机帧率检查逐格可观测性。
3. 严格模式下首次刷过、复扫、喷淋和收水会使对应格需要复检。污渍需要更新的刷盘反馈，旧反馈配新位姿也不能通过。残水阻止复扫，待收水阻止确认。缺陷超预算仍待处理。干净观测必须晚于该格的处理时间，两帧间隔 80 ms 至 1 s。缺帧、重复帧和过期帧不会增加已确认面积。
4. 完成阶段若仅待复检，停车等待最多 1 s 任务时间。有复扫任务时回到原预算逻辑。未解决则报告 `PARTIAL`、`-16` 和 `inspection_unverified`，核对 `unresolved_cells`。工具反馈时间取 ROS 接收时间，需核对设备延迟和图像时钟。
5. [评估脚本](../../ros1_ws/src/rosiwit_navigation_ros1/scripts/evaluate_floor_labels.py) 读取 `scene,truth,prediction` 三列 CSV，每行代表一个对齐区域，使用图像端 0 至 3 编码。保留无输出样本并填预测 0。按场景和总体输出混淆矩阵、误检率、漏检率、精确率、残水判污率及误报干净率。真实缺陷上的弃判计入漏检。分母为零输出 null。已用合成和非法输入检查统计逻辑，未获得实景准确率。

### 复现 P1

先按上文构建核心测试和 ROS1 两个节点。下列组合配置仅用于私有 master，包含缺少独立地速时的限幅。标准驱动不模拟刷盘下放，因此严格复检由核心专项单独验证。后视测试使用独立命名空间的真实节点、合成 TF 和标签，验证时间投影、未知、重复和乱序帧。

本轮 Release 核心测试 38/38 个目标通过，P1 专项 11/11 通过。Melodic 导航、后视节点和 Humble 导航节点编译通过。以下日志位于 Melodic 测试环境的 `~/.cache/rosiwit-nav-smoke/`。所有节点均按请求正常退出。

| 配置 | 结果 | 日志目录 |
|---|---|---|
| 默认 | 25 项通过 | `run.NL4gAfOx` |
| 异步 | 25 项通过 | `run.4IJNraz3` |
| 原贴边 | 29 项通过，阻挡返回 -16，实际面积 0.198 m² | `run.VbtVSRZY` |
| P1 组合与后视 | 导航 27 项通过，后视投影独立通过 | `run.5MkrKZUY` |
| P1 组合与暂停时钟 | 双话题从最后非零指令到零速均为 610 ms，丢墙停车通过 | `run.4MkJxg0z` |

```bash
/tmp/rw-nav/test_cleaning_p1
pkg=ros1_ws/src/rosiwit_navigation_ros1
cfg="$PWD/$pkg/test/cleaning_p1_smoke.yaml"
NAV_TEST_CONFIG="$cfg" NAV_TEST_REAR=1 bash "$pkg/scripts/smoke_movebase.sh" 12691
NAV_TEST_CONFIG="$cfg" NAV_TEST_CLOCK=1 bash "$pkg/scripts/smoke_movebase.sh" 12692
python3 "$pkg/scripts/evaluate_floor_labels.py" labels.csv
```
