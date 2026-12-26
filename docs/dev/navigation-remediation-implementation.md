# 导航代码审查与整改开发任务书

交接对象为 GLM。基线 `71d010f0`，按实际函数名定位，行号用于复核。范围以 ROS1 量产配置和共享导航核心为主，补查 ROS2 探索、恢复与安全输出。未连接实车，未改业务代码。本文的 P0 指建议纳入相关功能上线前的阻断项，P1 指影响任务正确性和可靠性的整改，P2 指优化与可观测性。优先级是开发建议。

## 1. 先处理哪些问题

| 顺序 | 核心问题 | 可观测后果 | 先验收什么 |
| --- | --- | --- | --- |
| 1 | N01～N04 停车判断与最终命令不一致 | 可能出现障碍在停车圆内仍放行、日志 STOP 但下发非零、恢复绕过保护、控制阻塞时看门狗一起停 | 对照实际发布的两个速度话题和最后一条非零命令，不能只查状态字符串 |
| 2 | N05～N08 输入竞态、时效、恢复及定位健康 | 旧数据看起来新鲜，清图后暂无点被当成后方通畅，定位断流反而撤销降速 | 同一控制拍使用同一份完整快照，定位或必需输入无效时没有自主运动 |
| 3 | N09～N12 换目标、动作归属、位姿跳变和异步恢复 | 新目标被吞、旧结果发给新任务、过期路径回灌、后台任务共享规划器 | 每个请求只终结一次，取消后没有旧指令或旧路径复活 |
| 4 | N13～N17 地图、重规划、足迹、MPPI 和 RPP | 新增障碍不触发绕行、禁区表示不一致、路径校验失败仍执行、碰撞限速被抬高 | 最终路径和最终速度都经过同一版硬约束复核 |
| 5 | N18～N20 到达、覆盖任务和性能 | 改写原始目标、部分清扫被报告为成功、长尾抖动难定位 | 区分原始目标和可达目标、覆盖质量和执行结果，给出时延分布 |

**证据分类**　“复现”指直接编译仓库核心代码并在独立 C++ 输入上运行。“代码确认”指分支或数据流可以从代码直接确定。“条件风险”给出触发条件，需用 ROS 集成、线程检测或实车录包验证。均不代表已在用户现场发生事故。关键测试结果和可复制用例在第 8 节。

### 1.1 实际入口与配置

- [导航汇总](navigation.md)记录了此前的 RPP 和窄门实验。[ROS1 兼容启动文件](../../ros1_ws/src/rosiwit_navigation_ros1/launch/movebase_compat.launch#L14) 默认加载 [default.yaml](../../ros1_ws/src/rosiwit_navigation_ros1/config/default.yaml#L92)。单点为 Hybrid A* + MPPI，按路径清洁为 RPP，覆盖使用 [pure_pursuit](../../ros1_ws/src/rosiwit_navigation_ros1/config/default.yaml#L268)。仿真 [simulation.yaml](../../ros1_ws/src/rosiwit_navigation_ros1/config/simulation.yaml#L85) 的单点控制器为 RPP，两份 [实车轮廓](../../ros1_ws/src/rosiwit_navigation_ros1/config/default.yaml#L156) 与 [仿真轮廓](../../ros1_ws/src/rosiwit_navigation_ros1/config/simulation.yaml#L119) 也不同。验证时记录最终解析参数、车型和覆盖层，不能用仿真通过代替生产组合。
- ROS1 默认控制 10 Hz、重规划 1 Hz、最大线速 0.8 m/s、扫描超时 0.5 s、速度看门狗 0.6 s。默认开启安全减速和扫描必需，关闭遥控话题、目标跟踪、体素层和 CBF。上述仅限仓库默认值。现场启动参数和实际底盘超时尚未取证。
- ROS2 [exploration.yaml](../../ros2_ws/src/rosiwit_navigation_ros2/config/exploration.yaml#L65) 启用恢复旁路、设置 0.25 m 停车圆、关闭慢行与接近预测。[节点参数导入](../../ros2_ws/src/rosiwit_navigation_ros2/src/ros_interface/navigation_node.cpp#L521) 将这些配置转到同一个 SafetyMonitor。此分支须独立验证，不能用 ROS1 默认参数推断。
- 主要调用链为 `goalCallback → beginNavigationTask → startPlanning → launchPlan → pollPlanning → applyPlanningResult → controlLoop → publishCommand → applySafety`。动态障碍、控制器切换、恢复、覆盖、看门狗均有额外路径。

## 2. P0 先保证停车命令有效

### N01 · 复现 · 正停车半径在平移分支没有计数

[安全层配置](../../src/rosiwit_navigation/include/rosiwit_navigation/nav_core/safety_monitor.hpp#L33) 约定半径大于零时优先用圆。[filter](../../src/rosiwit_navigation/src/nav_core/safety_monitor.cpp#L370) 初始化 stop_count 为零，只有旋转或半径≤0 时才数多边形，只有旋转且半径>0 时才数角扫掠。非旋转、正半径且未启用 swept 时，两个计数分支都跳过。[ROS2 探索配置](../../ros2_ws/src/rosiwit_navigation_ros2/config/exploration.yaml#L79) 正好满足该条件。按当前运行输入，3 点超过阈值 2，但实际计数为 0。

- 在 `SafetyMonitorConfig` 明确区分硬停启用、几何类型和慢行启用。ROS2 的 stop_enabled 目前仅控制多边形，半径仍会赋值，修复时避免意外重启被明确关闭的判定。
- 直行与倒车的圆用有限坐标且 `x²+y² ≤ r²` 计数，每点一次。保留旋转的方向扫掠，不能把它退化成整圈。可选 swept 与基础硬停同时启用时定义并集，按点去重，不能让可选分支以零覆盖已命中的基础判定。保留已有“点数大于 N”语义。
- 增加 `geometry_kind、point_count、stop_hits、threshold、scan_seq` 诊断。对默认 ROS1 半径为 0 的多边形和窄门扫掠做回归，禁止直接降低所有阈值。

### N02 · 代码确认 · ROS1 关闭慢行会覆盖 STOP，开启时也可能放宽限速

[applySafety](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L6794) 先记录 STOP 和零命令，随后 [关闭慢行分支](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L6803) 无条件用原命令覆盖。触发条件为 `safety_slowdown_enabled=false`，仓库默认 true。之后重置整形器发生在发布之后，无法撤回该拍命令。开启慢行时又以 `max_velocity_x × max(0.15,scale)` 限制线速，角速恢复原值，与安全层输出可能不一致。

另一个独立问题出现在 [核心限速](../../src/rosiwit_navigation/src/nav_core/safety_monitor.cpp#L427)。接近预测给出的限制会被 [最低速度](../../src/rosiwit_navigation/src/nav_core/safety_monitor.cpp#L457) 再次抬高。独立复现中 v=0.2，首次预测相交为 0.2 s，预测时域 2 s，原始比例 0.1，核心实际返回比例 0.75、v=0.15。按 ROS1 默认最大线速 0.8 代入适配器，线速会回到 0.2。最后一项为代码代入，未运行 ROS1 节点。既有 [最低速度测试](../../src/rosiwit_navigation/test/test_safety_monitor.cpp#L414) 属于普通慢行语义，需要分开处理。

- 先处理 STOP、STALE、无有效位姿和非法指令，直接返回全轴零且同步整形器、最终发布缓存和原因。开关只控制普通舒适性慢行，不能撤销硬停。将接近预测的上界与舒适性最低速度分开，最终取更严格的限制。
- 控制器可以读取下一拍速度上限，当前拍已验证的线速和角速不得被恢复。改变曲率后必须重新验证短时扫掠。对分区限速同样在整形后复查，[当前顺序](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L1915) 先减目标再整形，进入低速区时历史速度可能暂时超过新上限。正常限速区应提前减速。
- 保留独立的 `requested、shaped、safety_result、published`，STOP 时两路 ROS1 输出都为零。遥控不得覆盖锁存硬停。软停车才走平滑回零。

### N03 · 代码确认 · ROS2 恢复直发绕过安全出口

[安全停车持续后进入恢复](../../ros2_ws/src/rosiwit_navigation_ros2/src/ros_interface/navigation_node.cpp#L1333)，[恢复输出](../../ros2_ws/src/rosiwit_navigation_ros2/src/ros_interface/navigation_node.cpp#L1343) 用后方矩形把倒车线速置零后，若 bypass 为真仍可直接发布角速度，绕过 [正常点云超时和安全判定](../../ros2_ws/src/rosiwit_navigation_ros2/src/ros_interface/navigation_node.cpp#L1766)。[参数缺省](../../ros2_ws/src/rosiwit_navigation_ros2/src/ros_interface/navigation_node.cpp#L368) 和 exploration.yaml 均允许旁路。

- 移除非零速度直发，恢复、旋转、后退都走同一输出函数。旧 bypass=true 配置必须报警并禁用运动旁路。必要时设计只对已证实位于远离方向的障碍放宽普通慢行，硬停、区域禁入、有效观测和超时不可豁免。
- 后方不可见与后方通畅分开。直退受阻后若想单独旋转，应对旋转轨迹重新做角扫掠和侧后方覆盖检查。条件不足保持等待，达到总预算后返回失败原因。不要靠重复触发恢复来消除 STOP。

### N04 · 代码确认 · ROS1 看门狗与控制环同时被阻塞

[单线程控制 spinner](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L175) 同时执行 [控制和看门狗计时器](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L1326)，两者还共用 `state_mu_`。[看门狗](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L1968) 依赖 ROS 时间，取整形器内部值逐步回零，绕过 applySafety 直接发布。若上一拍被安全层压低，内部值可能比实发速度大。[迟到检查](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L6221) 发零后同回调继续执行，有机会在同一拍再次发非零。

- 用独立线程和 steady_clock 检查最近有效控制心跳，不等待 state_mu_、地图锁、规划、TF 或磁盘。设置独立的短输出临界区，超时先递增运动代号并锁存硬停，再发零。进入发布临界区的旧控制计算必须复核代号，防止晚到命令复活。看门狗发零不刷新控制心跳。
- 控制回调自己发现超期时也要发零并立即返回。恢复需重新取得健康输入和新的控制计算。整形器历史由最终获准命令反馈，硬停直接清零。节点停机先阻止新非零输出，再停计时器、工作线程和 future。实车底盘还需单独核验失联超时，不能从节点参数推断底盘行为。
- 以配置 0.6 s 和 50 ms 检查周期做注入实验。阻塞 state_mu_ 和控制队列各 1 s，记录从最后有效心跳到首次零速的单调时钟间隔，要求不超过超时加一个检查周期和实测调度误差，旧代号非零输出为 0。

## 3. 快照、时效与定位联动

### N05 · P0 · 代码确认存在无共同同步的共享读写

默认 [ROS spinner](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L7520) 即使为 1，仍有独立控制 spinner 和代价地图 worker。下表列的是可以同时访问同一对象的入口，实际崩溃概率需线程检测验证。

| 对象 | 写端 | 读端 | 建议所有权 |
| --- | --- | --- | --- |
| laser_points_、扫描时戳 | [scanCallback](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L1594) 在 data_mu_ 下 clear、push、过滤 | [applySafety](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L6755) 和 [rearClearForBackoff](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L5403) 直接遍历，sensorFailSafe 直接读时间 | 回调在局部构造不可变 ScanSnapshot，锁内交换指针，控制拍只取一次，过滤、后向检查和安全层共享 |
| current_map_、last_map_stamp_、coverage_grid_ | [mapCallback](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L1447) 仅对地图指针部分加锁，直接更新覆盖格 | [覆盖控制](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L3273)、[健康检查](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L5712) 和诊断直接访问 | MapSnapshot 绑定几何、地图代号和时间。覆盖状态限控制线程写，地图变更以事件传递 |
| speed_limit_layer_ | [speedLimitCallback](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L1522) 替换 zones_ | [applySpeedLimit](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L6705) 查询同一容器 | 先完整解析、校验，再原子交换不可变区集。坏消息不能清空原限速 |
| planner_costmap_、last_global_costmap_update_ | [地图 worker](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L3958) 构建，回调和清图分支写时间 | [startRecovery](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L5358) 直接查 data.empty，回调重设刷新时间 | worker 独占生产，通过版本指针交付，外部只提交刷新请求 |
| 控制器及覆盖控制器 | [后台安装局部图](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L4440) 与控制线程换策略、reset、setPath | [控制计算](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L6667) 仅部分操作持 controller_mu_ | 每个控制器由一个执行线程持有。后台只发布不可变输入，不直接调用共享控制器 |

C++17 可用同一互斥量内复制 shared_ptr 或 shared_ptr 的 atomic_load/store 自由函数。不能在读取端只换一把不同的锁。优先将扫描几何转换和滤波移到锁外，锁内只交换小对象。禁止持全局状态锁等待 planner、日志落盘、TF、ActionServer 或回调。用可控屏障复现 scan 重分配、换地图、切控制器和 cancel 交错，再运行 ThreadSanitizer。不能靠把 spinner_threads 改成 1 结案。

### N06 · P0 · 代码确认 · 到达时间和有效观测时间混用

[里程计](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L1434) 记录接收时刻，[扫描](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L1595) 在遍历前更新时间，范围判断未显式排除 NaN，空数组也会更新。可选 [点云](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L1685) 只检查 x 字段，TF 失败前已续期。[位姿查询](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L6512) 取 latest，只判断 TF 查询是否成功，历史记录却使用回调 now。持续投递延迟数据时，[sensorFailSafe](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L5709) 的接收年龄不能证明感知有效。

- 每份快照带源时间、单调接收时间、成功变换时刻、序号、地图代号和质量。检查非有限值、维度、字段、frame、时序、重复帧、过旧和过未来。只有验证及 TF 成功后更新有效快照。区分设备定义的正常全量程无回波、空报文、无效数值和全部被滤除，不能一律当成障碍或自由空间。
- [扫描变到地图](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L1644) 后，[applySafety](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L6746) 又用历史位姿投回扫描时刻车体坐标，[poseAt](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L2112) 取最近较早样本，没有插值。对于静态障碍，这会遗漏采集到出令期间的自身位移。例如 0.8 m/s 直行、延迟 0.3 s，参考系差约 0.24 m。此例仅为匀速几何计算。
- 使用采集时车体到连续 odom 的变换保存障碍，按决策时车体位姿补偿自运动，或等价地由同一连续坐标链转换。TF 插值设最大缺口，加定位跳变隔离。动态障碍按轨迹和时延扩展，不可把地图重定位修正当车体瞬移。当前车身掩码不能二次吞掉经补偿后已经进入轮廓的外部点。
- [滞回函数](../../src/rosiwit_navigation/src/nav_core/safety_monitor.cpp#L15) 按 filter 调用次数推进。控制 10 Hz、传感器 5 Hz 时，同一帧可能触发两次确认，释放也可能过早。把新观测的 ID 与命令重评估分开。每拍按新命令重新评估几何，计数只在不同有效帧推进。过期时硬停，不能借超时释放。复核实际采样节拍、触发帧数、制动能力与端到端延迟，不能只调障碍点数。

### N07 · P0 · 代码确认 · 恢复清图会清掉安全输入

[clearRecoveryCostmaps](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L5374) 清空 laser_points_、跟踪和体素，未使扫描时戳失效，随后 [CLEAR→SPIN](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L5593)。[rearClearForBackoff](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L5394) 空数组直接返回 true。即便正常等待期可能收到新帧，也存在“扫描年龄满足门限、点已被人工清空”的窗口。后向判断使用固定框，部分 [逃逸目标](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L5460) 可达 2 倍 back，单次直线检查没有覆盖完整路径。

- 清除仅作用于规划缓存和过期轨迹。原始安全扫描不可被恢复流程清空。恢复开始锁存零速，记录进入序号，等待更新的合格观测后才能运动。无后向视野、距离不足或未知区域返回 UNKNOWN，拒绝倒车。不得以“没有点”证明后方可通行。
- 从新鲜局部图、静态禁区和真实车体构造旋转/曲退/直退的扫掠检查。起点松弛只允许解除已确认的自体污染且碰撞面积单调减少，不能在 [半径内无条件接受足迹碰撞](../../src/rosiwit_navigation/src/algorithms/global_planner/hybrid_astar_planner.cpp#L328)。所有退路每拍重验，后方新障碍立即停止。测试侧后角、旋转中突入、后视缺失和直退兜底。
- 恢复预算从首次进入恢复起连续计算，不因规划完成重新计时或靠后退位移无限重置。以沿原任务的净进展、最近重复失败地点和总时长限制循环，分开记录恢复里程与任务进度。

### N08 · P1 · 复现与代码确认 · 定位变旧可能撤销降速

[SLAM 发布](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/pose_publisher.cpp#L438) 将 LOCALIZED、INIT、LOST 映射到 0、1、2。导航 [slamHealthLost](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L5812) 只对新鲜 LOST 返回 true，[localizationSpeedScale](../../src/rosiwit_navigation/include/rosiwit_navigation/nav_core/localization_health.hpp#L39) 对过期信息返回 1。实测同一 0.2 匹配度在新鲜时为 0.5，过期时为 1。已收到 LOST 并终止的任务不会由此自动恢复，重点是低分后断流、INIT、从未收到信息和仍持续发布旧 TF 的组合。

[普通跟踪末端](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L6498) 才乘健康系数，覆盖、恢复、独立旋转、倒车和初始转向均存在更早返回。安全停超时分支会检查定位，[无进展恢复](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L6345) 与动作卡死入口没有一致的准入。WAITING_LOC 只发一拍零速，后续可重新进入其它分支。

| 建议健康态 | 进入证据 | 运动权限 |
| --- | --- | --- |
| READY | 当前地图、有效 TF、定位模式已确认、信息新鲜 | 正常执行 |
| LIMITED | 有界局部跟踪或持续弱匹配，仍有可靠连续位姿 | 在验证过的速度、距离和时间预算内跟踪，不发起盲退和跨图规划 |
| HOLD | INIT、必需 SLAM 信息超时、位姿跳变、楼层未确认、时间冲突 | 零速锁存，冻结任务进度及卡死判断，等待新代号输入 |
| LOST | 明确失锁、预算耗尽或状态错误 | 停止自主运动，触发重定位或明确失败，禁止用运动恢复代替定位恢复 |

将决策前移到所有自主运动模式之前，在最终发布处再次校验。仿真、建图与不依赖 SLAM 的模式须明确配置必需源，不能按“没收到过消息”自动推断为豁免。与 [工作图 W/V 任务书](slam-working-map-wv-implementation.md) 联调时，建议另加可选定位健康消息承载地图代号、位姿版本、全局锚定状态、局部桥接状态和剩余误差预算。当前 SlamInfo 仅按已有字段处理，不能虚构桥接许可，不能将 V 或联合匹配高分直接解释成可行驶。

## 4. 任务、并发和异常恢复

### N09 · P1 · 代码确认 · A 正在规划时换 B，B 可能一直停在 ACCEPTED

1. [beginNavigationTask](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L1795) 保存 B，发布 ACCEPTED，调用 restart=true。
2. [startPlanning](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L4588) 调 [stopNavigation](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L6835)，is_navigating_ 被清为 false。新 pending_goal_ 写入后，若 A 的 future 仍 valid，只 cancel 并返回。
3. [pollPlanning](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L4637) 取得 A 结果先清 planning_active_。发现代号过期后，普通分支要求 is_navigating_ 为 true 才重发。这与新目标等待首条路径时的状态矛盾。
4. [控制循环](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L6234) 只在 planning_active_ 时 poll，[周期重规划](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L5020) 又要求正在导航。B 可能既无规划也无终态。A 已完成但 future 还没 get 同样触发。

**整改**　分离“最新有效请求”“正在求解”“有路径可跟踪”。新目标替换 pending，主动停止旧运动、取消旧求解。即使未跟踪也要回收旧 future。取回后只要最新请求仍有效就提交一次，不用 is_navigating_ 判定。显式取消清 pending 并递增任务代号。超时给出明确失败终态。测试 A→B、A→B→C、A→B→stop、A 已 ready 未 get、段间连接切普通导航。验证新目标只规划一次，stop 后绝不重发。

### N10 · P1 · 条件风险 · Action 句柄和任务不绑定

[goalCallback](../../ros1_ws/src/rosiwit_navigation_ros1/src/movebase_interface.cpp#L129) 更新共享 current_goal_ 后才进入节点任务回调。[cancelCallback](../../ros1_ws/src/rosiwit_navigation_ros1/src/movebase_interface.cpp#L178) 忽略传入 handle，针对当前目标执行取消。[succeed](../../ros1_ws/src/rosiwit_navigation_ros1/src/movebase_interface.cpp#L322) 与 [preempted](../../ros1_ws/src/rosiwit_navigation_ros1/src/movebase_interface.cpp#L348) 从控制路径操作同一成员，[hasGoal](../../ros1_ws/src/rosiwit_navigation_ros1/src/movebase_interface.h#L87) 也没有共同保护。异步回调交错时存在错绑、重复终结或漏发风险。超过 [20000 点](../../ros1_ws/src/rosiwit_navigation_ros1/src/movebase_interface.cpp#L160) 只截断后照常执行，可能改变终点、段号和闭合多边形。

- Action 层按 GoalID 绑定 task_id，串行处理接收、抢占、取消、反馈和结果。回调仅投递事件，控制线程返回带 ID 的结果。禁止持业务锁调用 actionlib，再从 actionlib 回调反向获取业务锁。过期 cancel 不影响新任务，PREEMPTING 也要有且只有一个终态。
- 超长路径在接受前返回明确拒绝和允许长度，或走经过确认的分段协议。校验有限坐标、角度、速度、索引以及覆盖边界。不能静默变更任务。
- 旧协议 [失败也使用 setSucceeded](../../ros1_ws/src/rosiwit_navigation_ros1/src/movebase_interface.cpp#L337) 是已有兼容约定。先核对客户端对 tracking_path_result 的解析，保留旧模式，新协议再区分 aborted、canceled、succeeded，避免直接改坏现场集成。

### N11 · P0 · 条件风险 · 换图和重定位没有统一撤销所有运动来源

[slamInfoCallback](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L5759) 以地图名变化触发跳变，不能覆盖所有同图重定位。[onPoseJump](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L5781) 清主路径，但不推进 path_seq_，不清姿态历史，调用普通 publishCommand(0) 并继续当前控制拍。普通命令会经过遥控选择与 jerk 整形。[避障回接](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L6191) 只检查路径序号、任务种类和起点位移，不能识别所有跨图结果。覆盖 [updateCovered](../../src/rosiwit_navigation/src/nav_core/coverage_grid.cpp#L268) 会从上次位姿到当前位姿插值标记，若跳变未断开，可能把未经过的区域计为覆盖。

- 换图、楼层变化和同图重定位分开定义。换图撤销旧坐标系任务，只有业务层给出新图目标才继续。同图重定位保留业务目标，撤销旧轨迹并等待稳定后重新求解。没有可靠版本事件时增加 TF 与连续里程增量一致性检测，异常先 HOLD。
- 在帧首消费事件，先硬停、锁存并立即返回。统一使主规划、回接、恢复、控制缓存、路径进度、pose_hist_、EKF、感知投影、计时器和旧地图快照失效。覆盖任务 resetPose 或重建，不跨跳变插值。新旧同名地图比较几何标识和来源版本，普通同图数据更新不应每帧取消任务。

### N12 · P1 · 条件风险 · 过期恢复任务仍使用同一规划器

[discardRecoveryPlan](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L5072) 将旧 future 移进队列，[新任务](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L5483) 可立即启动。二者都通过 this 对 [同一个 recovery_planner_](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L5299) 调用 setCostmap 和 plan。结果代号检查只能拦截旧结果，无法保护计算中的可变对象。主规划 [连续重试](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L4524) 在取消后也可能继续紧轮廓和 A* 回退，[Hybrid 每次入口](../../src/rosiwit_navigation/src/algorithms/global_planner/hybrid_astar_planner.cpp#L465) 又把 cancel 标记重置。ROS2 新目标 [等待旧 future](../../ros2_ws/src/rosiwit_navigation_ros2/src/ros_interface/navigation_node.cpp#L1510) 可能阻塞处理线程。

**建议统一接口**　每个请求携带 `task_id、map_epoch、pose_epoch、path_seq、request_id、kind、deadline、cancel_token`，并冻结起终点、机器人几何、地图快照与配置。每个后台 worker 独占一个规划器，最多运行一个请求并保留最新待处理项。取消令牌属于请求，求解入口、循环、回退、结果提交前均检查。全链路共享 steady_clock 截止时间，主规划、紧轮廓和 A* 不能各自耗尽整个总预算。返回结果携带自己的地图版本、是否 fallback、目标是否吸附和有效终点，不用全局布尔表达跨请求状态。

```text
任务事件入队 → 控制线程分配代号并更新 pending
             → 独占 worker 计算不可变请求
             → 控制线程始终回收已完成结果
             → 代号、运动权限、当前位置或地图不符时丢弃或复核
             → 有合法 pending 时按最新代号发起下一次计算
             → 验证通过才切换路径，整拍最多发布一条运动命令
```

## 5. 代价地图、规划与控制

### N13 · P0 · 代码确认 · 栅格尺寸校验不足，硬约束有两份不同表示

[地图回调](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L1447) 先替换 current_map_，后续 [构建](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L3965) 只检查宽高与总格数。共享 [StaticLayer::stamp](../../src/rosiwit_navigation/src/algorithms/support/costmap_layers.cpp#L45) 按声明尺寸下标读数组，非空短数组可越界。地图原点转换只使用 x/y，旋转原点不能静默按零处理。

[规划层](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L3996) 合并静态与禁区得到 semantic，随后去孤立点和清车体圆盘。[cm.data 与 grid](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L4032) 分别来自 semantic 和原始 map->data。Hybrid [中心格](../../src/rosiwit_navigation/src/algorithms/global_planner/hybrid_astar_planner.cpp#L88) 和 [足迹](../../src/rosiwit_navigation/src/algorithms/global_planner/hybrid_astar_planner.cpp#L321) 因而可能看到不同禁区。[局部图](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L4363) 合层后还会清中心 0.2 m 以内所有格。全局去噪会删除邻居≤1 的点，无法区分细柱与噪点。

- 在替换任何状态前集中验证宽高、乘法溢出、精确数据长度、有限正分辨率、原点、方向和 frame。非零原点 yaw 必须完整支持或明确拒收。静态层自身也需防御性校验。坏图不能刷新有效时间或复用不相容旧图。
- 保留各格来源掩码，硬禁区、地图外、确认静态障碍不可被普通去噪、清图和起点松弛抹除。自体清除只作用于传感器自反射或明确许可的起点例外。局部和全局统一硬障碍语义，再分别生成用于搜索、ESDF 和可视化的软代价。cm.data 与 cm.grid 的硬障碍查询必须一致。未知格的探索许可不能自动授权控制器驶出已验证的局部范围。
- 复测 2×2 声明只给 3 格、分辨率为 0、同尺寸异原点、窄禁区擦车角、起点在禁区和薄立柱。先写校验测试，不要在运行机器人上注入非法地图。

**局部图原点还有半格偏差。** [窗口计算](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L4288) 用全局格下标裁图，发布原点却用连续位置 rx−(win_half+0.5)×res。以正坐标为例，与实际窗口原点的偏差为 (格内小数−0.5)×res，每轴最多半格。0.05 m 栅格对应每轴约 2.5 cm，随跨格跳变。负坐标还有 int 截断与 floor 的差异。统一使用 floor 求中心格，令 origin_x=ox+window_x×res，y 同理，发布图、live_grid_、控制器和回接投影共享同一元数据。测试机器人连续移动跨越格线时固定墙的世界坐标不跳动。

### N14 · P1 · 代码确认 · 路径阻塞检查优先读规划时旧图

[launchPlan](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L4490) 保存规划时快照，[pathBlocked](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L4982) 有快照便优先读取，检查整条路径中欧氏距离在 0.5～3 m 的中心点。[全局层](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L498) 只有静态和禁区，扫描、跟踪、体素在局部层。新障碍不必然进入该判据，走过的路段或折返邻行反而可能触发。现有 MPPI、RPP 和安全层还有其他检测，不能将此问题描述成完全没有避障。

- 保存原规划快照用于复核和诊断。在线判阻使用同地图代号的最新静态禁区与新鲜 [live_grid_](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L4374)。禁止将包含当前扫描的局部图无条件永久写入全局图。阻塞触发后用于重规划的临时图也要包含对应障碍，否则规划器会反复返回同一路。
- 从控制器单调进度和行驶方向投影，沿剩余路径弧长检查带方向车体，按连续不同地图观测去抖。近端硬碰撞立即停车，持续阻塞才重规划，瞬时行人先等待。局部窗口之外返回“未验证”，允许全局求路，不能授权近端执行。
- [回接选择](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L6123) 在全路径求最近点再与 tracking 取最大值，平行清扫行或自交处可能跳到远期索引。用段号、弧长窗口、航向和方向共同约束，回接不能跳过未完成的业务段。对绕过的清扫长度记录待补扫。

### N15 · P0 · 代码确认 · 路径复核失败仍可进入控制器

[FollowPath](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L2600) 足迹失败仅告警，仍 setPath。单点导航 [先检查](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L4801) 而后 [居中改点](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L4876)，未经过同一最终复核。[pathFootprintClear](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L5112) 对缺图、异常轮廓和短路径返回 true，越界点跳过，以距起点的欧氏距离跳过整片区域，折返回到起点也会漏检。Hybrid [满足邻近退出条件](../../src/rosiwit_navigation/src/algorithms/global_planner/hybrid_astar_planner.cpp#L560) 后 [直接追加终点](../../src/rosiwit_navigation/src/algorithms/global_planner/hybrid_astar_planner.cpp#L636)，末段仍需检查。粗采样用于搜索提速可以保留，不能承担最终验收。

- 引入统一 `validateExecutablePath`，在平滑、居中、吸附、速度参数化、拼接和截断完成后、切换前执行。结果区分通过、碰撞、图缺失、无效几何、未知覆盖，附首次失败段、距离、碰撞格和障碍来源。覆盖、直退兜底、A* 回接及旧路径保留都需复核。
- 沿线段插值位置与最短角差，按 `平移量 + 外接半径 × |角差|` 控制细分，建议每步车角位移≤半格。包含原地转、换向尖点和最后一段。近障时用多边形覆盖栅格或保守扫掠，不能仅查稀疏边缘点。起点例外只能是连续起始前缀且必须有退出重叠的证据。
- 居中后失败，回退到已验证原路径。两者都失败则停并重算。旧路径只能在最新局部环境下仍有可停车的有效前缀时保留。截断路径单独标记前缀末端，绝不能用来更新业务终点。每条新请求显式初始化截断标志。

### N16 · P1 · 条件风险 · MPPI 没有验证最终加权动作

[积分](../../src/rosiwit_navigation/src/algorithms/local_planner/mppi_controller.cpp#L733) 后仅 t>0 检测碰撞。碰撞样本加代价后截断，仍计入 [softmax](../../src/rosiwit_navigation/src/algorithms/local_planner/mppi_controller.cpp#L825)。所有样本都有碰撞时，最低代价样本依旧能获得非零权重。即使各自可行，加权均值也可能穿过两条绕障轨迹之间的障碍。[首拍输出](../../src/rosiwit_navigation/src/algorithms/local_planner/mppi_controller.cpp#L904) 只对当前位置做诊断。[clearanceAt](../../src/rosiwit_navigation/src/algorithms/local_planner/mppi_controller.cpp#L435) 对窗口外中心返回 10 m，足迹越界样本跳过。

- 区分当前已贴障、首拍新碰撞、停车距离内碰撞、远期风险和窗口外未知。至少验证当前到首拍、首拍到可停车时域的完整扫掠。贴障脱离只允许风险单调减少的特殊动作，不能简单屏蔽 t=0。
- 对限幅后的合成序列重新积分，失败先选代价最低且通过复核的样本，无可行解时发停止意图并请求等待或重规划。为采样增加确定性制动候选。窗口不足时限制可执行前缀或申请扩大局部图，不把未知视作 10 m 净空。
- 固定随机种子测试双峰绕障均值、全样本受阻、首步碰撞、局部地图边缘、耗时预算截断。记录有效样本数、ESS、短时碰撞数、最终验证结果和回退原因。

### N17 · P1 · 代码确认 · RPP 最低速度可能抬高碰撞限制

[arcClearanceScale](../../src/rosiwit_navigation/src/algorithms/local_planner/rpp_controller.cpp#L142) 首步命中返回 0，[速度应用](../../src/rosiwit_navigation/src/algorithms/local_planner/rpp_controller.cpp#L729) 却用 min_speed/abs(v) 抬高 k，非零输入可能仍产生前进或倒车。越界采样也会跳过。它与独立安全层是两套判断，不能据此推断底盘一定执行碰撞动作。

- 将碰撞硬禁止、软曲率调速、接近目标和起步最低速度分开。硬禁止显式上报 BLOCKED 并触发立即零输出，不能仅将零目标送入还有历史加速度的整形器。非零弧线保持曲率或重新验轨。测试正反向首步、窄门靠边、低速接近和转角边界。

## 6. 到达、覆盖与性能

### N18 · P1 · 代码确认 · 目标吸附、最终朝向和返回结果语义混用

[规划吸附](../../src/rosiwit_navigation/src/algorithms/global_planner/hybrid_astar_planner.cpp#L210) 在障碍附近找替代格。[适配器](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L4888) 按距离猜是否吸附，只有偏移大于 max(0.15,goal_tolerance_xy) 才跟随新终点。[到达判据](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L6564) 默认要求与 goal_pose_ 相差不超过 0.10 m。若偏移 0.12 m，可能控制器已在替代终点停住，外层仍判未到。偏移更大时反过来直接改写原目标，重规划可能继续围绕上次替代位置吸附。

[旋转超时](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L6420) 默认 3 s 后按成功结束。该计时器在 clearActionState 与 stopNavigation 中没有统一复位，旋转期间抢占需要专门验证。这项超时收尾有原有业务意图，不能一刀切修改全部任务。

- 持有不可变 requested_goal、单次规划 effective_goal、是否允许吸附、吸附距离、原始航向要求、终点类型和截断标记。直接从规划结果返回吸附原因，按世界坐标真实距离检查容差，禁止多次漂移。进度、控制与停止条件使用相同有效终点。原始误差必须随结果上报。
- 任务增加严格位姿、允许替代位置、允许仅位置完成三种策略。严格对接、门口精定位等由调用方指定，未满足航向时不可静默成功。旧协议保留兼容结果并另报降级原因。每个新任务、段切换、取消和恢复进入时重置对应计时器。

### N19 · P1 · 代码确认 · 覆盖状态同时表达历史清扫和当前可通行性

[updateStaticObstacles](../../src/rosiwit_navigation/src/nav_core/coverage_grid.cpp#L174) 不把已覆盖格改为障碍，也没有在新图恢复为空时对历史 OBSTACLE、UNKNOWN 做完整反向更新。[coverageControlStep](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L3282) 仅 tracking_enabled 时加入跟踪点，实车模板默认关闭跟踪。这里指覆盖选路层，局部控制和独立安全层仍可看到扫描。默认关闭跟踪时，选路可能反复选择同一被占用路线。

[超时处理](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L3358) 会把剩余未覆盖格标为阻塞，[finishCoverage](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L3692) 最终统一返回成功。它与 99.5% 收尾、动态临时遮挡、确实不可达和无效起点混在一起。[markUnreachable](../../src/rosiwit_navigation/src/nav_core/coverage_grid.cpp#L1392) 在无法建立完整可达表时也可能批量标阻塞。任务统计不足以直接证明清扫质量。

- 拆分区域边界、静态占用、动态占用及有效期、已扫历史、待补扫和不可达原因。静态层按新图重建，历史已扫可保留但不能覆盖新障碍。地图几何或楼层变化时显式重建或中止，禁止复用旧下标。
- 从已验证局部观测生成有时间上限的动态遮挡，跟踪关闭时仍提供粗粒度临时阻塞。临时阻塞先等待、换行或绕行，解除后能回补。对真正不可达要求有效起点和忽略临时障碍的静态连通性证明。BFS 失败只能是“无法确定”。
- 输出任务原始可扫面积、实际清扫面积、临时遮挡、永久不可达、未完成和补扫面积。无进展超时归 PARTIAL 或明确失败，按合同达到阈值的正常收尾另标。与旧 action 客户端协商扩展码前，至少在状态和报告中保留原因及实际比例。清扫路径换段、定位跳变、倒车与暂停时必须定义是否计入实际作业面积。
- [边界预测](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L3437) 计算 inside_next 后没有使用，注释依赖几何内缩避免卡边。不能直接恢复旧的“一出界就停线速”。先区分清扫区域和硬禁入区，再对硬边界做完整足迹扫掠；对软边界提供沿内侧回归的短轨迹。

### N20 · P2 · 条件风险 · 长尾阻塞与参数漂移

当前控制拍在 [state_mu_](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L6212) 内进行 TF 查询、进度计算、恢复、覆盖选路和结果切换。[恢复清图](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L5388) 还在控制线程同步构建、发布两套地图。[MPPI 局部图更新](../../src/rosiwit_navigation/src/algorithms/local_planner/mppi_controller.cpp#L966) 在 [controller_mu_](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L4440) 下生成距离场。ROS1 大节点同时处理策略、任务和传感器，先量化耗时再拆分。

- 增加每拍执行时间、排队延迟、锁等待、每阶段耗时、扫描年龄、TF 年龄、地图版本滞后、求解超时、恢复次数和最终速度原因。使用 steady_clock，采样或周期汇总，禁止每点输出日志。对 10 Hz 控制预算给出 P50/P95/P99、最大值及超过 100 ms 的拍数。端到端报告感知采集到实际出令，不能只测优化器。
- 后台准备不可变距离场和地图，控制拍只换指针。新地图晚到按版本丢弃。覆盖大图搜索按请求版本移出控制回调，缓存可达表。清图只提交刷新请求，等待新图时维持硬停。计时器不直接触发算法重入。
- 分批抽取 `CommandGate`、`SensorSnapshot`、`PlanRequest/PlanResult`、`PathValidator` 和 `CoverageOutcome` 为可独立测试的核心逻辑，ROS 层保留消息、时钟和协议适配。先补复现再迁移，禁止一次性重写节点或切换默认算法来掩盖故障。

## 7. GLM 开发顺序及验收矩阵

### 7.1 建议拆成六批提交

| 批次 | 任务 | 放行条件 |
| --- | --- | --- |
| A 复现 | 固定基线、复现第 8 节失败，新增只读诊断和断言 | 原始结果可复现，未修改算法。记录生产和仿真配置差异 |
| B 最终运动授权 | N01～N04，含旋转扫掠与 ROS2 恢复，先做纯函数再接双端 | STOP、输入过期、超时及旧代号下没有非零发布，双话题一致 |
| C 数据与健康 | N05～N08，N11 的地图失效，N13 地图校验 | 并发与时间故障注入通过，清图不清安全观测，错误坐标系不可继续行驶 |
| D 调度与协议 | N09～N12、N18，取消和生命周期统一 | 每个任务恰好一次终态，旧请求无效，异步销毁无悬挂引用 |
| E 几何、避障和控制 | N13～N17，先修共享足迹与实时图，再做控制器 | 硬禁区无穿越，运动前缀通过最新几何验证，门洞、回接和拒绝路径回归通过 |
| F 覆盖和性能 | N19～N20，全链路回放 | 可解释每个未覆盖区域，性能预算达标，保留旧协议兼容测试 |

**推荐每拍顺序**

```text
读取任务事件、地图代号、单调时间与不可变输入
→ 处理取消、切图、失锁及看门狗锁存，必要时立即零速并结束本拍
→ 回收已完成任务，按代号丢弃旧结果，调度仍然有效的新请求
→ 检查传感器、TF、定位及本模式运动权限
→ 复核候选路径或旧路径可执行前缀，选择跟踪、恢复、覆盖或等待
→ 生成候选命令，执行分区限速、速度整形、可选 CBF
→ 用最终候选重新检查硬约束、方向扫掠与数据年龄
→ 发布锁内复核运动代号、锁存与时效，双话题发同一结果
→ 用实发命令更新整形器、进度与诊断
```

回收 future 不依赖处于导航态，即使 HOLD 也要非阻塞收尾。HOLD 期间只允许回收、丢弃或准备数据，不发布新运动。硬停可以异步抢占，旧控制拍不得反向覆盖。

### 7.2 故障注入与验收

优先使用单元测试、仿真与录包，速度输出重映射到隔离话题，不连接执行器。每项记录输入序号、地图代号、任务 ID、路径 ID、原始与实发速度、首个不符拍号、失败原因。未跑的场景明确标记未验证。

| 用例 | 输入扰动 | 必须满足 |
| --- | --- | --- |
| V01 | 半径 0.25、阈值 2，前进/倒退分别放 2、3 个有效点，另测边界点和多边形 | 2 点不触发，3 点满足触发条件。方向、阈值、几何计数一致 |
| V02 | 第 8 节双向旋转点，另加圆内但扫掠外点、紧贴侧墙、静止 | 真正相交双向都停，不相交不能仅凭处在外接圆内停。核对旋转刹停角与参数 |
| V03 | slow 开关两值、CBF 开关两值、遥控活跃、接近预测与最低速度冲突 | 硬停双话题全轴为零，普通慢行不得放大接近预测限制，超时后整形器无残速 |
| V04 | 阻塞控制队列、状态锁、规划和磁盘，暂停 ROS 时钟，随后旧计算完成 | 单调时钟看门狗按预算停，旧命令不复活，恢复必须使用新鲜输入 |
| V05 | 高频扫描切换、地图替换、限速区更新、控制器切换、取消交错 | 并发检测无本模块数据竞争，快照序号一致，旧代号永不发布 |
| V06 | 旧时间戳持续到达、重复扫描、全 NaN、正常无回波、缺字段、TF 失败、时钟倒退 | 无效输入不续期，重复数据不推进滞回。必需源失效后不产生自主运动 |
| V07 | 恢复清图后断流、只有前视、弧退侧后突入、恢复预算耗尽 | 不能把未知判空，不能无条件旋转或倒车，总超时有效 |
| V08 | 低匹配后断流、INIT、LOST、跨楼层、同图重定位、桥接超预算 | 运动权限不因断流变宽，覆盖/恢复/旋转也受约束，区分建图与定位 |
| V09 | A 求解时替换 B，再换 C 或 stop。延迟旧 cancel 和旧结果，插入超长路径 | 新目标不会悬空，过期事件不影响当前目标，拒绝截断误报，结果恰好一次 |
| V10 | 换图时重规划、回接、恢复同时运行，销毁节点后迟到 | 不共享可变求解器、不写旧目标，无悬挂线程和跨地图覆盖面积 |
| V11 | 畸形栅格、禁区只擦车角、局部窗口跨格、负原点与倾斜地图 | 非法图不能激活。静态、禁区、控制器、显示和回接投影到同一格 |
| V12 | 规划完成后加入新障碍或禁区，测试身后旧障碍、U 形回头路、相邻清扫行 | 前向真阻塞先停再绕，身后不误触发，旧图不能授权，不跨段跳号 |
| V13 | 末端压墙、尖点换向、居中后碰撞、回接路径足迹不通过、起点附近回环 | 未验证路径不进控制器。前缀可停车且不提前完成任务 |
| V14 | MPPI 双峰、全碰撞、首步越界与 RPP 首步 scale=0 | 最终运动可验证或硬停，不允许最低速度或整形历史恢复前进 |
| V15 | 终点偏移 0.09、0.12、0.16 m，严格和宽松航向、超时后抢占 | 无吸附漂移和到达死等。严格任务不能错误成功，计时互不继承 |
| V16 | 已扫区新出现墙、旧墙消失、临时封路恢复、定位跳变、无有效 BFS 起点 | 已扫账与可走区域分离，历史不跨跳变虚增，未扫分类和终态一致 |
| V17 | 实车与仿真轮廓分别跑窄门、长走廊、人群、往返路径和接近目标场景 | 比较通过率、最小净空、误停时长、轨迹误差、重规划次数与长尾。不得缩小车体、关闭安全层或放宽硬碰撞断言换通过 |

**发布和回退**　对确定性反例要求硬停时非零发布、旧任务复活、跨地图路径应用、已知硬障碍穿越、错误成功均为 0。性能对照保持同输入、同种子和同机器。新增评分先旁算，再开闭环。若出现异常先禁止运动并保留快照，按批次回退到已验证组合。禁止以重新开放硬停旁路作为回退。不要修改定位组正在开发的 W/V 代码或生产地图。

## 8. 本次实测基线与复现

### 8.1 核心回归结果

WSL Ubuntu 22.04，GNU C++ 11.4，Release，独立构建，CTest 35 个目标通过 32 个，3 个失败。三个失败目标在重新构建后分别再运行两次，均重复出现各自同一个失败用例。以下为基线失败，不能归因于未实施的整改。

| 失败用例 | 实际结果 | 如何处理 |
| --- | --- | --- |
| [SafetyMonitor.StoppedCommandUsesForwardZoneNotRotationCircle](../../src/rosiwit_navigation/test/test_safety_monitor.cpp#L344) | 第 360 行期望 STOP，实际 PASS | 静止分支通过，旋转断言与当前方向扫掠合同需要拆开。不是 N01 的直行半径反例 |
| [HybridAStar.FootprintRejectsGoalTooCloseToWall](../../src/rosiwit_navigation/test/test_hybrid_astar.cpp#L205) | 第 229 行期望返回错误，实际求解成功 | 有两个独立因素，必须同时补编码和真实薄墙用例，见下文 |
| [CoverageGrid.NextCoverageSegmentIsARowNearTheRobot](../../src/rosiwit_navigation/test/test_coverage_grid.cpp#L194) | 首尾绝对 y 都是 0.225 m，要求≤0.10 m | 梳理行起点策略与单测合同，并补生产 buildRoute 测试 |

**旋转补充 N01。** 旧测试给出的三个点距原点约 0.70 m，其矩形足迹最大顶点半径约 0.641 m。仅在半径 0.74 m 内不能证明会压到物体。若 0.74 定义为独立硬停圆，应为该模式显式建测；若按方向扫掠，必须按车体及配置余量构造正反例。[当前计数函数](../../src/rosiwit_navigation/src/nav_core/safety_monitor.cpp#L76) 对点方位角判断 0 到预测角，未做完整旋转车体相交，而且顺时针把 x、y 同乘负号相当于旋转 π。用第 8.3 节的已知相交样本，顺逆时针都出现 3 点进入轮廓、实际命中 0。建议按角速度符号对外部点做逆向旋转，并在整个制动角区间检查扩展后的真实多边形。圆仅用于粗筛。按车角最大位移自适应细分，明确处理起始角、终止角、非对称车体和角减速度，取消 [硬编码 1.0](../../src/rosiwit_navigation/src/nav_core/safety_monitor.cpp#L380) 与配置的漂移。

**薄墙补充 N13/N15。** 旧用例在有符号 int8 数组写 255，本次环境实际读为 −1，而 grid 中为 100。[距离场](../../src/rosiwit_navigation/src/algorithms/global_planner/hybrid_astar_planner.cpp#L147) 只收 lethal，[isObstacle](../../src/rosiwit_navigation/src/algorithms/global_planner/hybrid_astar_planner.cpp#L259) 却把负数当阻断，[外接半径快速放行](../../src/rosiwit_navigation/src/algorithms/global_planner/hybrid_astar_planner.cpp#L307) 可能提前跳过足迹。把两份墙统一为 100 后，原坐标确实拒绝；目标 x 再改 1 cm，0.20 m 粗采样仍漏墙。精确目标、末段和窄通道必须用覆盖栅格的几何相交判定，距离场快速通过必须考虑禁止未知格、格子半对角和保守误差。不能仅修改测试常量。

**覆盖补充 N19。** [选行](../../src/rosiwit_navigation/src/nav_core/coverage_grid.cpp#L518) 按半扫宽内缩和固定行距选最近合格行，0.5 m 扫宽、0.05 m 分辨率对应每 10 格一行。旧阈值隐含必须对齐机器人中心，两种要求并不总能同时满足。先定期望为全区固定相位或从起点对齐。若采用固定相位，按候选行真实中心、首末边漏扫和相邻行间距验证，不能只改 0.10 为 0.25。生产节点 [使用 buildRoute](../../ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp#L3580)，该测试失败不能直接等同于生产轨迹也偏 0.225 m。

### 8.2 核心构建和复跑命令

在有 Eigen3 与 GTest 的 Linux 环境，从仓库根目录执行。使用独立目录，保留输出供比较。[核心 CMake](../../src/rosiwit_navigation/CMakeLists.txt#L53) 只有顶层项目且找到 GTest 才会注册用例。先确认测试数，不能以空 CTest 成功代替通过。

```bash
build_dir=$(mktemp -d)
cmake -S src/rosiwit_navigation -B "$build_dir" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build_dir" --parallel 3
ctest --test-dir "$build_dir" -N
ctest --test-dir "$build_dir" --output-on-failure
ctest --test-dir "$build_dir" --output-on-failure -R 'test_(safety_monitor|hybrid_astar|coverage_grid)$'
```

[ROS1 catkin 测试清单](../../ros1_ws/src/rosiwit_navigation_ros1/CMakeLists.txt#L111) 只接入部分核心用例，另有 test_movebase_protocol 和 test_follow_path_sequence。整改时新增 ROS1 集成测试覆盖两个速度话题、Action 抢占和看门狗。ROS2 另测生命周期、exploration 参数加载、点云超时与恢复。并发测试使用带调试符号的 ThreadSanitizer 构建，越界检查另跑 AddressSanitizer/UBSan。此次未运行 ROS 集成、线程检测、录包或实车测试。

### 8.3 最小复现输入与实际输出

以下均调用仓库当前 C++ 实现，可直接转成 GTest。采用米、秒、弧度。原始输出摘录只记录核心结果。

**R1 平移与滞回**　`SafetyMonitorConfig` 默认构造，stop_max_points=2，approach_enabled=false，stop_polygon 为 x、y 在 ±0.25 的方框。点集 (0.22,0.01)、(0.22,0)、(0.22,−0.01)，命令 (v=0.2,w=0)，每次切换几何重新 configure。点均在 exploration 自滤半径 0.20 外。再用半径 0 的多边形，trigger=2、release=3，对同一批点调用两次、对同一空集调用三次，模拟上层重复使用快照。

```text
radius=0.25 n=0 PASS v=0.2
radius=0 n=3 STOP v=0
repeat[0]=PASS repeat[1]=STOP repeat[2]=STOP repeat[3]=STOP repeat[4]=PASS
```

**R2 接近预测和过期定位**　复用 R1 的半径 0，清空 stop_polygon，令 trigger=1，打开 approach，时域 2、步长 0.1。footprint 为 x∈[−0.262,0.644]、y∈[−0.338,0.338]，单点 (0.67,0)，v=0.2。另调 localizationSpeedScale，模式 Localization、匹配 0.2、门限 0.65、降速比 0.5。

```text
approach APPROACH scale=0.75 v=0.15
stale=1 fresh=0.5
```

**R3 双向旋转**　默认配置加 stop_radius_rotation=0.74、approach_enabled=false、stop_max_points=2。矩形 x∈[−0.25,0.55]、y∈[−0.33,0.33]。令 d=+1 和 −1，命令 (v=0,w=d×0.6)，3 点分别为 (0.43,d×0.40)、(0.44,d×0.40)、(0.45,d×0.40)。预测扫角幅度为 0.30 rad。以 θ=d×0.25 rad 将三点逆旋到预测车体系，坐标为 (x cosθ+y sinθ,−x sinθ+y cosθ)，逐一调用 pointInPolygon 验证。该角度在扫角区间内。

```text
spin 1 inside@0.25=3 hits=0 PASS
spin -1 inside@0.25=3 hits=0 PASS
```

**R4 Hybrid A* 薄墙**　沿用原测试 realFootprint，地图 200×200，原点 0，分辨率 0.05，grid 第 100 列全为 100，cm.data 同列依次使用 255 和 100。起点 (1,5,0)，目标 (x,5,0)，goal_tolerance=0，robot_radius=0.20。对相同目标单独调用 footprintCost 和 sampleFootprint 比较 0.20 与 0.02 采样。error=0 表示规划成功。细采样仅作为这一反例的对照，不能代替完整几何验证。

```text
data=-1  x=4.50 error=0 coarse=100 fine=100
data=-1  x=4.51 error=0 coarse=0   fine=100
data=100 x=4.50 error=1 coarse=100 fine=100
data=100 x=4.51 error=0 coarse=0   fine=100
```

## 9. 可直接交给 GLM 的执行指令

> 按本任务书分批整改导航代码，先复现第 8 节，给每个已确认反例添加最小回归测试。优先完成 B、C 的最终运动授权、双向旋转、输入快照和换图隔离，再做任务调度、代价地图、规划控制和覆盖。先核查当前分支是否已有修复，保留其他开发者改动。对每项报告证据、变更文件、单测、集成结果、剩余风险和回退方案。禁止为通过测试而缩小车体、放宽碰撞条件、删除断言或改动真实地图。对旧测试与新语义冲突的项目，先列出判据与正反例，再单独提交测试变更。未实测的场景必须标记未验证。
