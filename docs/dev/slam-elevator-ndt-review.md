# 电梯进出与换层定位审查（ROS1 / 2D NDT）

**优先修出梯交接、跨楼层数据隔离和融合输出一致性。** 当前 `ndt` 只向 3D 提供平面观测。轿厢内 3D 匹配失效时，系统没有一条独立于楼层地图、能贯穿切图的定位通路。单调 NDT 分数阈值无法解决切图停发、出梯观测被忽略或错误重锚。

审查基线为 HEAD `b50bff49` 加审查时工作区改动，按函数名和链接定位。以下依据代码路径及公式核算，未确认现场生效配置，未运行 C++ 测试或电梯录包。复现条件用于新增测试，不能据此认定某台机器的唯一故障原因。

## 处理状态（2026-12-26，范围 A：第一、二节 E01～E10）

E01～E10 已完成代码修复并补充 C++ 回归测试（核心纯逻辑 + 流水线级 + ROS1 接口编译）。第三、五节的“轿厢内保持相对定位、出梯后再锚定”新通路未实施。**未做录包/实车验证**；下列“验证”均为自动化测试与编译。复现步骤中要求录包的量（最长间隔、静止漂移等）本次没有测量。

| 编号 | 状态 | 主要修复 | 验证 |
|---|---|---|---|
| E01 | 已修复 | 交接由核心统一拥有：应用层关闭只是“请求退出”（ExitPending），2D 继续按电梯窗口完整采纳；3D 连续 15 帧稳定（收敛、被接收、fitness 达恢复线）且有 2D 时一致（≤0.3 m / 3°）才确认接管；单帧高分不关闭；超过 `handover_timeout` 进入显式的超时降级（不是“接管成功”）。ROS 侧 `feedAllowed` 改为跟随核心相位，不再“一次 3D 健康”或固定 3 s 就停发。相位、计时起点、确认器只由定位 worker 在帧边界推进，ROS 回调线程只登记请求（最多晚一帧生效），避免关闭落在一帧中间时用旧计时起点判出假超时。 | `test_elevator_gate`（门控语义、交接判定）；`test_absolute_anchor` 的 `ElevatorHandoverPipeline.*`（退出后 2D 仍被采纳、关闭请求在帧边界生效、单帧不关闭、15 帧接管、超时状态、换图清计数） |
| E02 | 部分 | 装载期间发布循环不再整体静默：以 5 Hz 发 `INIT` + 零位姿的状态消息并保持 TF 占位，旧图坐标不发，明确表示楼层坐标无效。**未做**：相对定位独立运行、后台预装目标地图（依赖第三、五节）。 | ROS1 编译 + 走查（接口 glue 无单测） |
| E03 | 已修复 | 加载代号 `switch_gen_`：静态栅格、切图初值、2D 定位器状态、在途 2D 任务都带代号，换图判定同时看指针与代号；切图开始即清空旧层栅格，目标层栅格缺失时清空定位器并上报“该层 2D 定位不可用”；历史位姿只允许同图兜底，跨层初值无效时**不下发任何初始位姿**（核心保持未初始化，走冷启动全局重定位）并报错；播种缓存只收应用层可用初值并带代号；任务投递前复核代号；核心消费时丢弃早于新图首帧的观测（传感器时间倒退时基准跟着重置）。 | `test_map_switch_rules`（ROS1 gtest）；`ObservationOlderThanMapLoadIsDropped`、`ObservationAcceptedAfterTimeJumpBackwards` |
| E04 | 已修复 | 3D 被拒帧的 2D 修正写入同一个 ESKF，帧输出取融合器预测，与高频输出同源；高频预测执行与帧输出相同的电梯姿态锁。 | `Rejected3dFeedsSameEstimatorAsHighRate`（帧输出与高频差由 0.20 m 降到 <0.01 m） |
| E05 | 已修复 | 大修正重锚只注入通过方向门的分量，航向仅可信才改；不可信来源要先过连续确认（`corridor_weak_confirm_frames` 份独立观测残差一致且 2D/3D 同期位移一致），重锚后保持输出限速；小修正单帧步长受输出限速预算约束（修复先验锚在未限速位姿与限速输出打架导致的位姿卡住）。运动容差按观测间隔归一（`motion_slack_m` 是每秒容差）。**边界**：10 Hz 下运动门只能识别车速约 ≥0.7 m/s 时的冻结 2D 源；更低速时两份观测间的位移差在噪声以内，靠残差一致性（0.5 m）和限幅重锚兜底。 | `BigUntrustedCorrectionKeepsUntrustedAxes`（文档反例：Y、航向不变）、`BigUntrustedCorrectionNeedsConfirmation`；`test_localization_consensus` 的 `AbsBigCorrection.*`（含 1 m/s 冻结源被拒、0.35 m/s 正常同步被确认） |
| E06 | 已修复 | 残差相对观测时刻的融合估计计算，交给融合器的合成观测时间仍为观测时刻；ROS 侧轮速里程计按时间戳入队并插值到扫描时刻（乱序丢弃、断档不插值、不向未来外推），插值不到时回退到最新样本并计数；NDT 更新带扫描时间戳。 | `test_timed_odom_history`；`ResidualUsesEstimateAtObservationTime`（夹具的 ESKF 无 IMU 传播，末帧滞后旧 0.13 m / 新 0.08 m / 无观测 2.45 m，阈值 0.10 m） |
| E07 | 已修复 | 3D 局部目标为空时按“本帧无 3D 证据”处理：跳过匹配，继续 2D / 绝对观测 / 运动传播与健康判定；有合格平面证据则被消费，无证据则连续不健康帧后如实 LOST。 | `EmptyTargetTest.*` |
| E08 | 已修复 | NDT 重定位态退出改看“估计相对同期里程计预测的修正量”与有效覆盖（不再比较相邻最终位姿）；被拒绝/点数不足的帧清零稳定计数；相邻更新间隔超过 0.5 s 清零；成功更新满 60 帧仍不稳定也退出。 | `test_ndt2d_localizer`（播种后前进/倒车、两好一坏一好、长间隔、帧数上限） |
| E09 | 已修复 | NDT 输出候选峰差 `peak_margin`（旋转 90°/180° 的航向别名对同一份扫描的解释度差；**不覆盖**平移周期性别名和门外结构）；锚点级 = 解释度达标 + 峰差达标 + 已退出重定位态，否则协方差放大到强锚门限 1.5 倍以上（仍可用于跟踪，不算强锚）；电梯窗口内已锁定时实际作用的跟踪级观测不判丢，但不能当锁定证据；不可信来源的大修正只有锚点级观测才参与确认。 | `SquareCabinYawIsAmbiguous`、`PillarBreaksYawAmbiguity`、`InflateToTrackingGradeKeepsShapeAndExceedsStrong`、`TrackingGrade2dExemptsLostButNotAcquisition` |
| E10 | 已修复 | 2D 主模式：首个新鲜 2D 位姿到达才切主输出（之前核心照常跑 3D，解除 ROS 等发布位姿 / 核心等 2D 的互相等待）；交接超时后仍输出 2D（相位 ExitTimedOut、状态 INIT）；2D 断流超过 `handover_timeout` 退出主模式，走常规 3D 捕获或重定位；2D 未就绪即关闭直接 Off；ROS 播种的 5 s 超时判断前置。 | `ElevatorPrimaryPipeline.*`（就绪才切、第 4 s 才恢复 3D、2D 断流后 3D 重新捕获、交接中重开发 1、未就绪即关闭） |

行为变化（需要现场知晓）：

- 出梯后 2D 的电梯窗口不再固定 3 s：核心确认 3D 接管才结束；超时后非主模式按常规降级（3D 仍弱则 LOST → 重定位），主模式继续输出 2D 并保持 `INIT` 直到接管或 2D 断流。
- 跨层切换时应用层初值无效（四元数全零/非有限）不再用上一张图的位姿兜底，也**不下发**初始位姿：核心保持未初始化并报错，等全局重定位；需要检查 `/switch_map` 请求的 `initial_pose`。
- 2D 主模式乘梯途中 2D 断流超过 `handover_timeout` 会退出主输出、转 3D 重新捕获；应用层仍报在电梯内时，2D 恢复后不会自动切回主输出，要等下一次 `lift_type` 翻转。
- 不可信 2D（NDT/AMCL）的大修正不再单帧重锚，需要连续两份一致观测，且受输出限速。
- 2D 定位的轮速里程计按扫描时刻插值：插值不到时回退到最新样本（日志 `odom_fallback=` 计数）。
- 绝对观测（含可信反光贴）的小修正单帧步长统一受输出限速预算约束（`output_v_max` × 帧间隔，默认 10 Hz 下 0.2 m）：对外可见的运动不变（帧末限速本来就会裁到同一预算），只是内部估计不再跑到输出前面；`absolute.trusted_max_step` 大于该预算时实际按预算生效。

未新增 YAML 配置键；`localization.elevator.handover_timeout` 现在同时被核心读取（交接超时判定）。NDT 的搜索期上限（60 帧）与长间隔阈值（0.5 s）只有代码默认值，未接 YAML。

**后续实施建议优先看[第五节](#continuous-track)。** 先验证连续局部轨迹和墙面方向约束，再决定是否增加定位器切换逻辑。

## 先核实运行模式

- [ROS1 默认配置](../../ros1_ws/src/rosiwit_slam_ros1/config/default.yaml#L1160) 为 `localization.elevator.mode=amcl`。目标模式 `ndt` 使用[原始 3D 点云订阅](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/assembly.cpp#L239)，经 [base_link 高度裁剪和方位角最近点抽取](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/subscribers.cpp#L217)形成虚拟扫描，与楼层 PGM 匹配。它和 3D 前端共用雷达，遮挡、盲区和点云中断会同时影响两者。单独的 `matcher: ndt2d` 与这里的电梯辅助定位是两条路径。
- [模式定义](../../src/rosiwit_slam/include/algorithms/localization/elevator_2d_gate.h#L103)只允许 `amcl_primary` 直接作为主输出。当前没有 `ndt_primary`，未知模式会[回退到 AMCL](../../src/rosiwit_slam/include/algorithms/localization/elevator_2d_gate.h#L79)。现场先核对日志中的 `effective_mode`、`core_2d_primary`、`[ndt] gate=`、订阅点云话题、实际 TF 和 `absolute.enabled`。总开关读取见[装配代码](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/assembly.cpp#L132)。
- 最短排查顺序为进梯时是否有合格 NDT、核心实际采纳了哪种观测、切图是否停发或错图、出梯后哪一帧完成 3D 接管。仅看到调试位姿不代表核心已采纳，[调试发布](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/amcl_step.cpp#L501)早于准入与投递。

## 一、优先修复的代码问题

### E01 · 出梯后仍发 2D，核心已经不接收全量修正

[应用层关闭事件](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/subscribers.cpp#L356) 同时让核心退出电梯、让 ROS 进入 Handover。[ROS 交接门](../../src/rosiwit_slam/include/algorithms/localization/elevator_2d_gate.h#L155) 可再发 3 s，但[核心下一帧](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L4424)已释放姿态锁。[电梯标志](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L5490)随即为假，NDT 通过[非可信入口](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/amcl_step.cpp#L582)送入后，[普通区域直接忽略](../../src/rosiwit_slam/include/algorithms/localization/localization_consensus.h#L46)，走廊最多沿弱轴更新。且 ROS 用[一次健康判定](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/amcl_step.cpp#L161)就能结束交接。

**复现与验收**　3D 仍弱，发送 `lift_type=0`，继续输入优质 NDT，记录发送、接收、门控、实际更新四个计数。由核心统一拥有交接状态，区分“请求退出”和“完成接管”。接管前保持合格平面观测有效，单帧高分不可关闭。超时进入有明确状态的降级流程。

### E02 · 切图时同步停发，出现定位空窗

[切图入口](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/services.cpp#L213) 先切 idle、清输出，再置 busy 并[发布零位姿信息](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/services.cpp#L250)。[主发布循环](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/pose_publisher.cpp#L78) 和 [2D 任务](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/amcl_step.cpp#L139) 遇 busy 返回。随后还要[通知导航及同步加载地图](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/services.cpp#L435)。该区间内 2D 主模式也无法靠现有循环持续更新。

**复现与验收**　将地图加载延长到 5 s，分开测量里程计、轿厢相对位姿、楼层位姿、TF 与状态消息的最长间隔。让相对定位独立运行，后台预装目标地图，完成校验后一次切换。目标图未就绪时明确标记楼层坐标无效，零位姿或旧图坐标不能作为新楼层有效定位。

### E03 · 目标层栅格缺失或初值无效时，旧楼层数据可能被复用

[PGM 加载](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/services.cpp#L223) 失败或读锁超时只跳过替换，当前切换路径未清理旧 [static_grid_msg_](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/ros1_slam_interface.h#L359)。[2D 任务](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/amcl_step.cpp#L224) 按快照指针判断换图。另一条路径中，[初值回退](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/services.cpp#L273) 可取 120 s 内的上一张地图位姿，再被[写入目标层播种缓存](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/services.cpp#L332)。核心虽会[清空旧观测](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L2191)，ROS 层缓存没有同等的地图版本校验。

**复现与验收**　A、B 层采用不同原点和朝向，分别模拟 B 层缺 PGM、无效四元数、上次种子未消费、旧任务晚返回。栅格、初值、估计和异步任务都携带目标地图 ID 与加载代号，投递和消费各校验一次。只允许同图使用历史位姿兜底，跨层须用目标层有效初值或已标定的轿厢变换。缺图时禁用该层全局 NDT 并上报。

### E04 · 3D 拒绝时，低频修正与高频输出可能分叉

[全量小修正路径](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L5728) 只有 3D 被接受时才调用融合器。3D 被拒时[直接改 out_pose 并锚定运动先验](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L5750)，未将同一修正写入 ESKF。[高频预测](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L7772) 仍读融合器，[发布侧](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/pose_publisher.cpp#L333) 优先发预测。另有[电梯高度和姿态锁](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L6543)在帧输出端生效，高频分支没有执行相同约束。

**复现与验收**　默认 ESKF，连续拒绝 3D，输入 0.2 m 的稳定 2D 偏差，比较相同时间、相同 base 坐标下的帧输出与高频预测。让有效的平面观测独立于 3D 接受状态更新同一估计器，统一输出约束，避免重复融合。静止时两路不应交替跳回，运动时差值只能来自时间传播。

### E05 · 大修正分支会恢复已被方向门控剔除的分量

[方向筛选](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L5440) 先生成可信修正 `d2_use`，超过 [0.5 m 阈值](../../ros1_ws/src/rosiwit_slam_ros1/config/default.yaml#L1099) 后却将[原始 XY 和完整航向差](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L5720)写回，未重新检查航向方差。[重锚](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L3829) 还会使本次[输出限速失效](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L6563)。

**数值反例**　电梯内 3D 弱，平面协方差为对角阵，X、Y 标准差分别为 0.05、0.8 m，观测残差为 (1.2, 2.0) m。默认增益得到 (0.5625, 0) m，触发重锚后 Y 也被拉走 2 m。这里的残差相对于 3D 输出，可以大于 NDT 相对于自身里程计的修正。

**修复与验收**　仅注入通过方向和时间检查的分量。电梯 NDT 的大创新需连续独立观测和运动一致性确认，普通辅助观测不能直接触发全姿态重置。上述反例中 Y 和不可信航向应保持不变。

### E06 · 使用当前帧计算修正，再用旧时间戳送入融合器

[NDT 消息](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/amcl_step.cpp#L568) 使用点云时间。[平移差](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L5440) 相对当前帧输出计算，[合成观测](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L5733) 沿用原观测时间。随后 [ESKF](../../src/rosiwit_slam/src/algorithms/localization/fusion/ekf_pose_fusion.cpp#L811) 会回到该历史时刻计算新息。另有 [NDT 运动预测](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/amcl_step.cpp#L328) 读取最新轮速位姿，缺少按扫描时间插值。

**数值反例**　观测时 X=0，当前 X=0.2 m，两个估计都准确，历史可查，平移标准差 0.10 m。默认方向增益 0.4375，合成的旧时刻观测却为 +0.1125 m。滤波前就产生了不应有的新息，实际输出还取决于增益。

**修复与验收**　保留带时间戳的里程计队列，插值到统一扫描参考时刻。在观测时刻计算和融合再向前传播，或将观测及其协方差传播到当前再融合。测试静止、倒车、转弯、延迟、乱序和未来时间戳，准确同步的轨迹应无系统性新息。

### E07 · 3D 局部目标为空会提前截断 2D 定位

[同步构建目标失败](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L4913) 时回退旧位姿、可能重置融合器并提前返回，未到达 [2D 主输出](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L5374) 或 [NDT 绝对观测](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L5434)。轿厢在楼层图内缺关键帧时，即使 NDT 有效也会受影响。

**复现与验收**　提供有效 2D 栅格与扫描，令 3D 局部点云为空。将其处理为“本帧无 3D 证据”，继续运行 2D、运动传播和健康判定。验证未过期的平面证据仍被消费，无证据时如实降级。

## 二、NDT 自身和接管方案的边界

### E08 · 行驶中可能长时间保留宽松的重定位门限

[NDT 退出重定位](../../src/rosiwit_slam/src/algorithms/localization/ndt2d/ndt2d_localizer.cpp#L335) 比较相邻最终位姿，要求连续 3 帧位移小于 2 cm、角度小于 0.3° 等，[重定位期允许 1 m 修正，常态为 0.1 m](../../src/rosiwit_slam/include/algorithms/localization/ndt2d/ndt2d_localizer.h#L46)。以 0.35 m/s、10 Hz 匀速进梯，理想帧间位移 3.5 cm，即使完全跟准也不满足退出条件。[匹配拒绝](../../src/rosiwit_slam/src/algorithms/localization/ndt2d/ndt2d_localizer.cpp#L299) 还会提前返回，未打断稳定计数。

**建议**　用估计相对同期里程计预测的修正量 `dxy/dyaw_corr`、有效覆盖和方向可观测性判断收敛。对失败和长间隔清计数，设搜索期上限。补测播种后立即匀速前进、倒车以及“两好、一坏、一好”。

### E09 · 电梯内 NDT 局部高分可被当作全局强锚

[NDT](../../src/rosiwit_slam/src/algorithms/localization/ndt2d/ndt2d_localizer.cpp#L264) 用落入有效格的点作分母，另有[命中比例和修正门](../../src/rosiwit_slam/src/algorithms/localization/ndt2d/ndt2d_localizer.cpp#L296)，但[主簇权重固定为 1](../../src/rosiwit_slam/src/algorithms/localization/ndt2d/ndt2d_localizer.cpp#L365)，无法表达多个相似姿态。[电梯窗口](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/amcl_step.cpp#L526) 跳过解释度和簇权重阈值，3D 弱时还跳过健康模式的偏差确认。[强锚判定](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L5488) 主要依据协方差。近方形轿厢中局部解很尖锐，仍可能有多个朝向解释同一批点。

**建议**　区分“可用于局部跟踪”和“可用于楼层重锚”。后者需验证门框或厅外静态结构、射线穿墙率、候选峰差、轮速和陀螺仪增量一致性。低解释度时保留相对传播并增加不确定度。用方舱、开关门、人群遮挡、门外地图缺墙测试，禁止仅凭小协方差放行大跳。

### E10 · 现有 2D 主模式有启动和退出两种等待环

仅适用于 `amcl_primary`，也约束后续 NDT 主模式设计。

- **启动**　[开启时立即切主输出](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L2032)，ROS 又[要求重新播种](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/amcl_step.cpp#L180)。没有换图种子时，[播种前](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/amcl_step.cpp#L363)必须看到开门控后的新发布位姿，5 s 超时判断位于该检查之后。若没有新鲜 2D 和在途 3D 输出，核心[置快照无效](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L1989)，[发布侧](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/pose_publisher.cpp#L150)无法刷新播种时间，双方可能一直等待。
- **退出**　[ROS 对主模式固定视为 3D 不健康](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/amcl_step.cpp#L167)，交接默认 3 s 到期后停止投递。核心却需要[新鲜 2D 与 3D 连续 15 帧一致](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L5374)才退出。若门外 3D 恢复耗时更长，且无其他绝对源，2D 过期后每帧都会清计数并返回 INIT。
- **验收**　进梯前保存可用种子并预热，确认 2D 就绪后再切主输出。模拟启动无缓存、出梯第 4 s 才恢复 3D、2D 途中断流，要求有独立的 3D 重新捕获路径。交接成功由核心明确确认，不能靠固定超时推断成功。

## 三、建议在轿厢内保持相对定位，出梯后再锚定目标层

**让运动估计始终连续，楼层坐标只在有依据时发布为有效。** 两层地图原点不同，切换后的全局数值可以改变。连续性应检查同一坐标系下的运动以及转换后的残差。建议分离“扫描来源、匹配算法、当前主输出”三项配置，先复用现有 2D NDT 和轮速/IMU，再评估增加物理 2D 雷达输入。

| 阶段 | 主定位与切换条件 | 异常处理 |
| --- | --- | --- |
| 进梯准备 | 3D 主导，保留最近可信位姿与同期 odom。预热 NDT，核对 2D 和 3D 的平移、航向及连续有效时长。提前读入目标层地图 | 2D 未就绪时维持可用 3D。两者均弱则显式降级 |
| 穿门进舱 | 轮速与陀螺仪传播平面运动，逐步增加稳定侧墙、后墙、门框的 2D 权重。门扇、乘客和门外动态点降权 | 同一雷达生成的 2D/3D 误差相关，避免当作两份独立强证据。两侧冲突时优先检查运动一致性 |
| 乘梯与换层 | 在轿厢局部坐标系跟踪 X、Y、yaw。优先使用标定舱体或进舱后冻结的局部轮廓，静止时结合轮速和陀螺仪判静。升降不参与平面位移积分 | 暂停楼层地图重锚、全局搜索结果采纳、会话子图及自更新写入。只在不确定度和时间预算内短时推算 |
| 到层开门与出舱 | 确认目标楼层、地图版本、舱门朝向后转换初值。2D 继续输出，3D 对目标层纯工作图独立匹配，要求厅外结构提供证据 | 若只有舱内对称墙面，继续局部定位。目标层未确认或观测超时，上报全局定位不可用，请求导航等待 |
| 3D 接管 | 用同一时刻、同一 base 坐标比较平面距离和 yaw，另检高度与倾角。连续满足覆盖、内点、位姿一致性和有效时长后，同步重置融合器、运动先验和输出缓存 | 交接失败保留有界相对跟踪，支持 3D 独立重新捕获，超预算后停止授权依赖全局位姿的导航。稳定后再恢复写图 |

**跨层坐标约定**　设 `T_A_B` 把 B 系坐标变换到 A 系。每个楼层、梯号和开门侧分别保存 `T_mapF_cabin`。进梯时由可信位姿计算 `T_cabin_base = inverse(T_mapA_cabin) × T_mapA_base`，之后在舱内更新它。到 B 层时使用 `T_mapB_base = T_mapB_cabin × T_cabin_base`。若只建立了临时局部图，须已知它与目标层轿厢的变换，或由应用提供可信的新图初值。单靠相似轿厢的几何不能识别楼层。

**现有接入点**　[楼层状态回调](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/subscribers.cpp#L319)只记录诊断。先核对应用协议，再结合状态有效期、目标层 ID、到层信号和地图加载结果驱动转换。当前 [overlay 写入](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L6872) 和 [会话子图写入](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L7393) 有质量门，但 NDT 辅助路径没有统一的乘梯禁写条件。建议统一管理并使跨阶段的后台任务失效。若有独立低位 `/scan`，同包对比其三面墙覆盖率和虚拟扫描，按实测决定主传感器。

## 四、交接与回归验收

1. **先修状态与数据隔离**　E01～E03、E07、E10。扩展 [电梯状态机测试](../../src/rosiwit_slam/test/test_elevator_gate.cpp#L179)，增加 ROS 到核心的集成测试，记录每帧的阶段、地图 ID、种子来源、2D 采纳结果和提前返回原因。
2. **再统一融合和发布**　E04～E06。覆盖同一时刻的 10 Hz 帧输出与 50 Hz 预测、平移与航向延迟、3D 连续拒绝、单轴大误差。对齐到同一时刻和坐标系再计算差异。
3. **最后校准观测质量**　E08～E09。扩展 [NDT 测试](../../src/rosiwit_slam/test/test_ndt2d_localizer.cpp#L132)。现有稳定性测试先使用静态扫描，需要增加移动播种、断续观测和对称错峰。保持同一输入，对比现有模式、修复后的 NDT 辅助、轿厢相对定位三组。

**回放最小数据**　原始 3D 点云、可用的 `/scan`、轮速、IMU、TF、乘梯开关与楼层状态、切图请求和初值、两层地图版本、核心状态、帧输出及高频位姿。补录 2D 匹配前后位姿、评分、命中率、解释度、协方差、时间差、3D 工作图分数及实际接管时间。

**验收硬条件**　旧图结果进入新图、未确认楼层被标为全局有效、乘梯段污染楼层地图、无证据永久等待四项均应为零。分别统计相对位姿最大断流时间、静止漂移、过门平移和航向跳变、目标层重捕获时间、误接管次数。具体误差与等待上限需结合导航容差和录包标定。

<a id="continuous-track"></a>

## 五、优先验证用同一条局部轨迹完成进出梯

**建议先做双侧墙和后墙的几何约束，保留 NDT 做对照。** 第三节划分了运行阶段，这里给出具体实现。机器人穿门过程中始终沿同一条局部轨迹运动。进梯、乘梯和出梯只改变哪些观测可以纠偏，切图只改变局部轨迹如何投到楼层地图。这样即使 3D 恢复较慢，也可以独立验证机器人相对门槛的位置和朝向。

### 1. 从进梯前开始维护一条连续的平面轨迹

- 在准备点建立局部坐标系 L，保留时间戳、机器人在 L 中的 X、Y、yaw、陀螺零偏和协方差。用[轮速增量](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/subscribers.cpp#L265)和陀螺绕重力轴的角速度传播。复用[现有轮速融合配置](../../ros1_ws/src/rosiwit_slam_ros1/config/default.yaml#L466)前先核对实际输入，底盘里程计若已融合 IMU，避免把同一角速度当成独立证据重复加权。
- 让 L 的更新与发布独立于楼层地图装卸、3D 匹配成败和核心重新设位。按传感器时间保留短历史，延迟观测在对应时刻纠偏，随后重放增量。检测里程计复位和时钟倒退，跨断点不积分。
- 每帧只发布一份局部估计。楼层位姿由 `T_map_base(t) = T_map_L × T_L_base(t)` 得到。在同一楼层只更新可信的对齐量，切换楼层时使用第三节的轿厢变换计算新的 `T_map_L`，禁止跨两张地图插值。3D 匹配候选不直接覆盖局部轨迹。

### 2. 用轿厢结构约束真正可测的方向

首选用已有[物理 2D 扫描订阅](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/assembly.cpp#L376)做对照，复用[倾斜安装外参和投影](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/subscribers.cpp#L61)。现场需确认扫描高度能看到实际舱壁，排除镜面、裙边和乘客腿部。对照组使用现有 3D 压平扫描。两种来源按有效墙长、法向稳定性和遮挡实测选用。

| 可见结构 | 允许修正 | 需要保留的不确定度 |
| --- | --- | --- |
| 左右平行墙，身份明确 | 用左右距离差估计横向偏移，用直线方向修正 yaw。两侧距离之和应与标定舱宽一致 | 沿进出方向的位移靠轮速传播 |
| 单侧长墙 | 关联可靠时只更新墙法向距离和方向。舱壁身份不确定时仅用方向 | 沿墙位置和左右归属 |
| 侧墙加固定后墙或可信门框 | 两组不平行约束可更新平面位置和航向 | 门扇运动、遮挡造成的异常点不进入估计 |
| 人群遮挡、无稳定墙 | 短时使用轮速与陀螺，确认相对轿厢静止时才加入零速约束 | 协方差随传播增大。达到任务误差预算后请求停车等待 |

按梯号标定净宽、深度、门侧和门框位置。对扫描按角度连续性分段，用鲁棒拟合提取直线，依据预测位置、方向、可见长度和多帧一致性做关联。每条已关联直线只提供法向距离和方向观测。平行墙不能约束纵向，禁止用小协方差强行补齐。直通双开门轿厢须按当前开门侧选择固定结构，不能把活动门或对侧开口当后墙。近方形轿厢用进梯航向先验和门侧信息排除 90°、180° 错解。

### 3. 到层后先验证出口，再恢复全局导航

- 用楼层信号、梯号和开门侧选择目标层变换。没有可靠目标层身份时，即使舱内匹配满分也不能确认楼层。若允许改造环境，可在每层厅外布置可区分、已标定的反光标记组合，作为独立复核。安装在轿厢内的标记只能帮助估计相对位姿。
- 出梯阶段将舱内点与厅外点分开评分。3D 接管需有目标层门外的静态证据，持续与同一时刻的局部轨迹一致。只看到舱壁时不累计接管证据。若必须先移动才能看见厅外，只有导航已支持局部坐标、已确认到层和开门、且避障与净空检查通过时，才允许受限的局部出梯动作。否则保持等待。
- 明确区分局部定位有效、楼层定位有效和允许全局导航三个状态。现有导航若只消费 `map` 位姿，需要同步调整接口或在换层期间暂停全局任务，不能把局部坐标直接标为 `map`。

### 4. 先修 TF 时间一致性，再判断是否需要更换匹配器

[当前发布路径](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/pose_publisher.cpp#L513)用最新可取的 odom TF 组合当前预测或上一帧位姿，最后[用当前时间发布](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/pose_publisher.cpp#L558)。两路时间不同时会产生虚假校正。以 0.4 m/s 和 20°/s 运动为例，相差 150 ms 对应 6 cm 和 3°，足以影响门边对齐。该数值是算例，现场延迟需测量。

使用同一时刻的 `T_map_odom(t) = T_map_base(t) × inverse(T_odom_base(t))`。只保留一个 TF 发布者。若底盘已发布 `odom → base_footprint`，局部轨迹先作为带时戳的话题输出，避免给同一子坐标系再加父节点。[现有无校正时的单位变换](../../ros1_ws/src/rosiwit_slam_ros1/src/interface/pose_publisher.cpp#L578)只代表占位，不能用于证明楼层定位有效。

### 5. 最小验证与选型

先只计算和记录，不控制车辆或修改现有 TF。对同一组空舱、有人、门扇运动、倒车、切图延迟和轮滑数据同时跑三组。A 为修复时间对齐后的现有 NDT，B 为连续轮速与陀螺轨迹，C 为 B 加舱壁约束。用独立测量的门框、停靠点或外部参考核对穿门横向误差、偏航、舱内静止漂移、最长断流和出梯误接管。不能用参与拟合的同一片墙给算法自评分。

**按门宽制定验收标准。** 直线对中穿门时可用保守近似 `|横向偏差| + 车长/2 × |sin(偏航差)| + 估计误差余量 + 控制跟踪余量 < (门净宽 − 车宽)/2`。基准点取车体中心，偏置底盘需换算到实际包络。实际放行还需检查全路径扫掠轮廓、动态门宽和障碍物。B 若已满足误差预算且未失效，可先部署简化方案。C 若明显改善轮滑和长时间等待时的误差，再加入墙面约束。若主要问题是楼层或开门侧认错，优先完善楼层识别与厅外复核。
