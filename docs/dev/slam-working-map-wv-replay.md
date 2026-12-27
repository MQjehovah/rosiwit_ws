# 工作图 W / V 升级：实车回放说明

对应任务书 [slam-working-map-wv-implementation.md](slam-working-map-wv-implementation.md) 第 7.3 节。本文只讲**怎么跑、采什么、按什么线判**；行为与配置见 [升级说明](slam-working-map-wv-upgrade.md)。到本文为止，代码、单元与集成测试（合成数据）已完成，**实车回放一项都没有执行**——在回放通过之前新写门保持关闭，也不宣称已解决 40% 以上变化场景。

## 1. 回放要回答的四个问题

| 问题 | 用什么回答 | 对应任务书条目 |
| --- | --- | --- |
| 归一化之后决策与旧算法等价吗 | 同一输入跑旧版本与 P1：每单位 W、目标点集、门控原因、保存重载结果逐项比对 | P1 完成条件、T01～T05 |
| 证据链的修复真的发生了吗 | 同一输入跑 P1 与 P2：遮挡误删、重复计票、跨图污染、错误段入账四类反例为 0 | P2 完成条件、T08～T11 |
| 变化学习的三档各是什么行为 | 同一输入跑 P2、`observe`、`apply`：`observe` 的生产结果等于 P2，`apply` 只在授权时提交 | P3 完成条件、T06、T07、T12、T13 |
| 大变化区能不能桥接、会不会错锁 | 变化区回放跑桥接开关打开（新写门关）；再做一次货架错位注入 | P4 完成条件、T14、T15 |
| 设备上跑得动吗 | 每组都采跟踪 / 后台线程耗时、内存、丢弃与保存耗时 | 7.3 节性能目标 |

## 2. 准备

### 2.1 数据

- 一段（或几段）现场 rosbag：雷达、IMU、里程计话题与现场配置一致，**原速**回放；至少要有一段经过已知的变化区（堆货、搬走的货架、临时遮挡），最好带一次跨区行驶与一次重启。
- 真值：独立测量（反光板、全站仪、卷尺量的几个固定点），至少覆盖变化区的入口与出口。没有真值时只能比“一致不一致”，不能比“对不对”。
- 生产地图目录的**副本**：每组从同一份副本开始，绝不指向生产目录（`slam_flight` 与工作图保存都写在运行目录里）。

### 2.2 二进制与配置

| 组 | 代码 | 关键配置 | 目的 |
| --- | --- | --- | --- |
| 旧版本 | 任务书基线 `462ea4bc`（或现场在跑的版本） | 现场配置 | 对照 |
| P1 | `8766ae24`（P1 的最后一个提交） | `maintainer.weight_scale: unit`，`volatility_mode: off`（代码默认） | 等价迁移 |
| P2 | `cedd8450` | 同上 | 证据链 |
| observe | 本批（`git log` 最新） | `volatility_mode: observe`（出厂） | 旁算 |
| apply | 本批 | `volatility_mode: apply` | 提交 |
| 桥接 | 本批 | `localization.bridge.enabled: true`，`new_write_gate: false` | P4 第一遍 |
| 桥接 + 注入 | 本批 | 同上，加第 5 节的错位注入 | P4 故障注入 |
| 遮挡过滤 | 本批 | 与桥接组相同，仅开 `bridge.beam_visibility`，使用 FastGICP 和最近回波表 | 记录屏蔽点数、匹配耗时及独立评分 |
| 累计运动对照 | 本批 | 与桥接组相同，仅开 `bridge.independent_motion`，保留原始轮速、IMU 和机体竖轴标定 | 复核打滑、断样、长段累积偏差 |

每组都要记录起始 U2 的锚点来源、W/V、`volatility_mode` 和其他开关。桥接组和错位注入组都通过后，再沿用同一份已学习且有可信锚点的地图，单独切换 `new_write_gate`。核对授权单元内外的命中、穿透、候选与重载结果。无学习锚时即使联合分为 1 也不能通过新写门。

**降级限制**：旧二进制读不了 U2 工作图（会把单位分数当低分旧点）。“旧版本”那一组要从 L0 / L1 的副本开始；本批各组从 U2 副本开始。用 `tools/wmap_diff.py` 认代、跨代比较。

### 2.3 每组都记下来的东西

bag 文件名与哈希、地图目录副本的哈希（回放前 / 后）、配置文件哈希、二进制的提交号、起停时间、设备型号与 CPU 负载。格式见第 6 节。

## 3. 跑一组

1. 从副本建运行目录：地图、`config.yaml`（现场覆盖文件，见升级说明 3.2）、空的工作图。
2. 起节点（按现场方式；开发机是 `roslaunch rosiwit_slam_ros1 legacy_dev.launch` 一类），把标准输出重定向到文件：节点的大部分诊断是标准输出行，不是 ROS 话题。
3. 设初始位姿，`rosbag play <bag>`（原速；不要 `--pause` 反复起停——访问划分按传感器时间，起停会制造假的“离开”）。
4. 结束后先等保存线程排空（日志里 `[working_map] save`），再停节点；复制运行目录（工作图、`/tmp/slam_flight`）。
5. 用 `scripts/map_quality_report.py` 与 `tools/wmap_diff.py` 比较回放前后的工作图；各组之间也比。
6. 重启一致性：同一组从同一份副本再跑一遍，两份结果的工作图用 `wmap_diff.py` 比较，应当只有时钟相关的差异。

## 4. 采什么、怎么看

### 4.1 标准输出里的诊断行

| 行 | 看什么 |
| --- | --- |
| `[quality]`（每秒） | `fitness`、`fitness_base`、`state`、`session_map`、`vol=… learned=… volatile=… conflict=… visits=open/closed tomb=…`、`q_sup=`、`stab_cov=`、`bridge=<阶段> err= unv= local_bad= global_bad= stable=` |
| `[maint] submit` / `[maint] settle` | 观测任务的投递数、入账数、按原因的拒绝计数（唯一入口）；结算时投递数与入账数分开 |
| `[write_gate] BLOCKED …` | 写图门为什么没放行（每 5 s 一行） |
| `[submap_state]`、`[bridge]`、`[session_map]` | 子图开合、桥接阶段与预算、临时层进入帧 |
| `[overlay] base voxels in w ledger: N (dead=…, ledger=…)` | 账本规模 |
| `[working_map] save` | 保存耗时、版本、成功 / 失败 / 重试 |
| `[FramePerf] n=100 ms p50/p90/max: wall=… cpu=… notrun=…`、`[quality] … solver_ms= eval_ms= mapupd_ms= mapupd_ema= mapupd_max= mapupd_drop=` | 跟踪线程与后台线程的耗时、丢弃 |

调试 JSON（`debugStatsJson`，话题名见 `pose_publisher`）有同一份数据的结构化版本，便于机器处理。

### 4.2 指定体素的逐项输出（任务书 7.3）

出厂关。在 `localization.maintainer.trace_voxel` 里写最多 16 个体素的世界坐标（`[[x, y, z], ...]`，也接受单个 `[x, y, z]`），标准输出里就会多出以 `[trace]` 开头的行：

| 行 | 什么时候 | 带什么 |
| --- | --- | --- |
| `kind=obs` | 每个被接受且受信的观测开头 | 观测身份 `obs=<地图代号>/<会话>/<传感器>/<扫描序号>@<采集时间>`、`trusted`、计票单位 `unit`、访问号（`visit` 已关闭访问数 + `block=x,y` 访问块） |
| `kind=rejected` | 观测被唯一入口拒绝时 | 观测身份、`trusted`、`reason`（duplicate / void_untrusted / void_beyond_watermark / void_stale_generation / late_sealed_unit） |
| `kind=evidence` | 追踪的体素收到一束光的证据 | 表面代号 `sid`、`label=HIT|FREE`、横距 `d`、投影 `s`、票强度 `ticks`、单位、扫描序号 |
| `kind=hit` / `kind=free` | 命中 / 穿透真正改了 W | `w=<前>-><后>`、`ticks`、落盘版本 `save=<前>-><后>`；穿透行另带 `reason=unit_complete|unit_incomplete` |
| `kind=new` | 追踪的位置长出新结构并入账 | 新表面代号、首票、`w=0.0000-><后>`、版本前后 |
| `kind=eligibility` | 追踪的体素匹配资格翻转 | `promoted=<前>-><后>`、`reason=promoted|demoted`、当时的 w / v |
| `kind=voxel` | 每个观测结束、每个追踪体素一行 | 这个体素在这一帧前后的 w / v / `state` / `promoted`，几何版本 `rev=<前>-><后>`、落盘版本 `save=<前>-><后>`；这一帧里判死的带 `reason=dead_after` |
| `target_applied` | 匹配目标换到新版本的那一帧（帧边界） | `rev=`（目标版本）、`joint=`、帧时间——按它对上“目标应用时刻” |

“保存版本”：`[working_map] save` 行带保存的版本号，按 `save=` 与它对上。有界：每次观测最多 64 行，超出的只记一条 `truncated`。

聚合层面仍看 `[maint] submit` / `[maint] settle` 的按原因计数；W / V / 状态的前后差仍可用 `tools/wmap_diff.py` 按体素对。

## 5. 验收线

### 5.1 确定性反例（任务书：全部为 0）

| 反例 | 怎么判 |
| --- | --- |
| 遮挡误删 | 货物挡住墙的那一段里，墙的 W 不变：`wmap_diff.py` 里墙上的体素在遮挡期没有 W 下降；`[maint]` 没有 FREE 入账落在被遮挡的墙上 |
| 重复计票 | `[maint] settle` 里每个观测 ID 只出现一次；`[quality]` 的 `visits`/计票数与独立视角数一致（同一视角里帧数再多也不加票） |
| 跨图污染 | 切图后，上一张图的工作图文件哈希不变；新图里 `wmap_diff` 没有上一张图的几何 |
| 错误段入账 | 桥接期间、回滚观察窗内 `novel_commits=0`，`[write_gate] BLOCKED` 持续；回到可信跟踪之后，桥接那一段没有新增的已提交结构 |

### 5.2 核对项（任务书 7.3）

新表面局部可见时间（`novel_votes` 开始到 `novel_commits` 的时长）、长期确认视角数（提交时的视角计数）、旧面退场距离（W 归零时离面的距离，结合轨迹）、易变解除时长（`apply` 下 `volatile=` 从高回到低的时长）、重启一致性（第 3 节第 6 步）。

### 5.3 性能（目标：原有 10 Hz、4 GB 设备）

从 `[FramePerf]` 取跟踪线程 P50 / P95 / P99，从 `[quality]` 取 `mapupd_max`、`mapupd_drop`，从 `[working_map] save` 取保存耗时；RSS 用 `ps -o rss` 每秒采一次（或 `/proc/<pid>/status` 的 `VmHWM`）。目标：**跟踪 P95 相对旧版本的增幅 ≤ 10%**。超预算先限制后台工作量（`lio_frontend_hz`、`min_kf_hits`、结算周期），不放宽证据门控。

### 5.4 桥接两组

**桥接（T14 第一例）**：进入变化区后 `[bridge]` 应依次出现 `stage=prepare`、`stage=local_bridging`；期间 `stable=1`、`margin ≥ 0.10`（或覆盖很低时相对量）、`global_bad` 不涨；出变化区后回到 `trusted`。判据用真值：出口位姿误差在预算内（`err=` 的估计值要 ≥ 实际误差）；出不了变化区（`isolated reason=…`）要记下原因。合成帧上这套流程的用例是 `BridgeEndToEndSwitchOnKeepsTrackingThroughOcclusion`，实车要看的是 `stable=` 的通过率与 `alias=` 找到的周期数。

**桥接 + 注入（T14 第二例）**：人工注入一排货架的恒定错位——在进入变化区前把初始位姿沿货架行平移一个柱距（`/initpose` 或 `setInitPose`），让子图按错位姿注册、联合分数接近 1.0。期望：`[bridge]` 的 `stable=0`（`alias≥1`、`margin` 接近 0）、`cand=0`、`unv=` 一直涨，到 `6.7 m`（或配置的上限）时 `isolated reason=over_budget`；这一段没有写入（`novel_commits=0`，工作图版本不变）；回锚之后 W / V 与进入前相同。

**探测异常复核**可先运行 `BridgeProbeAgeAndFloorAreHonoured`、`ProbeIsConsumedOnceAndFrozenTimeDoesNotHideMotion` 和 `StaleBaseProbeIsUnknown`，覆盖探测过期、跨段、重复计数及时间冻结。再用 `NewWriteGateWritesDuringBridgingWithProvenAnchors` 检查纠偏超时隔离。以上是离线确定性测试。没有面向运行中设备的故障注入开关，现场回放另记探测时间、序号与隔离原因。

## 6. 记录表（每组一行）

| 组 | 提交 | bag 哈希 | 地图前 / 后哈希 | 配置哈希 | 跟踪 P50 / P95 / P99 (ms) | RSS 峰值 (MB) | `mapupd_drop` | 保存耗时 (s) | 出口位姿误差 (m / °) | 反例 4 项 | 备注 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 旧版本 | | | | | | | | | | | |
| P1 | | | | | | | | | | | |
| P2 | | | | | | | | | | | |
| observe | | | | | | | | | | | |
| apply | | | | | | | | | | | |
| 桥接 | | | | | | | | | | | |
| 桥接 + 注入 | | | | | | | | | | | |

## 7. 回放通过之后

- 新写门单独再开一组（`new_write_gate: true`）验证放行与入账，通过了才在出厂配置里考虑打开。
- 把本文件的“未执行”改成实际结论，写回升级说明对应小节。
- 学习半径、半衰期、进 / 出门限、预算三个数按回放标定（现值都是任务书建议值或首版取值）。
