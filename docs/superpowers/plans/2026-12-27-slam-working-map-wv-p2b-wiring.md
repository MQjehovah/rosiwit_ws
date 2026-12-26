# 定位工作图证据链：P2 后半（接线）计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans（本会话内实施）。Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 把 P2 前半的四个模块接进运行路径，修掉 W01～W07：同一扫描只记一次，被挡住的结构不扣分，连续可见的新面能进工作图，结果不随处理顺序和帧率变化。

**Spec:** `docs/superpowers/specs/2026-12-26-slam-working-map-wv-design.md`（第 2 节 W01～W07、第 5.2 节、第 5.5 节、第 5.8 节、第 6 节）；
任务书 `docs/dev/slam-working-map-wv-implementation.md` 第 4 节、第 6 节 D4～D6、第 7.1 节 T08～T11；
前半计划 `docs/superpowers/plans/2026-12-26-slam-working-map-wv-p2a-offline.md`（模块接口）。

**工作方式（用户 2026-12-27 要求）:** 代码和测试一口气写完，中间不跑测试；整批写完后构建一次、跑一次相关测试，失败集中修；全量回归与评审放后台，与写下一批并行。提交仍按任务分开，提交前不单独跑测试。

## 这一批会改变的行为（一直生效，无开关；设计决议 5.2）

- 同一扫描只记一次：实时写入与子图结算共用观测身份。
- 按方向遮挡的结构不扣分；只有可靠的束才出自由证据。
- 连续可见跨 3 个合格视角的新面入账，第 3 次只给一次首票；原地闪烁不加票。
- 单位内先聚合后结算，结果不依赖处理顺序。
- 视角号在采集时生成；重锚、历史帧出队不推进视角。
- 回滚观察窗内不提交长期修改。

## Global Constraints

- 沿用前半计划的全部约束（解耦规则、命名数值、提交规则、本地 `master`）。
- 公式只在前半的四个模块里；维护器只做找候选、调模块、把净结果写进账本；流水线只做接线。
- `localization_pipeline.cpp` 和 `overlay_map_maintainer.cpp` 里不出现新的距离公式、不出现 255 / 128 / 64 的 W 运算、不出现 PCD 字段名。
- 新增 YAML 键只有一个：旧即时升格的兼容开关（默认关）。键名 `legacy_match_w_min_zero_immediate`。
- 既有用例不放宽断言、不删除：与射线绑定的用例改成显式提供光束表驱动同一场景，期望值不变；任务书点名的三个旧测试按新规则改写，并在用例注释里写明新旧差异与原因。
- 定位跟踪的输入点云（抽稀后的 `LidarFrame::cloud`）一个点都不变。光束表只给写图用。

## 任务（按依赖顺序；全部写完后统一测试）

### Task 1: 光束表接入输入路径

- Modify: `ros1_ws/src/rosiwit_slam_ros1/src/engine/cloud_utils.cpp`、`cloud_convert.h`、`input_pipeline.cpp:195-216`
- Modify: `ros2_ws/src/rosiwit_slam_ros2/src/ros_interface/ros_utils.cpp`、`ros_utils.h`、`slam_node.cpp:741-768`
- Modify: `src/rosiwit_slam/include/slam_core/slam_types.h:49-56`（`LidarFrame` 加 `std::shared_ptr<const BeamTable> beams;`）
- Modify: `src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp`（`deskewScan` 拆出可复用的插值模型；写图路径把束变换到帧末车体系；高度带外的束标成 `kBeamFiltered`）
- Test: `ros1_ws/src/rosiwit_slam_ros1/test/test_beam_extract.cpp`（新）、ROS2 `test/test_beam_extract.cpp`（新）、`src/rosiwit_slam/test/test_slam_pipeline.cpp`

要点：
- 两侧接口层在调抽稀之前，从消息里读全部点的 `x,y,z,ring,时间` 进 `std::vector<RawPoint>`，调核心的 `buildBeamTable`，结果挂到 `f.beams`。`removed_by_filter` 用与各自过滤完全相同的判据（量程；自车盒）。ROS1 读 `ring`（UINT16 / UINT8），没有就给 `kNoRing`。
- `SlamAlgorithm::applySelfFilter` 与 ROS2 `SlamNode::applySelfFilter` 里的盒判定抽成一个纯谓词，过滤和建表共用。
- 核心：`struct DeskewModel { bool valid; double span_ms; Quaterniond qf, q1; Vector3d tf, te; }`，`bool buildDeskewModel(const LidarFrame&, const PoseStamped& end_pose, DeskewModel&)`，`PointType deskewPoint(const DeskewModel&, const PointType&)`；`deskewScan` 改用它们，行为逐点不变。`BeamPoseAt` 用同一个模型：`T(alpha) = T_body_lidar · (q1⁻¹(qt·p + tt − te))`，`qt = qf.slerp(alpha, q1)`，`tt = (1−alpha)·tf + alpha·te`。模型无效（没有去畸变）时 `T(alpha) = T_body_lidar`。
- 端点（车体系）落在高度带 `(match_z_min, match_z_max)` 之外的束加 `kBeamFiltered`，同时去掉 `kBeamValid`、`kBeamCarve`。
- 测试：ROS1 / ROS2 各一组，手拼 `PointCloud2`（含 `ring`、`timestamp`）→ 表的内容与标志；核心：给定 `LidarFrame.beams` 与位姿，`BeamRays` 的光心、方向、范围；高度带外的束被作废；跟踪用的点云不变。

### Task 2: 观测身份贯穿全链

- Modify: `src/rosiwit_slam/include/algorithms/localization/maintainer/map_update_worker.h:37-51`（`Job` 加 `obs_ledger::ObservationRef obs; std::shared_ptr<const BeamRays> rays;`；`MapUpdateWorker` 加丢弃回调 `set_drop_hook(std::function<void(const Job&)>)`，`submit` 挤掉任务和 `flush` 清队列时调用）
- Modify: `src/rosiwit_slam/include/algorithms/localization/local_map/session_map.h:111-116`、`session_map.cpp:137-223`（`EpKf` 加 `ObservationRef obs; bool trusted; std::shared_ptr<const BeamRays> rays;`；`update()` 多收这三个参数）
- Modify: `localization_pipeline.cpp`：`onLidar` 里算完 `out_pose` 后分配身份与单位；`submitMapUpdate`；`settleSubmap:4537-4591`；子图登记（1 Hz 块 7731-7735）；`resetMapTrackingState:2346-2404`；重锚与回滚处对视角跟踪器 `rebase`
- Modify: `localization_pipeline.h`（成员：扫描序号、会话号、`ViewTracker`、`UnitClock`）
- Test: `test_map_update_worker.cpp`、`test_session_map.cpp`、`test_slam_pipeline.cpp`

要点：
- 身份：`(m_map_gen, m_session_id, 0, ++m_scan_seq)`；会话号在流水线构造时取一个进程内递增的值；换图时 `m_scan_seq` 不归零。
- 单位：`persistency_unit` 是 view 时用 `ViewTracker`（阈值取 `view_min_trans`、`view_min_rot_deg`），frame / session / day 用 `unitFor` 与 `UnitClock`。都在跟踪线程上、按采集顺序调用。
- 可信标记 = 这一帧的写图门 `wg_pass`。关键帧记下它。
- 结算任务带上关键帧自己的 `obs`、`rays`，不带当前时间，也不重新生成单位。
- 世界系被整体修正的三处（重锚修正、回滚、子图刚性小修正）之后调用 `m_view_tracker.rebase`。

### Task 3: 维护器单一入口与去重

- Modify: `src/rosiwit_slam/include/slam_core/i_map_maintainer.h`、`overlay_map_maintainer.h/.cpp`、`localization_pipeline.cpp:1819-1869`（`onMapUpdateJob`）
- Produces: `virtual obs_ledger::SubmitResult submitObservation(const obs_ledger::ObservationRef&, const CloudType::Ptr& scan_body, const BeamRays* rays, const MatchResult* match)`；`virtual void resetObservationLedger(uint64_t map_generation, uint32_t session_id)`（在 `setBaseMap` 里调用）
- Test: `test_overlay_map_maintainer.cpp`

要点：
- `onLocalized(pose, scan, match, confident)` 与 `mergeChunk(pose, world)` 保留为薄封装，供旧调用方和既有用例使用：内部生成一个一次性的身份（序号自增）、单位由维护器自己的视角跟踪器按这个位姿给出。流水线不再调用它们，改调 `submitObservation`。
- `submitObservation`：先 `ledger.submit(obs)`；不是 `Accepted` 就返回（重复、作废、过期）。之后只处理一次，结束时 `noteAggregated` / `noteCommitted`。
- 结算路径不再自动传可信：`obs.trusted` 由采集时决定。
- 流水线把队列的丢弃回调接到维护器：`ledger.noteDropped(obs.id)`，并把该观测的单位标成不完整。

### Task 4: 射线分类与按单位结算替换旧路径

- Modify: `overlay_map_maintainer.cpp`：`observeHits:603-703`、`rayCarve:230-287`、`applyFreeVotes:446-477`、`beginObservationLocked:706-748`、`voteHit:414-429`、`onLocalizedLocked:750-789`、`mergeChunkLocked:1078-1090`
- Produces: 维护器内部 `classifyObservation(unit, scan_body, rays)`、`sealUnit(unit)`、`sealDueUnits()`
- Test: `test_overlay_map_maintainer.cpp`（射线相关的既有用例改成带光束表）

要点：
- 有束时：每束光沿维护器的体素网格做一次 DDA，收集横距 `<= 0.30 m + 体素对角线` 的活着的账本体素，取代表点，调 `ray_surface::classifyBeam`，结果逐条 `aggregator_.add(unit, surface, rel, origin)`。命中与穿透都来自这一次分类。
- 没有束时：只走命中（保留现有 `observeHits` 的端点关联），不出自由证据。
- 单位的关闭：出现更新的单位且台账水位不小于它的最大序号时关闭；或距它最后一次观测超过 `60 s`（命名常量，与队列容量和结算周期无关）。关闭时 `seal`，把每条 `UnitResult` 写进账本：`Hit` 走 `applyHit`，`Free` 走 `applyFree`，到 0 判死。每条结果只应用一次。
- 每个表面的独立视角判据用 `unitIsIndependent`（基线 2 m 或视线方向差 15°），不独立的结果不重复计。
- `m_frame` 只留作处理计数（清理节奏），不再参与计票。
- 既有的 49 个维护器用例：与射线绑定的（`OverlayWEvidence.*` 等）改成在喂扫描的同时喂一份由同一批端点生成的 `BeamRays`（光心在传感器位姿，端点就是扫描点），期望值不变。

### Task 5: 新面入账与活点索引

- Modify: `overlay_map_maintainer.cpp`：`collectNovel:824-940`、`ensureBaseIndex:791-815`、`killVoxelLocked:479-514`、`addPoint:152-228`、`compactCells:535-568`
- Test: `test_overlay_map_maintainer.cpp`（`OverlayNovelStructure.*`）

要点：
- 候选按“合格视角集合”计数：同一个单位的多次出现算一次；单位对该候选不独立（`unitIsIndependent`）也不算。集合大小达到 `persist_hits`（出厂 3）时入账，只给一次首票；之前的出现不补投。
- 端点与活着的代表点的距离在 `(0.30, delta_min]` 时进替换候选（只记录，旧面还活着就不入账）；`<= 0.30` 走关联；`> delta_min` 是普通新增。
- 候选查询只用活着的点：判死的点从关联索引里去掉。关联索引每次结算后按需重建有变化的分块（首版：整棵重建，放在 `reclaim` 的空闲钩子里）。
- 入账的新点领取一个新的表面代号（账本条目内自增的 `uint64`）；判死点再现不继承旧的 W。
- 可靠的穿透取消未确认的同面候选；遮挡不算失败。

### Task 6: 回滚不污染

- Modify: `localization_pipeline.cpp`（重锚 6230-6330、`settleSubmap`、`onMapUpdateJob`）、`overlay_map_maintainer.*`
- Produces: `virtual void holdCommits(bool on)`、`virtual void discardHeld(const UnitKey& before)`（命名在实施时定）
- Test: `test_slam_pipeline.cpp`（新增结算、回滚、切图各一组）

要点：
- 重锚修正生效、回滚快照有效期间：维护器只聚合不提交；快照按现有规则提交（15 s 无矛盾）时把聚合的结果提交；回滚时丢弃。
- `settleSubmap` 不再无条件 `clearReanchorRollback()`；回滚快照有效期间不结算。
- 不可信的关键帧（采集时没过写图门、桥接期间登记的）提交数为 0。
- 换图：台账与聚合器清空，旧代号的任务照旧被丢。

### Task 7: `match_w_min = 0` 的新语义与兼容开关

- Modify: `overlay_map_maintainer.cpp`（`promoteIfConfirmedLocked`、`setBaseMap` 里的 `promoted` 初值）、`localization_stage_types.h`（`MaintainerConfig` 加 `bool legacy_match_w_min_zero_immediate = false`）、`localization_pipeline.cpp:652-708`（读键）、`ros1_ws/src/rosiwit_slam_ros1/config/default.yaml`
- Test: `test_overlay_map_maintainer.cpp`（`MatchWMinZeroKeepsImmediateCommit` 改写为新语义，另加一条开关打开时保留旧行为）

要点：
- `match_w_min = 0`：只关闭新点的附加门，保留 `64/255` 的基础门，在线与重启后一致。
- 开关打开且 `match_w_min = 0`：旧行为（入账即进匹配目标）。

### Task 8: 三个旧测试的改写

- `OverlayNovelStructure.VotesPerViewNotPerFrame` → `NewSurfaceNeedsThreeQualifyingViews`：连续可见跨 3 个合格视角入账；原地闪烁不增加票。
- `OverlayWUnits.SettledKeyframesAdvanceViewAndFrameVotes` → `SettledKeyframesDoNotAdvanceViews`：带采集时单位的关键帧，结算多少次都不推进视角，同一单位只记一次。
- `OverlayPromotion.MatchWMinZeroKeepsImmediateCommit` → 见 Task 7。
每条用例的注释写明旧行为、新行为和原因（任务书 7.1）。

### Task 9: 统一测试、回归与文档

- 一次性构建并运行相关目标：`test_overlay_map_maintainer test_map_update_worker test_session_map test_slam_pipeline test_lidar_beams test_ray_surface test_view_voting test_unit_settlement test_observation_ledger test_working_map_io test_map_model test_w_channel`；失败集中修。
- 后台：核心全量、ROS1（melodic，含接口层新测试）、ROS2 编译与测试；与 P3 的写作并行。
- `docs/dev/slam-working-map-wv-upgrade.md` 补 P2 一节：W01～W07 的落点、T08～T11 的状态、兼容开关、回退方式（还原提交，工作图格式不变）。

## Review Focus

1. 输入没有光束表（旧调用方、没带 `ring` 的雷达）。期望：只支持命中，不出自由证据，不崩。→ Task 4 `OverlayWEvidence.HitOnlyWhenNoBeams`
2. 最近回波被自车遮罩删掉。期望：这束光什么都不做，后面的远点不顶替。→ Task 1 `BeamExtract.SelfFilteredFirstReturnIsFiltered`
3. 采集时没过写图门的帧，关键帧日后被结算。期望：提交数为 0，日志有原因。→ Task 6 `SubmapSettlement.UntrustedKeyframeCommitsNothing`
4. 回滚之后才到达的结算任务。期望：不改变工作图的 W 与几何。→ Task 6 `SubmapSettlement.RollbackDiscardsHeldEvidence`
5. 换图之后晚到的旧图任务。期望：按旧代号丢弃，不进新台账。→ Task 6 `SubmapSettlement.StaleGenerationJobIsVoid`
