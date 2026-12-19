# 地图管理与自更新：统一模型重构设计（2026-12-01）

状态：**草案，待评审**（未动代码）
对象：`src/rosiwit_slam`（核心）＋ `ros1_ws/src/rosiwit_slam_ros1`（接口层）
背景文档：`docs/archive/details/localization/2026-12-01-localization-optimization-review.md`（现状测绘＋性能分档）

---

## 1. 为什么必须做这次统一

不是"代码不好看"，是**同一个事实被存了四份、被四处改、被四种判据触发**，直接产生了现场故障：

| 已发生的故障 | 直接原因 | 结构原因 |
|---|---|---|
| AO7 跑 21 h，底图一个体素没变（`cells=0 / dead_base=0 / model.pts==base_pts`） | 子图只在"关键帧走出覆盖区"才结算 | 结算时机散落在两个不相干的地方（`onLidar` 里的 `popLeavingKfs` 计数 + 我这次新加的锚定 flush），没有统一入口 |
| `map.overlay.pcd` 4 天没被重写（11-27 02:26 → 12-01 13:50） | `changed` 只看 `revision()`，它只在增删点时变 | 版本号是"给目标缓存用"的，被顺手拿来当"要不要落盘"，两种语义挤在一个计数器上；w 的变化无号可依 |
| 11-30 fit 1.000→0.690（定位看起来"突然变差"） | `radius 60→20`、`max_keyframes 24→96` 被整份覆盖进 `default.yaml` | 参数没有分层，也没有"这属于哪一层"的表达 |
| 每小时整点丢位姿（已修，`cbdd7fa`） | 快照 + 标注 + 降采样 + 写盘全在跟踪线程 | 落盘是"另一个模块的事"，却嵌在跟踪路径里，只能靠分片 hack 打补丁 |
| 内存 1.6~1.8 GB（259 万点） | 同一批点存了 3 份 | 模型层没有唯一真源：`MapModel`(118.7 MB) + 账本 `unordered_map`(128.6 MB) + `m_base`(118.7 MB) + provider 兜底关键帧(39.1 MB) |

一句话：**算法没问题，所有权有问题。** 每个功能都"顺手自己存一份、自己判一次、自己写一次盘"，于是每加一个需求就多一个补丁。

## 2. 目标 / 非目标 / 反目标

**目标**
1. **一个模型**：内存里同一批点只存在一份；w 只有一处可写。
2. **一条写入通道**：所有地图修改经同一个队列、同一个线程、同一把锁。
3. **一个版本源**：几何 / 权重 / 落盘三类变化各有语义版本，消费者各取所需，不再复用别人的计数器。
4. **一个结算入口**：`settle(reason)`，reason 覆盖 走出覆盖 / 锚定静置 / 会话结束 / 切图 / 手动。
5. **一处策略**：门控阈值集中成 `MapPolicy`，启动时一次校验（值域 + 联动），不散落在 `onLidar` 各处。
6. **一条持久化路径**：快照 → 一个 writer → 一个文件名；再无"标注分片"这类跨线程妥协。

**非目标**
- 不改匹配器、不改重定位算法、不改 2D 栅格（栅格 100 / 1–99 / unknown 软代价不动）。
- 不追求"零拷贝到底"：允许一次性深拷贝（切图、落盘），但不允许**常驻**多份。
- 不做地图格式再设计：新格式（`w` + `flags`）已上线，继续用。
- 不动现场特调参数值。

**反目标（这样改就是失败）**
- 为了"统一"引入一层抽象后，单帧耗时上升 > 10%（`solver_ms_ema` 变差）。
- 统一后无法回滚到当前行为（必须保留 `map_maintainer: none|overlay` 这种开关）。
- 把策略集中化变成"一个 3000 行的 policy 函数"。

## 3. 约束

- 平台 aarch64 8×A55 / 4G（AO7 仅 4G，内存是硬约束）、eMMC（写放大敏感）。
- 定位 10 Hz 实时；跟踪线程任何一次阻塞 > 100 ms 都要有解释。
- 老图不兜底：一次性转换（`map_convert`），转换后只认新格式。
- 参数纪律：仓库 `default.yaml` = 出厂默认；现场只改设备端。
- 每一步都要能独立上机验证，且能单独回滚（AO7/247 是现场设备，不能"重构完再一起验"）。

## 4. 现状：一个点的 N 份副本、N 条通道

### 4.1 三套并行的"地图模型"

| 层 | 类型 | 谁在用 | 承载什么 |
|---|---|---|---|
| 文档模型 | `MapData{ meta, IMapStore points, keyframes, grid, observations }` | provider、matcher 目标、MapStore 工厂、2D 栅格 | 一张"地图文件"的全貌 |
| 数组模型 | `MapModel{ points: PointCloud<PointXYZINormal>, meta: vector<VoxelMeta> }` | 工作图（`m_map` 是它的 `points` 别名）、落盘、发布 | 点 + 逐点 w |
| 账本模型 | `OverlayMapMaintainer` 的 `unordered_map<int64, PersistencyVoxel>` | 自更新投票 / 判死 / 新结构 | 体素 w + 计票单位 + flags |
| 会话模型 | `SessionMap`（`EpKf` 关键帧） | 子图跟踪、段级结算 | 临时证据 |
| 兜底模型 | provider 的虚拟关键帧（`PointXYZ`，39.1 MB） | 目标裁剪 | 底图的又一份简化副本 |

`MapModel` 与 `MapData` 已有互相转换（`exportCloud` / `make_shared<MapModel>(m_map)`），说明**两套模型表达的是同一个东西**，只是历史不同。

### 4.2 写入通道（现状）

```
tracking(onLidar)  ──submitMapUpdate──▶ MapUpdateWorker 线程 ──▶ OverlayMapMaintainer.addPoint/mergeChunk/vote
                   ──popLeavingKfs(每 25 tick)──┘                       │
                   ──锚定 flush(本次新增, 30 s)──┘                       ├─ m_cells（overlay 分块）
setMapImpl/setMapData ──▶ 直接改 m_model/m_map（不经过队列）            ├─ m_base / m_base_model
落盘：mapSaveWorker 线程 ◀── m_save_req（快照）  ◀── 跟踪线程          └─ m_occ 位图
       └─ advanceSaveAnnotation 由 **地图更新线程** 分片做（跨线程妥协）
```

结论：**写入口有 3 个（队列 / setMap / 落盘标注），版本语义有 2 个（revision / 我新加的 saveRevision），结算时机有 2 个（离开覆盖 / 锚定）。**

### 4.3 判据清单（"补丁"的集中体现）

现在决定"这一帧要不要写进地图"要看：

`accepted && res.converged && pose_stable_sm && corridor_write_ok && res.fitness >= write_bar`
（`write_bar` 又随 `m_on_submap` 在 `lost_fitness` / `sm_write_fitness` 之间跳）

而"新结构要不要提交"还要看 `persist_hits`（按 view 计票）+ `delta_min` + `novel_min_cluster`；
"旧的要不要判死"看 free 票 + `persistency_sigma_hit` + ELite 缩放；
"要不要结算子图"看 `m_seg_merge_tick % 25` 或锚定计时；
"要不要落盘"看 `due && (revision 或 saveRevision 变化)`；
"要不要开子图"看 `LOCALIZED && fitness >= credible && corridor_write_ok`。

其中 `corridor_write_ok`、`pose_stable_sm`、`accepted` 又与导航健康、走廊状态、EKF 卡方门控纠缠。
→ 任何一处调参失败，都要在 3 个文件里找同一个布尔量。

### 4.4 内存账（AO7 实测，259 万点）

| 项 | 占用 | 是否重复 |
|---|---|---|
| `MapModel.points`（48 B/点） | 118.7 MB | 基准 |
| `MapModel.meta`（8 B/点） | 19.8 MB | 基准 |
| 账本 `unordered_map`（≈2.59 M 项） | 128.6 MB | **重复**：同一批体素，只多了 w/计票 |
| `m_base`（KD 输入整图副本） | 118.7 MB | **重复** |
| provider 兜底关键帧 | 39.1 MB | **重复**（简化版） |
| 重定位 FPFH（三份） | 49.1 MB | 另一条用途，可选优化 |
| 有名字合计 | ~556 MB | 其中 **286 MB 是同一批点的副本** |

## 5. 目标架构

### 5.1 一个模型：`MapModel` 是唯一真源

```
MapModel (唯一)
├─ points : pcl::PointCloud<PointXYZINormal>   // 几何 + 反射率 + 法向
├─ meta   : std::vector<VoxelMeta>             // 下标对齐: w(float) + flags(u8)
│   ├─ w        : 占据/持久度权重（float，唯一可写处）
│   └─ flags    : bit0 来自底图 / bit1 判死 / bit2 新结构 / bit3 待写盘
└─ index  : 体素哈希（int64 → 点下标区间）懒构建，供 O(1) 体素查询
```

- **账本不再是独立容器**：`w` 就是 `meta[i].w`；`last_view/last_key`（计票单位）落到一张**只对"非底图体素"**存在的窄表（底图占 99%，绝大多数不需要记单位）。
- **`m_base` 消失**：KD-tree / 体素查询直接建在 `points` 上；需要"底图视图"时用 `flags.bit0` 过滤，不复制点。
- **provider 兜底取消**：目标裁剪直接从 `index` 取半径块（与 `IMapStore::queryRadius` 同语义），不再维护一份 `PointXYZ` 关键帧。
- **`MapData` / `IMapStore` 降级为"视图适配器"**：`MapModelStore : IMapStore` 只持 `MapModel` 的 `shared_ptr`，实现 `queryRadius/nearestK/statsAt`，**零点拷贝**。这样 matcher、provider、栅格生成器不用改签名。

预期：内存 −(128.6 + 118.7 + 39.1) ≈ **−286 MB**，并且消掉"一份 w 改了两处"这类隐性 bug（`revision` vs `saveRevision` 就是它的症状）。

### 5.2 一条通道：唯一写入口 + 明确的丢弃策略

```
任何写者 ──▶ MapUpdateQueue（唯一）──▶ map-update 线程 ──▶ MapModel + index + meta
                                        └─ 每条修改 ack：{geo_delta, weight_delta}
```

- 队列任务用 `Kind` 显式声明**丢弃语义**：
  `Merge`（永不丢，结算证据）、`Insert`（可丢，最新优先）、`Settle`（永不丢）、`Compact`（可合并）。
  现在"哪些能丢"写在线程实现里、靠注释约定；改成任务自带 `droppable` 字段，日志里可统计。
- 切图 / 载图也走队列（`Kind::Load`）：`setMapImpl` 只负责解析文件，之后把模型交给队列做 swap —— 消除"换图期间要不要 flush 队列"的时序 bug。
- 锁：只有 `map-update 线程` 写 `points/meta/index`。读方（跟踪线程目标构建、发布、落盘）只拿**版本号 + 浅快照**（`shared_ptr<const MapModel>`，写时复制）。当前 26 把锁里大部分可以降级为"只保护配置/状态标量"。

### 5.3 一个版本源：语义化版本，不再复用

```cpp
struct MapVersion {           // 单一来源，随每次提交更新
    uint64_t geo    = 0;      // 增删点（目标缓存失效用）
    uint64_t weight = 0;      // 仅 w 变化（落盘触发用）
    uint64_t persist= 0;      // 计票单位变化（诊断/持久化节奏用）
};
```

- 目标缓存失效：看 `geo`（**这是 `revision` 原本的语义，保持不变**）。
- 落盘触发：看 `weight || geo`。
- 诊断：`loc_stats` 直接回显三元组，不再各自 patch 一个字段。
- 我的 `saveRevision()` 在这个模型里变成 `MapVersion.weight` 的一个投影 —— **补丁被结构吸收**。

### 5.4 一个结算入口

```cpp
enum class SettleReason { LeavingCoverage, AnchoredIdle, SessionEnd, MapSwitch, Manual };
size_t settle(SettleReason why, const PoseStamped& at);
```

内部固定三步：`过滤瞬态(min_kf_hits)` → `进账本(计票+新结构判定)` → `标记 dirty`。
「走出覆盖」和「锚定 30 s」只是两个不同的 `reason`，不再是两段并行代码。
`SessionEnd / MapSwitch` 保证"回桩/换图前一定把证据落地"，这才是"回桩即修正"的正确实现。

### 5.5 一处策略：`MapPolicy`

```cpp
struct MapPolicy {                     // 从 default.yaml 一次装载 + 启动校验
    double fitness_credible, fitness_degraded, fitness_lost;
    double write_bar_open, write_bar_bridging;
    int    persist_hits; double delta_min; int novel_min_cluster;
    double settle_anchor_s; double save_period_min;
    double voxel; int min_kf_hits;
    // ...
};
```
- `onLidar` 里只允许出现 `policy.write_bar(...)` 这类**具名判定**，不再出现裸阈值与三四个布尔量的 `&&` 长串。
- 启动时校验：`credible > degraded > lost`、`write_bar_bridging ≤ write_bar_open`、`settle_anchor_s>0 时 session_map.enabled 必须为 true` …违反就 **启动失败并打印冲突项**（把"整份覆盖配置"事故变成启动期硬失败）。

### 5.6 一条持久化路径

```
save 线程：取 shared_ptr<const MapModel> 快照（写时复制，无锁）
        → voxelDownsample(leaf)（可选，直出 PointXYZI 给发布）
        → writeWorkingMap(path.tmp) → rename
```

- 删除 `advanceSaveAnnotation` 分片逻辑：`w` 已在 `meta` 里，无需"从账本回填"。
- 删除"落盘请求 + 请求态模型/路径/leaf"三件套（`m_save_req_model/path/vox`）：快照即请求。
- 落盘失败必须进 `loc_stats.evt.save_fail/save_err`（本次已加），并保留上一份文件（tmp+rename 已有）。

## 6. 迁移计划（每步独立可上机、可回滚）

| 步 | 内容 | 预期收益 | 风险 | 验证方式 |
|---|---|---|---|---|
| **S0** | `MapVersion` 三元组 + 所有消费者改读语义字段（保留 `revision()` 兼容） | 消除"版本复用"这类 bug 的土壤 | 低 | 24 个测试 + AO7 跑 1 h 看 `loc_stats` 三元组增长 |
| **S1** | `MapUpdateQueue` 任务自带 `droppable` + `Load` 走队列；`onLidar` 里只留 `submit` | 写入口从 3 个收到 1 个 | 中（切图时序） | 切图 10 次 + 行驶，看 `mapupd_drop/fail` 与 `fit` 不抖 |
| **S2** | `w` 迁到 `meta`；账本降级为"非底图体素窄表" | **−100~130 MB**，w 单一真源 | 中高（判死/复活语义要逐条对齐） | 单测把现有 w 语义用例全部跑通 + AO7 对比 `dead_base`、`w_votes` |
| **S3** | `m_base` 删除，查询直接建在 `points` 上 | **−119 MB** | 中（KD 构建时间、内存峰值） | 单帧 `eval_ms` 不变差；启动时间不增加 |
| **S4** | provider 兜底关键帧取消，改 `MapModelStore` 半径查询 | **−39 MB** | 中（裁剪语义等价） | `target_pts` 与当前一致（AO7 基线 68,819 / 74,995） |
| **S5** | `settle(reason)` 统一 + `SessionEnd/MapSwitch` 接入 | 回桩/换图必落地 | 低 | 单测 5 个 reason；现场：停车 60 s 后 `flush_kfs>0` |
| **S6** | `MapPolicy` 集中 + 启动校验 | 参数事故变启动失败 | 低 | 故意写错配置，必须启动失败并给出冲突项 |
| **S7** | 落盘/发布统一快照，删除标注分片 | 去掉跨线程妥协 | 中 | 行驶中连续落盘 3 次不崩（`403da55` 的回归点） |

顺序原则：**先收语义（S0/S1），再收内存（S2–S4），最后收流程（S5–S7）**。S0 是纯增益，建议立刻做。

## 7. 验收标准

- 内存：AO7（259 万点）RSS 从 1.64~1.81 GB 降到 **≤ 1.35 GB**；`mem` 字段里不再出现 `maintainer.ledger` 与 `base_mb` 两份。
- 实时：`solver_ms_ema` 与当前持平（±10%）；`mapupd_drop` 不增长。
- 正确性：24 个测试全绿；新增 `settle(reason)` 参数化测试；`target_pts` 与基线一致。
- 可观测：`loc_stats` 覆盖 版本三元组 / evt 计数 / 内存归因；现场不需要读日志。

## 8. 风险与回退

- **S2 最大风险**：现有判死/复活语义大量依赖"账本里有、底图里没有"的区别。回退开关：`map_ledger: sidecar|inline`，inline 出问题切回 sidecar。
- **S3 风险**：KD-tree 每次换图重建的时间峰值。回退：保留 `m_base` 懒构建，只在内存不足时释放。
- 全程保留 `map_maintainer: none|overlay` 与 `shadow` 开关，任何一步出问题可退回"只定位不自更新"。

## 9. 待决问题（需要拍板）

1. `meta.w` 用 `float`（4 B）还是 `uint8`（1 B）+ 映射？（现在 8 B/点，若压到 2 B/点可再省 15 MB，但计票精度要重新标定）
2. S2 之后 `last_view/last_key` 窄表是否还需要按天衰减（eMMC 写放大 vs 记忆长度）？
3. `settle(AnchoredIdle)` 的默认周期：30 s 够不够，还是要按"行驶距离阈值"触发？
4. 是否把 2D 栅格也纳入同一模型/同一结算（现在栅格与点云是两套更新节奏）。

---

## 10. 实施进度 (2026-12-01)

| 步 | 状态 | 提交 |
|---|---|---|
| S0 版本号语义化 `MapVersion{geo,weight,evidence}` | 已上线 | `c2349db` |
| S5 结算唯一入口 `settleSubmap(reason)` | 已上线 | `61235e7` |
| S3 底图 KD 快照降为 xyz (结构精简, 非目标本身) | 已上线 | `4085f1b` |
| S7 栅格纳入同一次落盘 (`grid_map_io` + `working_grid`) | 已上线, **默认关** | `4f50858` |
| S1 唯一写通道 (`Load` 入队 + 任务自带 `droppable`) | 待做 | — |
| S2 `w` 唯一真源 (账本 → `meta[i]`, 窄表只留计票单位) | 待做 (**架构核心**) | — |
| S4 provider 兜底 → `MapModelStore` 半径视图 | 待做 | — |
| S6 `MapPolicy` 集中 + 启动校验 | 待做 | — |

### 已拍板的取舍

1. **栅格默认不随自更新刷新** (`working_grid: false`)。栅格是同一张地图的
   派生格式, 落盘事务统一, 但"什么时候变"必须由显式操作决定 —— 跑一圈回来
   导航地图悄悄变了是不可接受的行为。
2. **S3 的目标不是省内存**, 而是"同一批数据不存多份"。`m_base` 从
   `PointXYZINormal` 降到 `PointXYZ` 只是顺手; 真正的结构问题是它本该是一个
   *视图*而不是副本, 这一步留给 S4 的 `MapModelStore` 一起解决。
3. **S2 的落点**: `meta[i].w` 是唯一可写的 w; 账本退化为
   `unordered_map<int64, VoteUnit>` (`last_view/last_miss_view/last_key/miss`),
   **只对非底图体素 + 近期待判死体素存在**。`from_base` 不进线上格式:
   载入时由 `map.pcd` 与工作图点的体素差集推导一次。
4. **不改线上 PCD 格式**: `w`(FLOAT32) + `flags`(UINT8) 保持; `from_base` 用
   `flags` 的保留位在**内存**里表达, 落盘时清零, 不引入新旧文件兼容分支。

---

## 11. 代码审计 (2026-12-02, 三份独立评审)

范围 `6ac89c3^..74f0c80`。结论: 架构方向正确 (w 单一真源 / 版本三元组 / 策略集中 / gen 栅栏 /
坐标系收敛 / Eigen 修复 / PGM 行序), 问题集中在**数据约定**与**生命周期**。已在 `5ac0946` 修复:

| 级别 | 位置 | 问题 | 修法 |
|---|---|---|---|
| Critical | `map_update_worker` | `m_obs` 入队按 droppable 计、出队按 kind 减 | 统一 `isDroppable()`; flush 把 Merge 丢失计入 dropped |
| Critical | `map_merge.h` | `KeyFrame.cloud` 是机体系, 合并又乘 init | 只改 pose; 单测断言 `pose∘cloud == init∘P∘C` |
| Critical | `session_map` 修正函数 | 只改 pose 不动 world 点 | 点云/质心一起刚体变换, `kf_hits_` 重建 |
| Critical | `pruneKfs`/`popLeavingKfs` 顺序 | 每帧 prune 抢先删掉离开的帧 | 每 tick 先 settle 再 update; prune 退为 ×1.5 兜底 |
| Important | LOST/INIT 注入、绝对重锚 | 未修正帧 merge 进账本 | `SettleReason::Untrusted` 丢弃 |
| Important | `fitness_base` | 无时间戳, 冻结值误判锚定 | 带时间戳 (>3 s 无效), 进桥接作废 |
| Important | `size()` 锁外重建 | 数据竞争 | `sizeCached()` |
| Important | `update()` | `kf_min_frames` 死路径; 静止子图为空 | `++m_frames_since_kf_`; 空首帧就地填入 |
| Important | `popAllKfs` | 绕过瞬态过滤; 清 `kf_hits_` | 复用过滤; keep_newest 不清表 |
| Important | `setBaseMap` | 跨图残留 `m_hits` 等 | 一并清理 |
| Important | `max_voxels` | 把底图体素也计数, 触发清空账本 | 只计 overlay |
| Important | 落盘快照 | 跟踪线程持 `m_mu` 拷 140MB | 移到 `mapSaveWorker` |
| Important | `/slam/debug/overlay_map` | 兜底拿反射率冒充 w | 拿不到 w 不发; 兜底读 `meta.w` |
| Important | 扩展 finalize | `/map`/`/global_map` 二次乘 corr | finalized → Identity |
| Important | `final_map_locked_` | 永不清除, 僵尸会话丢帧 | `unlockForMapping()` + load/append 解锁; 存图成功 `extending_=false` |
| Important | 建图态位姿 | 不缓存; LOST 位姿被缓存 | `publishMappingPose` 缓存; LOST 不缓存; `isfinite` |
| Important | 质量门 | `MAP_QUALITY_NO_GRID` 仍拦截 | 只告警 |

未修 (Minor / 需现场验证, 留后续): 子图改存机体系扫描 (ROLL 原生) 以彻底消除 C3 类问题;
`MapPolicy.canWriteFrame` 补齐 divergence/anchorOk 后替换 onLidar 三处 && 链;
`setMapImpl` 首次载入路径先建 wm 再 `setBaseMap` + commit hook; 判死后重生体素旧几何回写;
实时栅格构建移出 `core_mu_`; `memStatsJson` try_lock; 走廊重锁结果加 generation。

### 11.1 第二批 (b8ea024)

| 条目 | 修法 |
|---|---|
| A-7 首次载入两份 meta.w | 先生成 0.3 工作图再 `setBaseMap`，挂 commit hook，store 按 0.3 重建 |
| A-11 判死后重生旧几何回写 | `isBaseVoxel` 只看活体素（死体素可重新提交）；annotate 按坐标识别代表点，旧死点标 kDrop；单测 `RebornVoxelDropsOldGeometry` |
| A-5 MapPolicy 只接一半 | 删未用谓词，`canWriteFrame` 改纯组合器，onLidar 两处 && 链换成它 |
| A-10 memStatsJson 抢锁 | try_lock + 缓存 |
| C-M2 重锁结果无代号 | Job/Result 带 generation；`setMapImpl` 也 `resetCorridorState` |
| B-I5 会话关键帧与回环 anchor 不同系 | finalize 时叠上 anchor |
| B-I6 实时栅格占 core_mu_ | 异步构建线程（`requestRealtimeGrid/pollRealtimeGrid`） |
| B-I9 扩展失败无回滚 | prior 装回 + 回定位 |
| B-M2 同图快路径空位姿归零 | 统一 `effectiveInitPose()` |
| B-M7 死代码 | 删 `beginExtendMapCore` |

未修（分析过、需现场数据或是取舍）：`pointsWorld()` 每帧持锁重建（匹配需要它，可改增量维护）；Merge 结算不过严格写门（设计取舍，现在 C3 修后漂移帧不再被错位记账）；
`malloc_trim` 在池线程的耗时（未测）；`/global_map` 60s 刷新在 `m_state_mu` 下拷整图；`axis_search` 去重几何（需合成走廊单测）；Merge 队列无 drain；
`cropToKnown` margin 单位随分辨率变；两个 PGM 写入器阈值不一致（生产路径未交叉）。

### 11.2 第三批 (ca67830): 账本单一真源 + 子图体素表 + 容量重置修复

| 条目 | 修法 |
|---|---|
| 子图 `kf_hits_` + 全帧重建视图 | 换成体素表 `vox_rep_`（代表点 / 关键帧数 / 最新关键帧序号），关键帧存点时增量维护，视图 = 线性扫表；关键帧离开时计数减回（`forgetKfVoxels`，先过滤再减）；只有真的存了点才标脏。顺带修了 M6（旧帧瞬态点占住体素，最新帧同体素的点被去重掉） |
| 账本 `m_voxel_seen` 影子表 | 删除。它与账本平行（"两处同增同删"不变量），记的"最近观测帧"账本 `last_frame` 已有；`getOverlay`/`snapshotOverlay*` 原来每点两次哈希，现在一次账本查找同时回答"还在吗"和"w 够不够" |
| 判死三条路各抄一套 | 统一出口 `killVoxelLocked`（free 证据归零 / 帧龄衰减 / 容量重置），`dynamic_evidence` 参数区分是否进动态候选表 |
| 死字段 | `PersistencyVoxel::miss / hit_x / kInfX` 没人读，删 |
| **bug: `max_voxels` 重置清掉底图位图** | 原来 `m_occ.clear()` 把底图体素的位图也清了 → 重置后 `occupied()` 对底图全 false，底图再也收不到 hit/free 证据，自更新静默失效到重启；且"提交即升格"的点还在共享工作图里（没账本条目的孤儿：永不衰减、照常落盘、同体素还会再提交一个点）。现在逐体素清位（底图不动），叠加体素全部按判死记账。单测 `MaxVoxelsResetKeepsBaseBitmapAndKillsOverlay`，变异验证过 |
| 帧龄衰减每帧全量扫表 | `decay_frames`（默认关）原来每帧全扫 `m_voxel_seen` 且只删"已见"不删账本；改成只扫叠加几何、每 16 帧一次、真正判死 |
| 判死集快照每帧整份拷贝 | 实机几分钟就上万条，毫秒级；大集合每 8 帧发布一次，小集合（<4096）照旧立即发布（`CachedCoverageEqualsComputed` 等既有测试的契约不受影响） |

**看过、撤回的**：`refreshDiagLocked` 的覆盖率节流（每 10 帧算一次）—— 每帧成本只有 ~0.1–0.5 ms（`m_last_world` 每点一次哈希），却破坏 `CachedCoverageEqualsComputed` 的"缓存 == 现算"契约，不值得。

**构建陷阱（记一下）**：变异验证"改→编→还原"后，还原文件的 mtime 可能比变异构建出的 `.o` 旧，`make` 跳过重编，`.so` 里一直是变异代码（源码已是修好的，grep 看不出来）。变异之后要 `touch` 或干净重编再下结论。

### 11.3 现场修复 (15da3d0): 扩展建图保存后定位仍加载旧工作图

**现象** (AO3 12:54 扩展建图): 栅格扩展出来了, `/global_map` 只有旧范围, 新区定位没底图, 之后反复重定位失败。

**根因**: `setMapData`/`setMapImpl` 判断"工作图是否比底图新"用 `stat(m_map_path)`, 而 `m_map_path = map_id = <base>` (无后缀)。磁盘上只有 `<base>.pcd`/`.xzmap`, 没有叫 `<base>` 的文件 -> `has_map` 恒 false -> `work_fresh = 工作图存在`。**mtime 比较从未生效**, 只要 `map.overlay.pcd` 存在就一律加载它。

**时间线**: 扩展前 1h 定时器写了旧范围的工作图 -> 扩展保存把 `map.pcd` 写新 (实测 23748 点 x 到 -36.6) -> 切回定位加载的还是旧工作图 (8936 点 x 只到 -28.6) -> 1h 后再把旧范围写回工作图、mtime 更新 -> 以后每次启动都忽略扩展结果。比扩展建图更广: 目录里只要有 `map.overlay.pcd`, 任何 `map.pcd` 更新都看不见。

**修法** (两层):
1. `slam_core/map_files.h` `workingMapIsFresh()`: 底图 mtime 用真实存在的 `<base>.pcd`, 没有则 `<base>.xzmap`; 两处重复判断都换成它。单测 `test_map_files` 7 条 (现场用例先红后绿)。
2. `doStopMap`: 底图一落盘就删除过期工作图, 不依赖文件系统时间精度/时钟。`saveMapData` 只有这一个调用方。

**部署**: 已写出的旧工作图 mtime 比新底图新, 修好的逻辑也会判它"新鲜" -> AO3 手动删除 (备份 `~/slam_deploy/backup_wm_1202/`)。重启后 `/global_map` 从 8833 点/x 到 -28.6 变成 28049 点/x 到 -36.6。

**调试过程记一下**: SLAM 节点的 `std::cout` 走 pipe 是全缓冲, journal 里看不到 (`[SlamPipeline] extend map merged`、`Saved:` 都缺), 只有 `std::cerr` 的 `[overlay_gate]`/`[map_policy]` 能看到 —— "日志里没有" 不等于 "没执行"。真正定案靠的是文件 (PCD bbox 对 pgm origin) 和实时话题探针。

### 11.4 现场修复: 静止时子图关键帧无限增长 (AO3 5.5h 内存 6.2GB)

**现象** (AO3): 7.7G 内存 7.2G used / available 257M, swap 用 1.2G; `rosiwit_slam_ros1_node`
RSS 6.26GB (启动时 ~1.5GB), 20MB/min 持续增长。SLAM 自己的 `loc_stats.mem` 只记账 ~5.5MB,
`malloc_info` 显示主 arena `system=9.88GB / rest=11MB`, `malloc_trim(0)` 后 RSS 不降 ->
**真泄漏, 不是碎片**。

**根因**: `5ac0946` 审计 I1 让 `m_frames_since_kf_` 开始自增, 把 2026-11-26 遗留的死分支
`|| (m_frames_since_kf_ >= cfg_.kf_min_frames)` 激活了。`kf_min_frames=15` + `update()` 在
静止且位姿稳定时也跑 (10Hz) -> **每 1.5s 新建一个关键帧并存一整帧扫描**; 而 `pruneKfs()`
只删"离车 > radius*1.5"的帧 -> 静止的帧永远在半径内, 永不删除。
I1 真正要修的是"静止时子图为空", 那是 `back_empty` 就地填入那一处, 与帧数计数器无关。

**修法**:
1. 关键帧只由**移动**驱动: `new_kf = (dp.norm() >= cfg_.kf_min_dist)`; 删除 `kf_min_frames`
   与 `m_frames_since_kf_`。
2. 增加硬上限 `max_keyframes` (默认 400, yaml `localization.session_map.max_keyframes`):
   超出按 FIFO 丢最老, 丢弃时 `forgetKfVoxels()` 同步减回体素计数。防"半径内原地来回开"
   时仅靠距离规则仍无限增长。
3. 测试: `StationaryUpdatesDoNotGrowKeyframes` / `KeyframeCountIsCappedInsideRadius` /
   `EmptyBackKeyframeIsFilledInPlace` (先红后绿)。

**顺带**: `a713ef8` 新增的 `test_w_channel.cpp` 漏了 `main`, 从干净树编译必然链接失败
(之前的 27/27 是增量构建用了旧产物) —— 已补。

**排查手法记一下**: 账本内存 (loc_stats.mem) vs 进程 RSS 分离 -> `pmap` 找单个巨块 ->
确认是 `[heap]` -> `gdb -p` 调 `malloc_info(0, fopen(...))` 分 in-use/free -> `malloc_trim(0)`
看 RSS 是否下降, 判定"泄漏 vs 碎片"。

