# 持久度底图方案（Persistent Map）—— 总纲 v1

> 2026-11-25 整合定稿。整合来源：`ephemeral_voxel_map_plan.md`(v2 滚动子图+锚定)、
> `anchor_submap_design.md`(车底贴地/桥接/zip-up)、`LOCALIZATION_ANCHOR_2026-11-25.md`
> (方向可观测性实验)、ELite (ICRA 2025, dongjae0107/ELite) 论文与代码。
> **后续围绕本文档沟通与迭代**；各来源文档保留作背景与实验记录。

---

## 0. 要解决的问题（现场实证）

| 问题 | 实证 |
|---|---|
| 底图某区域完全变化（堆货/装修）后位姿漂走且修不回来 | 错 27 m 时 fitness 仍 0.96（删点后自匹配）|
| 评分失真：删点/双层冗余让错位姿也高分 | 关 dynamic_filter 后 0.96→0.12，vis 167→4421 |
| 底图小错永远修不了 | `delta_min` 门控：墙挪 0.5 m 这类"底图小错"无法修正 |
| 慢走的人留下轨迹簇 | `novel_min_cluster` 二值门控挡不住 |
| 子图锚偏 → 冻结链条 → 整体丢失 | LOCALIZATION_ANCHOR §2（可复现，是结果不是原因） |
| 初值 z=0 → 机器人"在地面下" ~1.2 m | 车底与 z=0 未对齐（传感器高 0.984 m） |

## 1. 核心思想（来自 ELite，映射到我们的架构）

把世界概率化为**两阶段持久度（ephemerality）**，代替"静态/动态"二元分类：

```
w (公开刻度 0~1，内部按 255 格整数运算；下文括号里的 128、64 是旧的 255 格刻度) = 体素的持久度证据
  高 w (≥128/255) → 已确认的静态结构，可当匹配目标/锚
  低 w (>0)       → 新出现、未确认的结构（观察中）
  w = 0 / 不存在 → 无证据（自由空间或从未见过）

局部瞬态 (ELite ε_l)：单次会话内看它是动的（行驶的车）
全局瞬态 (ELite ε_g)：跨会话看它是暂态的（反复停同一位置的车 vs 永久建筑）
→ w 的增减速率按"计票单位"(frame/view/session/day) 控制，天然表达两个时间尺度
```

## 2. 三张图与一条状态机

```
map.pcd            原始底图备份（稠密，如 6cm）。只读，永不修改（回滚随时可行）。
map.overlay.pcd    工作图 = 底图(降采样 0.3) + overlay，**每个点带独立的 w 字段（intensity 是反射率）**。
                   **匹配目标的数据源**；w==0 的点不写盘（跨会话删除生效）。
    每 1h 且几何/权重有变化 → 后台全量落盘（无变化不写盘）。只有这一张工作图，
    没有增量日志文件；旧版 `map.overlay.map` / `map.pcd.overlay.pcd` 启动时自动清理。
子图 (session)     机器人中心滚动子图（odom 系，覆盖式更新）。
    定位成功即开建、一直在建；只在"工作图锚不住"时作为匹配目标顶上。

地图锚定状态机（判据 = fitness_w 与 static_support，见 §4）：
  CREDIBLE/LOCALIZED : fitness_w ≥ 0.75 且 static_support ≥ τ_s   → 目标 = 工作图
  DEGRADED           : fitness_w ≥ 0.75 但 static_support < τ_s   → 目标 = 子图(桥接), 锚冻结
  LOST               : fitness_w < 0.75 连续 lost_patience 帧      → 触发 RELOCATE（重定位）
```

> 本节是**地图锚定视角**的状态划分，不是通用定位健康状态机；统一五态口径
> （`INIT / CREDIBLE / DEGRADED / LOST / RELOCATE`）及与代码枚举 `MonitorLevel`、
> `ILocalization::Status`、ROS `location_status` 的映射见
> [`../dev/localization.md`](../dev/localization.md) §1.1。

## 3. w 账本（唯一权威规则）

> **2026-11-27 修订**：hit / free 两行按 ELite 式 5/6 重写（见 §3.1）。旧规则"端点落在体素里 +8 /
> 射线采样点落在体素里 −8"在实机上把底图侵蚀掉了（开出去 3 分钟判死 1.06 万个点，fitness 越跑越低）。

| 事件 | 操作 | 说明 |
|---|---|---|
| 扫描端点落在地图点 `inlier_dist` 内（位姿可信） | `w += Δ(x)`，x = 端点到地图点的距离；同帧取最近的一次 | 持久结构累积证据（§3.1） |
| 射线采样点从地图点 `1.2σ_free`(6cm) 内经过 | `w −= Δ(x)`，x = 采样点到地图点的距离 | 搬走的货：射线贴着它经过 → 衰减 → 删除 |
| **同一计票单位内已有端点落在 `inlier_dist` 内** | **不叠加自由证据** | 占据优先：附近有表面就不删（§3.1） |
| 扫描点离最近体素 > `delta_min`(0.5 m) | novel 候选：按计票单位累加票 + 最小簇 | 新结构（新墙/新货架） |
| 候选票 ≥ `persist_hits` 且簇 ≥ `min_cluster` | **升格为体素**（w = 初值 8） | 未确认态，继续累积 |
| FOV 外 / 超量程 / 被遮挡 / 射线末端前一个体素内 | **不动** | 没有证据不衰减（无时间衰减） |

一票的强度（ELite 式 5，`evidenceStep()`）：`Δ(x) = gain · logit(1 − f(x/σ)) / logit(0.9)`，
`f(u) = min(0.5(1 − e^(−u²)) + 0.1, 0.5)`。x = 0 → `+gain`；x ≥ 1.2σ → 0（中性）。
w = 128 即 ELite 的 ε 初值 0.5（对数几率 0）。

### 3.1 证据模型（ELite 式 5/6 的移植，2026-11-27）

**事故**：2026-11-27 02:39 起沿走廊往返 23 分钟，目标剔除前后的点数差从 1.06 万涨到 1.6 万
（加载时 `dead=0`）；南向同速度下 fitness 从 0.880 一路降到 0.832。`cov_base`（当时对未剔除的
底图算）纹丝不动 —— 不是地图变差，是自更新的"删除"侧在过度删除。

**旧规则为什么侵蚀底图**：体素 0.3 m 下，"采样点落在体素里就扣满 8"等于把 ELite 的 σ（2.5 cm）
放大十倍 —— 任何从墙前 30 cm 内掠过的射线都给真实墙面记一票；而"端点与地图点同体素才 +8"
又太严 —— 今天的扫描与地图差几厘米（跨体素）就拿不到命中。结果取决于墙面落在体素内的哪一侧。

**移植要点**（`overlay_map_maintainer.cpp` 顶部有完整说明）：

| 部件 | 做法 | 依据 |
|---|---|---|
| 关联 | 端点附近 `r_hit = 1.2σ_hit = inlier_dist` 内的**每个**账本体素各记一次 | ELite 的 k 近邻（代码里 `num_k: 6`） |
| 命中尺度 | `σ_hit = voxel·5/6` → 证据恰在 `inlier_dist` 处归零 | 账本的"命中"= 匹配器的"内点"，同一个距离判据 |
| 自由尺度 | `σ_free = voxel/6`（5 cm） | ELite 用小 σ 让 free 证据够不着真实墙面 |
| 占据优先 | 同一计票单位内有端点落在 `inlier_dist` 内 → 不叠加自由证据 | ELite 跨会话用最近邻关联（0.4 m 内有点 → 共存，不删）；射线雕刻只作用于会话自己的点 |
| 代表点 | 每个账本体素记住自己的地图点坐标（体素内偏移，mm） | 距离衰减的前提 |
| 射线采样 | 间距 `voxel/3`，抽样 `carve_stride: 5`，相位逐帧轮转 | 间距必须与 σ_free 同量级；相位轮转防止与扫描点序（环 × 方位）混叠 |
| 占用位图 | 每 8³ 体素一块 512 bit，与账本同步增删 | 27 邻域查找：实测 260 万条账本一次哈希 100~160 ns，逐端点查 27 次 ≈ 32 ms/帧；位测试 ~1 ns |

**为什么 σ 不照搬 ELite 的 2.5 cm**：ELite 离线处理一个会话的全部射线（每条 50 个采样点），
我们在线、每视角一票。二维仿真里 2.5 cm 时墙前 0.5 m 的鬼影 200 个视角都删不掉。

**为什么需要"占据优先"而不是只靠小 σ_free**：今天的墙面在地图点前 10 cm 时（定位偏差），
射线确实从地图点的位置穿过 —— 只靠 σ_free 取小，墙面每趟仍会掉 ~90（第二趟经过就会死），
而新结构门控（`delta_min` 0.5 m）不允许在 10 cm 外补点 → 整面墙丢光。

**取舍**（σ_free 放宽能更快删鬼影，但会伤到"远处掠射段"）：

| σ_free | 墙面（走廊逼近 60 m，1600 点） | 墙前 0.5 m 鬼影 |
|---|---|---|
| 0.05（采用） | 判死 0，最低 w 126 | 经过后 ~9 m（第 76 个视角）删除 |
| 0.075 | 判死 0，最低 w 107 | 经过后 ~2 m 删除 |
| 0.10 | 判死 0 | 经过后 ~0.5 m 删除 |

**验证**（`test_overlay_map_maintainer` 的 `OverlayWEvidence.*`，只用在旧实现上也存在的接口）：

| 场景 | 旧实现 | 新实现 |
|---|---|---|
| 走廊逼近（按 0.3° 角分辨率生成扫描，偏移 −0.10 m） | **判死 109 / 1600** | 判死 0，最低 w 179 |
| 偏移墙 + 掠射（±0.10、−0.15 m，60 视角） | — | 判死 0，最低 w 168 |
| 命中强度 / 跨体素 / free 需贴近 / 占据优先 / 抽样混叠 / 鬼影删除 | — | 逐项断言 |

**2026-12-02 更新**（两张表的数字都按"每 0.2 m 一个视角"的用例口径量的）：
- `observeHits` 的"同帧取最强一票"改为按**账本体素**取。原来只在同一个扫描体素组内成立：一个体素
  被相邻两组的端点都够到时，先处理的邻组用弱证据占掉本视角唯一的一票。密集扫描下大多数体素只记到
  应有票数的零头 —— 上表"最低 w 168"（60 视角只记到 5 票）就是这个原因，修复后封顶 255。
  命中长期被低估、自由证据足额记，是"沿墙跑几分钟 `dead_base` 涨几千"的一半原因。
- 生产配置的视角间距从硬编码 0.2 m / 2° 改为 `maintainer.view_min_trans`(2.0) /
  `view_min_rot_deg`(30.0)：`view` = 位姿真的换了视角。命中与自由证据对称地慢 10 倍：
  墙前鬼影（w=128）要 16 个视角、沿射线走 32 m 才判死（单测 `GhostRemovalCadenceUnderProductionViewSpacing`），
  新结构确认到 `match_w_min` 同样要 16 个视角。位姿一直不越过阈值（原地打转、< 2 m 的往返）
  = 没有新视角：既不确认也不衰减。
- 提交的新结构只记账，`w` 首次 ≥ `match_w_min`(128/255) 才进匹配目标（provider / store）；载图时
  同一个门（`mapPointMatchable`）：带 `kNovel` 标记的提交点按 `match_w_min` 卡，底图点只按历史口径
  （w ≥ 64/255）。背景：提交即进目标会让下一帧扫描对上自己刚写的点，写图门被自己抬高（实机"墙自证"）。

**已知边界**：地图点距今天表面 < `inlier_dist` 的"鬼影"（例如贴墙 0.2 m 内被搬走的货）会一直
拿到占据证据，不会删 —— 它对匹配无害（在真实表面的内点带里）。墙面挪动 0.3~0.5 m 时旧点会
衰减，但新位置离旧点 < `delta_min`(0.5 m) 不会被当成新结构补上（`delta_min` 与 `inlier_dist`
不自洽，待定）。

**目标度 γ**（ELite 式 8）：`γ = 局部密度^(1/3)`，归一化。γ 高的簇（家具/货架）
计票快、优先升格；γ 低的稀疏簇（人）慢慢衰减——解决"慢走的人留下轨迹簇"。

**比 ELite 更进一步**（它的 gap）：底图体素**也带 w**（初始 128）。这样
"墙挪了 0.5 m"= 旧位置 w 衰减 + 新位置 novel 升格，**底图小错自然修正**；
而 ELite 的底图冻结、只收远离底图的点，修不了底图小错。

## 4. 匹配与锚定（两个用途，一套数据）

```
匹配目标 = 工作图中位姿附近 R 内的体素
    可选过滤: w ≥ w_match_min (低 w 瞬态不参与) —— ELite 式 4 的离散化
锚定判据 static_support = 本帧内点中落在 w≥128 体素的占比
    ≥ τ_s → 允许 map→odom 更新（限速 ≤2cm/0.5°）→ LOCALIZED
    < τ_s → 冻结 map→odom（沿用最后有效值）→ DEGRADED（位姿照发）
    连续 lost_patience 帧 fitness_w < 0.75 → LOST → RELOCATE（重定位）
大幅修正 > 0.5 m → 按"重定位事件"处理，不静默拉回
```

- `dynamic_filter` 保持关闭：删点会美化评分；过滤改由 **w 阈值**承担
  （瞬态体素 w 低，天然不进高分匹配）。
- 走廊（沿向平移不可观测）：static_support 仍会虚高 → 按 LOCALIZATION_ANCHOR
  实测，靠 `max_keyframes` 加宽（24→40）+ odom 打滑判据兜底，**不强切子图**。

## 5. 与 ELite 的对照

| ELite | 我们的对应 | 状态 |
|---|---|---|
| 局部 ephemeral ε_l（会话内） | 子图（覆盖式，无 w） | ✅ 已有 |
| 持久底图 + 全局 ephemeral ε_g（跨会话） | **单一工作图**：0.3 底图与 overlay 同一账本，点 + 独立的 w 字段 | ✅ 2026-11-25 落地 |
| 底图小错由证据修正（地图不是冻结的） | 底图体素 w=128/255 → 射线穿过递减到 0 → 目标剔除 + 不落盘 | ✅ 2026-11-25 落地 |
| 式 5 距离衰减 hit/miss | `map_evidence::stepTicks()`：Δ(x) 随距离指数衰减，σ_hit / σ_free（§3.1）；`persistency_hit_gain` = 满强度一票 | ✅ 2026-11-27 移植 |
| 跨会话最近邻关联（0.4 m 内有点 → 共存） | 占据优先：同一计票单位内有端点落在 `inlier_dist` 内 → 不叠加自由证据（§3.1） | ✅ 2026-11-27 |
| 式 8 目标度 γ | `min_cluster` 二值 | ⏳ 后续移植（P2/T6） |
| 式 4 ε_g 加权 GICP | `target_w_min` 过滤（离散化） | ⏳ 后续移植（P4） |
| 会话批量合并（五分类） | 逐帧在线 + 每 1h 全量落盘 | 在线是我们的硬需求 |
| 双向 zip-up 会话对齐 | 桥接重锚 zip-up（单点） | ⏳ 段级扩展（P5） |
| —（无实时定位回路） | cov_base/static_support 锚定 + 子图桥接 | 我们独有 ✅ |

**对齐说明**：ELite 的"持久地图不是冻结的，而是带可信度、由 hit/miss 证据持续修正"这一点，
现在体现在我们的单一工作图上——底图不再是一份只读的死图，而是和 overlay 同处一个 w 账本，
墙挪了/拆了会被自由空间证据自然吸收。剩余差距是**证据的加权方式**（P1/P2）和
**地图与配准的耦合方式**（P4/P5），这些都是可后置移植的策略，不需要再改文件模型。

## 6. 落地状态与路线

### 已落地（代码侧，待装机）
- 车底贴地：初值/输出按 `T(base_footprint←lidar)` 互逆换算（z=0=车底）
- 工作图 `map.overlay.pcd`（0.3 底图+overlay，点 + 独立的 w 字段，单文件）：首次载入生成/1h 全量落盘/无变化不写；旧版残留启动时自动清理
- `dynamic_filter: false`：评分诚实
- overlay 计票/雕刻机制（rayCarve/observeHits/collectNovel/decay）
- T4 写图门控：必须锚在底图（非桥接 + `cov_base` 达标），去掉对"含子图目标"自证
- T1 反光板工程部分：节点进 deb（`catkin_install_python`）+ `launch/reflector.launch` + `config/reflector.yaml`；`rosiwit_slam.launch` 加 `start_reflector`（默认 false）
  - 点云按 `lidar_in_base` 外参 + `curr_localization_pose` 转到 map 系（雷达俯装 39.37°，不能直接取 x,y）
  - 修正方向：检测点带当前位姿误差 E，配准得 C=E⁻¹，绝对位姿 = C ∘ 当前位姿
  - **自动标定**：`mode=calibrate`（`launch/reflector_calib.launch`），稳定簇（观测数/标准差门限）自动写成 `reflectors`

### 待办（**以本文档为准**，多路并行以此收敛；2026-11-25 决议）

| # | 事项 | 状态 | 说明 |
|---|---|---|---|
| T0 | 0.2.18 装机验证四步链路 | 已构建 | 贴地/锚定/桥接/zip-up（§2 状态机）+ 首次生成/二次加载工作图 |
| T1 | **反光板绝对约束** | 工程完成，待现场标定 | 节点/launch/config 已进包；**自带自动标定模式**（`reflector_calib.launch`：定位正常时走一圈，按 `curr_localization_pose` + lidar 外参把反光板转到 map 系聚类，输出 `~/.ros/reflector_calib.yaml`），无需人工量 xy；只剩现场跑一次标定 + 调 `intensity_min` |
| T2 | **overlay w 加权匹配**（固定物体权重更大，忽略动态） | 已实现，待验证 | 匹配目标按 `target_w_min` 过滤；ELite 式 4 的离散化 |
| T3 | **子图桥接 + 周期重锚 + zip-up** | 已实现，待验证 | 弱锚切子图（不重建）；每 50 帧对 overlay 探测；恢复后 zip-up 修正子图漂移（§4） |
| T4 | `anchorOk` → `static_support`/`cov_base` 口径统一 | 已实现，待验证 | 写图门控改为"非桥接 + cov_base 达标"；桥接期不写 overlay |
| T5 | 长走廊实测 + `max_keyframes` A/B（24 vs 40） | 现场半天 | cov_base 虚高风险；实测后再定 |
| T6 | ELite P1/P3（距离加权贝叶斯 hit/miss、overlap 分支） | **P1 已完成**（2026-11-27，§3.1）；P3 待定 | 底图小错可修（墙挪 ≥ inlier_dist） |

### 决议（2026-11-25，**以本文档为准**）

1. **现场配置收敛**：另一条工作流将现场改为 `map_maintainer: none`、
   `session_map.enabled: false`——与本方案冲突。**决议：现场按本方案收敛**
   （`map_maintainer: overlay` + `session_map.enabled: true`），否则计票雕刻/桥接
   均不生效，本方案只剩 w 过滤匹配一项可用。
2. **另一条工作流的交付物全部保留**：方向可观测性诊断（`evaluateObservability` +
   `[ObsProbe]`）、冻结逃逸、`map→odom` 预测位姿、写图位姿改用匹配位姿、
   `max_keyframes` A/B——它们与计票机制互补（可观测性诊断正是 P1 距离加权
   升级前的前置数据）。
3. **评分永不静默美化**：`dynamic_filter` 保持关闭；动态物干扰的解法是
   w 过滤/robust kernel，而不是删点改分。

### 决议：单一工作图文件（2026-11-25 晚，用户拍板）

**文件模型**（磁盘上只有两份相关文件，运行只读其中一份）：

```
map.pcd            原始稠密底图（如 6cm）。只读备份，永不修改，运行时不加载。
map.overlay.pcd    工作图 = 底图(0.3) + overlay，每个点带独立的 w 字段（2026-11-30 起；
                   更早的版本把 w 放在 intensity 里，仍能读）。
                   运行时的唯一数据源。1h 全量落盘一次，无变化不写。
```

1. **首次载入即生成工作图**：`map.pcd` 降采样到 0.3，每个体素赋初值
   `base_voxel_w`（128/255），写入独立的 `w` 字段 → 落成 `map.overlay.pcd`；
   本次会话也改用这张 0.3 图（和下次加载完全一致）。
2. **之后只加载工作图**：0.3 体素 + w 一体，不再加载稠密原图。
   （匹配本来也是 0.3：`local_map.voxel_resolution` / matcher 都是 0.3，
   其他消费方 FPFH 0.5、BBS 0.5、planar 1m 格，都在 0.3 之上。）
3. **不做增量日志**：删除 20s autosave、析构落盘、`map.pcd.overlay.pcd` 增量文件、
   `autosave_frames` 配置。代价：崩溃最多丢 1 小时学习量（几何不丢，
   `map.pcd` 永远在）。
4. **w 的持久化在工作图 PCD 自己的字段里**（2026-11-30 起：float `w` + `flags`；2026-12-26 起
   U2 再加 float `v` 与 `wm_version`）：不需要额外 sidecar；`w==0` 的点读入时剔除、落盘时
   直接不写 → 跨会话"删除"自动生效。intensity 始终是反射率（最老的一代 L0 例外：由加载路径
   识别后把 intensity 当旧的 w 读入并归零）。三代格式的识别与升级步骤见
   `docs/dev/slam-working-map-wv-upgrade.md`。
5. **底图网格与 overlay 同源**：落盘/首次生成都先降到 0.3，账本 ≈ 1:1 对应底图点，
   不复制第二份几何。
6. **原图更新的处理**：工作图 mtime 早于 `map.pcd`（同名地图被重新导入）→
   工作图作废，从原图重新生成。
7. **旧文件自动清理**：启动时删除旧版 `<stem>.overlay.map` 与 `map.pcd.overlay.pcd`。
8. **不改评分口径**：底图点仍参与 fitness；死亡体素（w=0）只从匹配目标剔除。
9. **体素回收时机**：删除时只记账（`m_pending_remove`），落盘时 `reclaim()`
   全量压缩一次（逐条删要扫整格点云，太贵）。
10. **待实测再定**：底图点（体素中心）与 overlay 点（扫描端点）可能落相邻体素，
    先靠"同帧先 carve 后 hit" + `override_base` 兜底；若实测残留，
    再把死亡体素膨胀到 26 邻域。`save()/load()`（overlay-only）保留为工具，主路径不用。

## 7. 与并行工作流的关系（重要）

现场 14003AO7 的配置由另一条工作流维护：`map_maintainer: none`、
`session_map.enabled: false`、`local_map: keyframe_submap`（窗口 24）。
该工作流交付了：方向可观测性诊断（`evaluateObservability`）、冻结逃逸、
`map→odom` 预测位姿、写图位姿改用匹配位姿 —— **与本方案互补不冲突**。

**决策点（需要确认）**：本方案要求现场开启
`map_maintainer: overlay` + `session_map.enabled: true`。
若现场保持关闭，则本方案只落地"w 过滤匹配目标"部分，计票雕刻部分不生效。

## 8. 参数速查（本方案相关）

| 参数 | 默认 | 说明 |
|---|---|---|
| `maintainer.persistency_unit` | session | w 计票单位（frame/view/session/day） |
| `maintainer.weight_scale` | unit | 下面这些 w 键的单位（2026-12-26）：unit = 0~1；legacy255（或不写）= 旧的 0~255，读入时除以 255。现场覆盖文件按它自己那一层的单位换算后再叠加 |
| `maintainer.persistency_hit_gain` | 8/255 ≈ 0.0314（旧刻度 8） | 满强度一票（观测正好落在地图点上）的 w 增量；随距离衰减到 0（§3.1） |
| `maintainer.persistency_sigma_hit` | 0.25 | 占据证据的距离尺度；1.2σ = 0.3 = `matcher.inlier_dist`（≤0 = 自动 voxel·5/6） |
| `maintainer.persistency_sigma_free` | 0.05 | 自由证据的距离尺度 = voxel/6（≤0 = 自动）；只有贴着地图点 6 cm 内经过的射线才算 |
| `maintainer.carve_stride` | 5 | 自由证据射线的抽样步长（按点序，相位逐帧轮转）；20 → 5（2026-11-27） |
| `maintainer.persistency_miss_confirm` / `_action` | — | **已不再读取**（2026-11-25 起 miss 与 hit 对称按计票单位计票），保留只为兼容旧 yaml |
| `maintainer.persistency_session_hours` | 12 | 会话超时换新（重置计票） |
| `maintainer.persist_hits` | 3 | novel 升格票数 |
| `maintainer.novel_min_cluster` | - | 最小簇 |
| `maintainer.delta_min` | 0.5 | 离底图多远算"新"。注意它 > `inlier_dist`(0.3)：墙面挪 0.3~0.5 m 时旧点衰减而新位置补不上（§3.1 已知边界） |
| `maintainer.base_voxel_w` | 128/255 ≈ 0.502（旧刻度 128） | 底图点（体素）的 w 初值；归零才会从目标剔除 |
| `maintainer.target_w_min` | 16/255 ≈ 0.0627（旧刻度 16） | 匹配目标里 overlay 点最低 w（固定物参与，动态/未确认忽略） |
| `w_anchor`（建议新增） | 128/255 | 可当锚的最低 w |
| `w_match_min`（建议新增） | 0 | 参与匹配的最低 w（0=不过滤） |
| `static_support_min`（建议新增） | 0.25 | 锚更新门限（LOCALIZATION_ANCHOR §4） |
