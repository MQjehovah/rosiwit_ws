# 定位工作图 W / V 升级开发任务书

交付对象为负责实现与验证的开发者。基线 `462ea4bc`。本文描述待实现行为，未修改 SLAM 代码。以下路径相对于仓库根目录，函数名优先于行号。

## 1. 本次交付边界

目标是让工作图记住几何的可信程度和反复变化的倾向，让会话子图在布局变动时维持局部跟踪。实现后，每张地图仍只有一个可更新的 `map.overlay.pcd`。原始 `map.pcd` 或 `map.xzmap` 只读。会话关键帧、局部子图、桥接快照、原始射线、未关闭访问、未入账候选及已删货位的历史只放内存。禁止增加旁路数据库、变化率文件、子图文件或持久化增量日志。

按以下范围交付，每阶段独立可编译、可测试。

1. 先实现单文件版本迁移和 W 等比例归一化。此阶段只改变表示，单独证明与旧算法决策一致。
2. 统一采集身份、写图权限和证据处理，修复候选计票、重复结算、错位写图和射线漏判。修复引起的行为变化单独验收。
3. 接入 V 的独立访问统计、长期锚资格、局部显隐、在线升降级与重启恢复。保留 W 原有的证据强度规则。
4. 接通独立稳定结构验证和会话桥接。先旁算评分，用回放通过后再启用影响长期写入的策略。不能通过降低全局 0.60 阈值或把联合目标高分当作写图授权来通过测试。

[原方案](slam-persistent-working-map-design.md)第 1、2、4、6 节提供场景和问题清单，[桥接设计](slam-session-map-bridging-design.md)提供防错锁要求。[讨论记录](引入变化率.md)只作背景。**数值、文件格式、状态位和迁移规则以本文为准。** 旧稿中的 64、128、255、±8 都是旧单位或测试向量。取消访问位串与访问计数字段，保留一个浮点 V。V 不参与硬删除步长，不加速穿透扣分。V 之外的组合分数不落盘。

## 2. 数据契约与数值模型

### 2.1 内存结构

修改 [map_model.h](../../src/rosiwit_slam/include/slam_core/map_model.h) 中的 `VoxelMeta`。建议追加成员以保护已有聚合初始化的字段顺序，逐个排查所有初始化点。PCD 使用命名字段序列化，不对结构体做裸内存拷贝。

```cpp
struct VoxelMeta {
    float w = 0.0f;       // 未播种占位。可信底图由 seedFreshMap 显式初始化
    uint8_t flags = 0;    // 原有位保留
    float v = 0.5f;       // 未知与否由 flags 判断
    // 保留既有常量，新增下表中的掩码和命名常量
};
```

讨论中的 W=0.5 是原始底图先验的近似值。通用默认构造不能赋 0.5，否则占位、新点和本应删除的记录都可能错误进入匹配。新底图默认显式用 `128.0f/255.0f`。保留 `points->size()==meta.size()`。新结构只在入账时领取一次首票。

| 位 | 语义 | 要求 |
| --- | --- | --- |
| 0x01 / 0x02 / 0x04 / 0x08 | kStatic / kDead / kDynamic / kNovel | 保留原意。kStatic 仅表示过 W 门。kNovel 跨重启保留，不能在重载时自动改成原图来源 |
| 0x30 掩码 | 0x00 未知，0x10 上次为空，0x20 占据待复核，0x30 连续占据 | 进入 V 更新前将后两态都解释为占据。状态升级不算翻转 |
| 0x40 | kVolatile，确认易变 | 独立滞回标记，与 kDynamic 分开 |
| 0x80 | kDrop | 仅用于压缩，禁止写入正式点 |

写标志使用掩码，不能整字节覆盖。所有者仍是 MapModel，维护器的体素索引按代表点下标读写完整 meta。用独立的表面代号处理同体素复现，不能让旧代号的删除事件误伤新点。仅在工作图追加 V，普通扫描和 SessionMap 点类型保持原状。

### 2.2 W 的等价归一化

W 是累计证据分数。保留旧距离函数、量化和饱和次序。公开模型、配置解析后的参数、回调、缓存和匹配输入全部使用 [0,1]。仅在集中封装的证据运算与旧格式适配器内使用旧整数格。建议新增无 PCL 依赖的 `include/slam_core/map_evidence.h`，包含量纲转换、计票、V 更新、资格纯函数，避免同一公式在多处复制。

| 用途 | 旧值 | 新值 | 说明 |
| --- | ---: | ---: | --- |
| 饱和上限 | 255 | 1 | 下限 0，降至 0 判死 |
| 原图初值、默认锚门、新结构默认匹配门 | 128 | 128/255 ≈ 0.5019607843 | 三个参数独立配置 |
| 底图匹配门、局部图默认 w_min | 64 | 64/255 ≈ 0.2509803922 | 使用 ≥ |
| 生产配置单次满票 | 8 | 8/255 ≈ 0.0313725490 | 无配置时的类默认值是 1/255 |
| target_w_min | 16 | 16/255 ≈ 0.0627450980 | 现有兼容参数，未接入的路径不要顺手新增一道门 |
| 旧配置显式 1 | 1 | 1/255 | 与新配置显式 1.0 严格区分 |

建议实现下列等价计算，先检查有限性与范围，再做数值转换。生产历史生成的分数应落在整数格上。

```text
gainTicks = lround(double(gain01) * 255)
step      = evidenceStep(distance, sigma, gainTicks)   // 保留原 logit 曲线、1.2σ 截断和 lround
oldTicks  = lround(double(w) * 255)
nextTicks = clamp(oldTicks + signedStep, 0, 255)
w         = float(nextTicks) / 255.0f
```

- 只在已确认的有效单位提交一次。命中取正、穿透取负，同一单位不能同时生效。零强度不改 W、不推进 W 版本。可靠同面命中即便量化为零，也阻止同一单位误删。
- 禁止把新 W 直接转换成 int、把归一化后的 gain 传给旧 int 形参、每次浮点累减后仅靠 `w == 0` 判死。128/255 连扣 16 次 8/255 必须精确归零，255/255 需要 32 次。
- 旧文件若含非整数的合法浮点 W，加载按原值除以 255 保留，纯读写不得取整。首次非零计票时兼容原行为，正票按旧 `int(old)+step` 截断，负票按原浮点减 step 再饱和。重建旧标度时仅对浮点往返误差内的近整数吸附，避免 127.999999 被截断。新增配置的增益小于半格且大于零时拒绝，其他非整格增益报告实际生效的格数。门限直接比较规范化浮点值。
- 旧 `match_w_min=0` 有即时提交的兼容测试。等价迁移阶段保留并测试各旧入口。统一策略阶段明确规定 0 仅关闭新点附加门，保留 64/255 基础门，线上和重启一致。需要旧即时升格行为时使用单独、明确的兼容开关，默认关闭并在升级说明中列出差异。

### 2.3 配置兼容

修改 [localization_stage_types.h](../../src/rosiwit_slam/include/slam_core/localization_stage_types.h)、[流水线配置读取](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L664) 和 ROS 配置。建议在 `localization.maintainer` 下增加显式单位标识。以下片段为生产配置迁移示例，保留没有列出的其他参数。

```yaml
localization:
  maintainer:
    weight_scale: unit
    base_voxel_w: 0.5019607843137255
    persistency_anchor: 0.5019607843137255
    match_w_min: 0.5019607843137255
    persistency_hit_gain: 0.03137254901960784
    target_w_min: 0.06274509803921569
    volatility_half_life: 8.0
    volatility_enter: 0.6
    volatility_exit: 0.2
    volatility_mode: observe
```

`weight_scale` 缺失或为 `legacy255` 时只转换 YAML 中显式出现的旧值。代码默认值已经归一化，禁止二次换算。旧参数为零时先还原旧版各自的默认或禁用语义。多个配置叠加必须在每层按自己的单位转换后合并，避免旧设备覆盖项被新模板误解。未知单位、越界、非有限、H≤0 或不满足 0≤exit<enter≤1 时拒绝该配置并报告具体键。禁止按数值大小猜测。0.60 覆盖率、米、角度、计票次数、相似度和反射率不做转换。

同步更新 [default.yaml](../../ros1_ws/src/rosiwit_slam_ros1/config/default.yaml#L1194) 和 [simulation.yaml](../../ros1_ws/src/rosiwit_slam_ros1/config/simulation.yaml#L293)，后者显式 1 保留原含义。检查 ROS2 及其他同名配置、ROS1 `assembly.cpp` 和 `ros1_slam_interface.h` 的 overlay_anchor_、示例配置、参数打印和调试上色。配置单位与磁盘版本相互独立。

## 3. 单文件读写和升级保护

### 3.1 格式选择

修改 [working_map_io.cpp](../../src/rosiwit_slam/src/algorithms/map_store/working_map_io.cpp)、同名头文件及 [map_model.cpp](../../src/rosiwit_slam/src/algorithms/map_store/map_model.cpp)。建议 `WorkingMapLoadResult` 增加 `format`、`needs_rewrite` 和可区分缺失、损坏、未知版本的状态。原有 legacy 布尔值只能作为兼容输出。PCD 按字段名、类型、COUNT 和版本识别，读取 PCLPointCloud2 后先检查，再分配对应的解码类型。

| 来源 | 识别 | 进入内存的行为 |
| --- | --- | --- |
| 原始底图 | 由原图导入入口确定 | intensity 是反射率，按配置播种，V 未知 |
| 历史工作图 L0 | 明确是工作图，只有早期字段，无 w、v、版本、flags | intensity 作为旧 W，除以 255，反射率缺失按原逻辑置 0，状态未知 |
| 现有工作图 L1 | 有 float w，无 v 和版本，flags 按已有格式读取 | W 只除一次 255，保留反射率和既有有效标志，新增状态位置零，V=0.5 |
| 新工作图 U2 | float w、float v、uint8 flags、uint8 wm_version，版本全为 2 | W、V 原样读取。新增状态位和 kNovel 必须往返一致 |
| 非法或不支持 | 版本不一致、未知版本、仅含部分新增字段、必需字段类型不符 | 拒绝按旧版猜测，报告路径与字段问题，禁止自动覆盖该文件 |

建议明确使用 `wm_version` 这个 PCD 专用字段以兼容现有 PCL 二进制读写，不依赖可能被转存丢弃的头注释。它只存在于序列化点类型中。相对 L1，每点 V 增 4 字节，版本增 1 字节，合计约 4.77 MiB/百万点，不含对齐和头部。内存大小以实测为准。保留 XYZ、反射率、法向、曲率、原有 w 和 flags 字段名。禁止根据文件最大 W 或单点 W 是否大于 1 判断版本。新文件 W=1 表示满分，旧文件 W=1 表示 1/255。

- 文件层先校验字段完整性、有效点数、XYZ 与 W 的有限性和量纲。W 非法时拒绝激活损坏工作图，不能按新底图补种。对历史零权重、kDead、kDrop 记录做显式剔除，防止复活。仅 V 单值无效时将该点 V 设为 0.5、状态未知、撤销学习锚资格、计数告警。不能由此解除既有易变隔离。禁止保存全空或半截模型覆盖正常工作图。
- `loadMap` 与 `setMapData` 两条路径均使用同一迁移结果。首次从旧图成功加载后标记待重写，即使没有新票也能在下一个允许保存的时间点升级。加载不算访问，不更新 V。原图更新引起的换图仍走已有新旧判断。版本不支持与文件不存在要区别处理，回退只读定位时不能触发初始工作图覆盖。
- [ROS1 map_convert.cpp](../../ros1_ws/src/rosiwit_slam_ros1/src/tools/map_convert.cpp) 有独立点类型，旧工具会把 intensity 当 W。复用核心解码与编码，仍需保留原有可选反射率补齐能力。收到 U2 时拒绝重复迁移或无损转存。排查所有直接读写 `map.overlay.pcd` 的工具。
- **降级限制**　旧二进制只查 `hasField("w")`，会把 U2 的单位分数当低分旧点。先升级所有读取端，验证后再开 U2 写入。切换前在部署系统外部留存可恢复的旧版本输入。回退必须恢复匹配的旧图和配置，或在离线工具中显式降级并声明 V 丢失。运行目录始终只有一份正式工作图。

### 3.2 保存一致性

当前 [mapSaveWorker](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L1526) 从 `ov_w` 重建 meta，这会丢掉 V 和状态。修改 [IMapMaintainer](../../src/rosiwit_slam/include/slam_core/i_map_maintainer.h)、维护器及流水线头文件，持久化路径将 `snapshotOverlayWeighted`、`m_save_overlay_w` 的纯 W 交接改为携带完整 meta 的工作图快照。纯 W 的调试接口可以保留，但不得作为保存输入。

1. 单写线程在已提交批次边界生成不可变快照，包含地图代号、保存版本、真实代表点、完整 meta 和有效代号。底图与新增点取同一时刻。可按块写时复制，禁止先取底图再用几秒后的实时账本拼接。若复用分片标注，分片必须只读同一冻结版本。
2. 逐点剔除死亡和过期代表点，按明确替换关系选胜者。相邻的前景和后墙不能因 `suppressNear` 半径被一起删掉。同一体素仍采用单代表点，竞争面暂留内存。点与元数据同序搬迁，禁止用哈希摘要相同代替体素坐标相等。
3. 后台写临时二进制 PCD，验证格式和点数，发布前在与切图互斥的短临界区内复核地图代号及路径，再原子替换。保存失败保留原文件及 dirty 状态。成功只确认被冻结的版本，不吞掉期间的新变化。临时文件不是运行数据源。禁止持地图锁做磁盘 I/O 或阻塞定位线程等保存。
4. `m_revision` 记录几何变化，`m_saverev` 覆盖 W、V 和标志变化，`m_target_rev` 覆盖匹配集合变化。只变 V 也必须可保存。评分权重另有版本或帧边界差量，不能因 W 饱和漏掉 V，也不能每票重建全图。

## 4. 证据、访问和会话结算

### 4.1 三种时间单位

| 单位 | 分配方式 | 结果 |
| --- | --- | --- |
| 原始扫描 | 采集端分配 `(map_generation,session_id,sensor_id,scan_seq)` | Localized 与 Merge 共享标识，禁止重复记账 |
| W 计票单位 | 默认 view，按连续局部运动 2 m 或 30°。保留 frame/session/day 现有配置 | 同一表面每单位一个净结果。重锚和历史帧出队不能推进视角 |
| V 访问 | 固定空间块的一次独立到访，跨多个 W 视角。每个表面分别聚合 | 每次访问最多产生一个可信占空结论，不同深度层分开 |

**建议首版访问划分**　使用固定地图坐标的分块索引，只对实际观察过的块建内存记录。可先回放 5 m 平面块，层内按三维体素及表面分开。首次可靠观测开启访问，此后稳定追踪。机器人到该块边界的最短平面距离超过该雷达有效学习半径加 2 m 且沿连续里程再行驶 2 m，才确认离开并关闭。下次可靠观测另开新访问。为长量程雷达单独配置学习半径，只统计该半径内的证据，半径初值随现场有效量程回放确定。边界来回抖动、无回波、掉帧、静止、跨日、任务名变化、重定位跳变均不能单独触发新访问。若路线从不离开，V 保持不动，记录未关闭原因，不能用每 N 帧代替。上述距离是待标定建议。

访问状态和区域缓存设有界容量。到达内存上限、失锁、切图、退出时未能闭合的访问丢弃，不能视为确认空闲。重启时缺少离开证明，已有历史的块先等待可信离开与再进入，再允许本次运行第一次比较。尚无历史的块第一次闭合只建立参照。若程序重启时已在学习区外，可用区外连续位移证明离开。任务段上游若能提供可核验的跨区证据也可复用。相同空间位置不同楼层、不同地图代号绝不能合并。

### 4.2 准入、去重与排序

对照 [MapPolicy](../../src/rosiwit_slam/include/slam_core/map_policy.h)、[Job](../../src/rosiwit_slam/include/algorithms/localization/maintainer/map_update_worker.h)、[队列](../../src/rosiwit_slam/src/algorithms/localization/maintainer/map_update_worker.cpp)、[SessionMap](../../src/rosiwit_slam/include/algorithms/localization/local_map/session_map.h)。建议增加共享观测引用，携带扫描 ID、原采集时间、W 单位、V 访问、桥接段、位姿版本、轨迹误差、可写区域、能否投 FREE、原始光束引用和最终准入结果。

- 区分“待核验、已入队、已聚合、已提交、已作废”。在单写线程验证版本、授权和去重。实时路径与 [mergeChunkLocked](../../src/rosiwit_slam/src/algorithms/localization/maintainer/overlay_map_maintainer.cpp#L1078) 调同一个入口。禁止 Merge 自动传 true、用历史位姿推进新视角或用当前时间重新计票。离开覆盖、任务结束、手动保存、强制清理均不能补发授权。
- 已提交的观测只释放引用。队列里已有的等待回执。未计入、仍在水位内且通过独立验证的才允许补交一次。丢帧、flush、回滚、换图有明确回执。关闭 W 单位和 V 访问前先核对水位。遇到缺帧的表面不接受孤立负票，不提交受影响的占空结论。已关闭单位和过期版本的迟到观测直接作废。
- 桥接前冻结既有可信目标和验证点，桥接期间的新点只供后续局部跟踪。不得给自己授权。回滚观察窗内禁止发布长期修改。仅对复核通过的帧、区域和可观自由度补交，按修正轨迹重算射线。没有历史光束时禁用 FREE，只有可信物理端点才能支持 HIT。未验证段超时丢弃。走廊退化、乘梯、假锁、切图继续服从原有禁写条件。
- 权限校验顺序为地图及轨迹版本有效、跟踪最终健康、模式允许、独立证据充分、空间授权、队列未重复。任何一项失败，不改 W、V、几何或已提交版本。旁算统计与正式提交分开，`maintainer.shadow=true` 不能被新逻辑绕开。

### 4.3 射线与表面

按[原方案第 4 节](slam-persistent-working-map-design.md#L89)实现光束分类。核心落点为 `prepareScan` 前的原始采集、`observeHits`、`rayCarve`、`applyFreeVotes`、`collectNovel`、`flushBuffer` 和历史结算。

1. 保留真实光心和最近可靠回波，按采样时间和外参变换到同一坐标系。去畸变后不重复施加外参。不能从过滤后的远点、降采样质心、世界拼接云反推无遮挡的射线。无束、多解、玻璃或无可靠首回波时保守跳过自由证据。
2. 令方向 u 为单位向量、真实回波距离 r、旧点投影 s、横距 d。DDA 遍历并查相交邻格，用点到光束的精确距离判断。旧面在回波前且超过保护带、横向误差合格、有可靠穿透时才收 FREE。沿途可以穿过多个已消失面，不能被地图第一层截断。端点同面收 HIT，否则独立收 NEW。后方只记遮挡，对应视角临时屏蔽，不能扣分。未观察区域保持未知。
3. 先按原 σ_hit=0.25 m、σ_free=0.05 m、末端保护 0.30 m 及原方案误差条件回放。单帧方向遮挡按预测位姿处理，最终负票按可信位姿重算。对工作图和会话历史一起按方向过滤，避免子图把旧面加回来。不得改动导航栅格清障逻辑。
4. 观测索引包含低 W 和易变但仍存活的表面。过滤死亡代号并继续查询其他邻点。0.30～0.50 m 之间的移动结构进入替换候选，不能被旧 `delta_min` 排重锁死。墙面后移有穿透才退旧，前移只遮挡旧面。同一体素只能暂留一个长期代表点，没有替换证据时保留旧代表点。
5. 按单位聚合最强同面 HIT 和最强有效 FREE，再结算。可靠同面 HIT 阻止误扣，无法消解的强冲突为 UNKNOWN。禁止先扣到 0 再等同单位命中补救。新增候选用与 W 相同的视角键，连续可见跨 3 个合格视角可入账，同一视角遮挡闪烁不加票。第 3 次只给一次首票，先前候选票不补投。

## 5. V 的唯一更新规则

### 5.1 访问结论

每个已授权的访问按空间位置和深度层汇总，不以 W 的升降、是否有点、是否在匹配目标、帧数或扫描顺序代替占空观测。建议回放起点为至少两个独立且有几何基线的有效视角支持同一结论。两个方向均有可信强证据且矛盾时，本次结论未知，暂时撤下其锚资格，不改已提交的 V 和上次状态。一个视角被挡不否决另两个方向的可信直观证据。

```text
if 无授权或未关闭或已处理或本次未知:
    return unchanged

old = decodeState(flags)
if old == Unknown:
    nextV = 0.5
else:
    changed = occupied(old) != occupied(now)
    r = exp2(-1.0 / H)
    nextV = clamp(r * v + (1 - r) * double(changed), 0, 1)

if now == Free:                         nextState = Empty
else if old in {Occupied, Confirmed}:    nextState = Confirmed
else:                                   nextState = Occupied

if nextV >= enter:                      volatileFlag = true
else if nextV <= exit and 多方向一致:    volatileFlag = false
else:                                   volatileFlag = previousFlag
commit(nextV, nextState, volatileFlag, visit_id)
```

H 表示有效比较次数的半衰期，建议 8。初始化时用 double 算衰减系数，持久化和内存均为 float。首次访问只建立参照，未观察、等待、遮挡、丢帧、重启都不推动衰减。V 表示每次可信比较的翻转倾向，不能反推出实际每小时变化次数或访问置信区间。两次有效访问之间的未观测变化无法恢复。

**删除与复现**　最后一次 FREE 可能把 W 一步扣至 0。移除几何前必须把该位置及深度层的 V、状态和未闭合访问转交有界内存记录，待访问闭合、核验通过再更新。继续对该关注区域测试穿透，不依赖仍有活点。原位置同层复现时继承已确认的变化统计，W 从首票开始，复核前不作锚。复现不得把前景统计转移给后墙。缓存淘汰、换图或重启后无点就没有持久记录，按未知重新学习，不写占位点。空闲历史在重启后丢失是本方案明确接受的边界。

### 5.2 资格判定和匹配权重

在 `map_model.h` 或独立策略头中集中定义以下谓词，加载、运行时、重建、导出使用同一套语义。

| 判定 | 通过条件 |
| --- | --- |
| 存活 | 几何有限，0<W≤1，代表点当前有效，无 kDead、kDrop |
| 长期工作图可匹配 | 存活，底图 W≥64/255，新点 W≥max(64/255,match_w_min)，无生效的易变隔离。局部显隐再做额外筛选 |
| 学习锚候选 | 可匹配，W≥persistency_anchor，V≤exit，状态 Confirmed，非易变，无近期冲突，来源早于待核验段 |
| 原图冷启动 | 只有既有可信底图允许走既有先验验证路径。V 未知的点不能作为新增低 V 锚。旧图缺乏来源证明时禁止据此开启大变化区新写门 |
| 局部临时结构 | 会话子图可短时使用，不得贡献独立全局验证分，不得用自己的高分授权写图 |

可信穿透先暂停当前锚资格，不等待 W 归零或 V 升高。连续为空时 V 也会趋零，状态 Empty 必须始终排除。仅状态从 Occupied 进入 Confirmed 仍需检查 V。冷启动时先验定位保持可用，避免所有点 V=0.5 导致整张原图失效。

- 保留原始覆盖率、原 W 支撑率、独立稳定锚支撑率和联合子图分。建议新增诊断 `Q=W*(1-V)^2`，按点动态计算。未学习的点不计入学习锚统计。没有有效锚、分母为零或权重通道缺失时报告未知，禁止作为授权成功。
- [registration_metrics.cpp](../../src/rosiwit_slam/src/algorithms/localization/registration_metrics.cpp#L67) 现有 `w_support` 是邻点权重加权的覆盖率，旧 `inl128` 指标按固定 128/255 比较。给它换单位时保持口径，不把 Q 偷换成 W。GICP 传入并行数组不代表优化器已按 Q 加权。首版 Q 用于旁算和复核，不改配准残差。若增加通道，用同一索引完成裁剪、过滤、降采样、缓存交换和长度校验。
- 分开建立纯稳定结构验证视图和联合跟踪视图。独立验证用冻结的可信点、未被临时掩码缩小的验证扫描、固定采样规则和空间留出，报告有效点数、可见稳定结构覆盖、法向分布、跨度、次峰差和运动残差。禁止只统计已命中的点。总分 0.4 不能推断地图变化恰为 60%。仅一堵平行墙、重复货架多解或无独立约束时，拒绝新写门。
- 以当前 `anchorOk`、`base_unhealthy`、MapPolicy 和重锚回滚机制为基础增加独立分支。原写门保持原义。大变化分支必须满足原有禁写条件均未触发、独立验证连续通过、误差预算未超限、回滚窗已结束，且只授权核验通过的区域。参数未标定时保持新写门关闭。没有独立支撑时只允许有界局部桥接，超过时间、里程或误差预算后转降级或重定位。
- `volatility_mode=off` 保留已存状态、不学习、不用 V 调整原匹配。`observe` 在内存旁算新 V 和资格，对新状态不做生产提交，不改变原定位和写门。`apply` 才发布 V、标志与资格。试算器不得经保存钩子写回旁算结果。新写门另设默认关闭的开关，不能由 apply 隐式打开。切换模式时作废临时结果，恢复已提交版本。

## 6. 代码改动清单

核心路径相对于 [src/rosiwit_slam](../../src/rosiwit_slam)，定位实现位于 `src/algorithms/localization/`，同名接口位于 `include/`。

| 编号 | 文件或函数 | 实现与容易漏掉的行为 |
| --- | --- | --- |
| D1 | `include/slam_core/map_model.h`、`src/algorithms/map_store/map_model.cpp` | 添加 V 与状态工具，统一门限。检查 push、clone、syncMeta、filterMinWeight、downsampleVoxel、suppressNear。调试 intensity=W 只允许在副本上执行 |
| D2 | `working_map_io.h/.cpp`、ROS1 `map_convert.cpp` | 三代工作图解码、正式 U2 编码、非法版本保护。旧文件夹与原图入口分离，测试旧图只有 0、1 和新图全是 1 两种极端情况 |
| D3 | `localization_stage_types.h`、`localization_pipeline.cpp` | 查 getv<int>、默认构造、配置校验、seedFreshMap 的 int 形参及两条加载路径。保留角度、帧数和所有非 W 指标的原单位 |
| D4 | [overlay_map_maintainer.cpp](../../src/rosiwit_slam/src/algorithms/localization/maintainer/overlay_map_maintainer.cpp#L421) 及头文件 | setBaseMap、voteHit、observeHits 两套加分，applyFreeVotes 扣分，getOverlayLocked、persistencyCoverageLocked、annotateCloudWithW、annotateBaseWeightsRange、buildWeightedXI、snapshotOverlayLocked、promoteIfConfirmedLocked。移除 W 直接转 int 和默认 128 回填。persistencyAt 改浮点并保留缺失语义，或另加可空查询并限定旧函数仅测试使用 |
| D5 | `collectNovel`、`ensureBaseIndex`、`killVoxelLocked`、`compactCells` | 统一视角号、访问状态、活点索引与删除代号。pose_graph 路径、候选聚类、缓存回放同样受准入和去重限制。禁止按距上次命中帧数增加独立票 |
| D6 | `i_map_maintainer.h`、`map_update_worker.*`、`session_map.*`、`settleSubmap` | 观测引用、版本、授权、回执、水位、有界缓存、回滚与结算。必须覆盖所有 Merge 来源，不得只改逐帧入口 |
| D7 | [keyframe_submap_provider.cpp](../../src/rosiwit_slam/src/algorithms/localization/local_map/keyframe_submap_provider.cpp#L68)、`buildStoreFromWorkingMap`、`buildAnchoredTarget` | 去掉写死的 128 和无来源的 intensity 兜底。真实关键帧与虚拟分块都按当前代号及匹配资格过滤。旧缓存剔除失效点，新表面重新升格只插一次 |
| D8 | `registration_metrics.cpp`、`matcher/gicp_matcher.cpp`、`anchorOk`、MapPolicy | W 的单位转换和 V 的资格判断分开。核查后台 fresh matcher、同步目标、联合目标、纯底图探测、全局重定位和 Store 路径，缺少新通道的消费者不得授权新分支 |
| D9 | `mapSaveWorker`、保存分片、`snapshotBaseModel`、`snapshotOverlayWeighted` | 保证完整 meta 同版本交接，防止新增结构保存时只剩 W。几何空变更也能写回 V。同步地图更新线程和切图取消逻辑 |
| D10 | ROS1 配置、ROS2 同类参数、调试接口与工具 | 明确日志和点云颜色的新范围，保持 intensity 反射率。单独列出仍需要 0～255 的外部消费端，限于边界转换且注明单位 |

**升降级必须双向传播。** 维护器当前只有升格回调。改为带地图代号、代表点代号、空间块、前后资格和版本的增删改通知。单写线程提交后发布，避免持锁回调引发锁顺序问题。退出匹配或锚资格立即通过有效性过滤生效。旧 KD 树若无法删除，先拦截旧结果并后台重建受影响的局部块。查询最近点被过滤后继续查询其他有效候选。目标与配套权重同版本交换，旧后台请求若覆盖已变区域则丢弃重建。尚未更新的 Store 或重定位库不得继续作为独立证据。

## 7. 分批提交与回归验收

| 批次 | 改动范围 | 完成条件 |
| --- | --- | --- |
| P0 基线 | 固定一份旧工作图、原始扫描、参数和回放轨迹。先跑旧测试，记录每单位 W、目标点集、门控原因和保存重载结果 | 记录已有失败和环境缺项，不把无测试当通过 |
| P1 单位与格式 | D1～D4 的数值部分、D7～D10 的单位和完整读写。V 只读写，策略关闭 | 旧整数票的决策等价。除已列明的修复，归一化前后升格、拒绝、删除序列一致。旧图首次加载与 U2 重启后结果一致 |
| P2 证据链 | D4～D6，先离线对比射线与去重，再接入正式更新 | 重新定义的 W01～W07 行为有独立用例，无历史重复投票、遮挡误删及回滚污染 |
| P3 变化学习 | D4～D10 的 V、状态、资格、存盘、升降双向刷新 | observe 无副作用。apply 开启后，W 饱和、V 单独变化、重启复现及缓存滞后测试通过 |
| P4 大变化区 | 独立锚旁算、桥接、分段复核、误差预算与故障回退 | 通过实车数据回放并完成错误假设注入，才允许单独开放新增写门。保留控制开关和回退步骤 |

### 7.1 必须执行的测试

更新 [工作图 IO 测试](../../src/rosiwit_slam/test/test_working_map_io.cpp)、[模型测试](../../src/rosiwit_slam/test/test_map_model.cpp)、[维护器测试](../../src/rosiwit_slam/test/test_overlay_map_maintainer.cpp)、[权重通道测试](../../src/rosiwit_slam/test/test_w_channel.cpp)、队列、SessionMap 和流水线测试。建议新增 `test_map_evidence.cpp` 和 `test_working_map_visits.cpp`。保留原始旧格式样本或独立旧结构写入夹具，禁止用新版 writer 自产的文件冒充旧格式。

| ID | 输入 | 必须断言 |
| --- | --- | --- |
| T01 | W 从 0 至 255，正负步长 0～8 穷举 | 256×17 个有符号组合，归一化后还原整数完全一致。63/64、127/128、254/255 两侧门限正确。无效输入不触发补种 |
| T02 | W=128、255 正中穿透，横距 0.02、0.03、0.04、0.05、0.058 m | 满票分别 16、32 次归零。σ_free=0.05 时横距样例单次分别扣 6、4、2、1、0 格。0 格不扣、不伪造一次翻转 |
| T03 | 旧 YAML 键缺失、显式 1、显式 8、新 YAML 显式 1，旧图配新配置及反向组合 | 各自按单位转换一次，simulation 保持原语义。单位冲突、非法半衰期和越界拒绝。非 W 门限原值不动 |
| T04 | L0、L1 只有 W=1、L1 非整格、U2 满权重，反射率与 W 刻意不同 | 旧 1→1/255，新 1→1。L1 反射率、法向和来源保持，L0 不伪造反射率。两次重存不再缩小。原图不误读成 L0 |
| T05 | 缺字段、版本混用、非法 W/V、空模型、点与 meta 数量不符 | 按第 3 节失败或局部降级。原正式文件字节不变，不能因加载异常用原图自动覆盖。V 未知不发锚资格 |
| T06 | H=8，首次占据后再 8 次同态或 8 次交替，序列 00001111 与 11110000 | 初值 0.5，同态 0.25，交替 0.75，互补序列均约 0.336626，末态相反。误差≤1e−6。复核状态切换不额外计翻转 |
| T07 | 连续稳定占据、持续为空、长期遮挡、同次访问内反复开合 | 11 次同态比较后从 0.5 降到约 0.192776。持续为空仍禁锚。遮挡不改变任何长期分数。冲突不推进访问比较 |
| T08 | 静止重启、任务切换、重复 Merge、队列丢帧、乱序回放、回滚、跨图晚到 | 同一观测只贡献一次，重启不创建有效比较。缺失批次无孤立负票。旧图和不可验证段提交数为 0 |
| T09 | 3 m 货挡 8 m 墙，搬走露墙；2 m 和 4 m 旧面，7 m 回波、9 m 旧面 | 首例遮挡期墙 W/V 不变，搬走后同束旧货 FREE、远墙 HIT 或 NEW。第二例前两层符合条件可扣，9 m 不扣。侧视可恢复 |
| T10 | 墙前后移 0.40 m，旧点死亡后原位复现，邻格擦边、平墙、玻璃、近点被滤掉 | 替换候选不被死 KD 点阻挡。无真实穿透不删除后墙。跨格平移测试距离不变。不同表面不共享 V |
| T11 | 同一新面连续 3 个合格视角、原地闪烁、同单位内 FREE/HIT 交换顺序 | 连续跨视角能入账，原地不增票。两种顺序同结果。5/10/15 Hz 同轨迹同有效证据给出相同决策 |
| T12 | W 饱和只变 V、kNovel 从 128 降至 120、底图从 64 降至 56、同点再升格 | 元数据保存版本递增。各消费者退场和恢复一致，无重复点。重启后匹配点集合及状态与已提交版本相同 |
| T13 | 已删位置同层复现、重启复现；保存时换图、替换代表点、模拟写入失败 | 本次运行可继承 V，W 重建。重启无点历史未知。旧几何不复活、不跨图发布，失败可重试。只产生一个正式工作图，无会话文件 |
| T14 | 原图整体 0.40、子图 0.99，真实稳定锚足够与一排货架错位两个回放 | 前者通过独立几何检查后方可核验该段。后者拒绝长期写入，预算超限后明确降级，回滚无 W/V 污染 |
| T15 | off、observe、apply，及新写门关闭、走廊、电梯、失锁 | off 保留已存 V，observe 生产结果等于同版本 off，apply 仅在授权时提交。任何模式都不能绕过禁写条件 |

有意修正原测试中的旧假设，尤其是 `VotesPerViewNotPerFrame`、`SettledKeyframesAdvanceViewAndFrameVotes` 和 `MatchWMinZeroKeepsImmediateCommit`。先保留 P1 等价结果，再在独立提交中补新旧行为对照与变更原因。不能简单放宽断言、删除回归用例或把所有旧数值批量替换。

### 7.2 构建与验证命令

在装有依赖的 Linux 环境从仓库根目录执行。核心 [CMakeLists.txt](../../src/rosiwit_slam/CMakeLists.txt#L180) 以顶层项目启用测试，需 GTest。新增 test 文件后重新配置。独立构建不包含 ROS1 的 catkin 用例。

```bash
build_dir=$(mktemp -d)
cmake -S src/rosiwit_slam -B "$build_dir" -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build "$build_dir" --parallel 2
ctest --test-dir "$build_dir" -N
ctest --test-dir "$build_dir" --output-on-failure -R 'test_(map_evidence|working_map_visits|working_map_io|map_model|map_files|overlay_map_maintainer|w_channel|map_update_worker|session_map|slam_pipeline)$'
ctest --test-dir "$build_dir" --output-on-failure
git diff --check
```

检查测试清单确实含新增目标。旧版 CTest 不支持 `--test-dir` 时进入构建目录执行。另在仓库原有 ROS1 工作区运行 [test_working_map_save](../../ros1_ws/src/rosiwit_slam_ros1/test/test_working_map_save.cpp) 和 [test_fitness_base_background](../../ros1_ws/src/rosiwit_slam_ros1/test/test_fitness_base_background.cpp)，验证实际异步保存与重载。用离线副本验证 map_convert。若现场没有数据或依赖，交付中列明未执行项，不能以公式验证替代集成测试。

### 7.3 回放和交付物

使用相同输入分别回放旧版本、P1、P2、observe 和 apply。每组从相同初始地图副本开始。针对指定体素输出观测 ID、计票单位、访问号、表面代号、投影距离、判定及拒绝原因、W/V 与状态前后、版本、目标应用时刻和保存版本。常态只保留汇总与有界抽样。

- 确定性反例要求遮挡误删、重复计票、跨图污染、错误段入账全部为 0。核对新表面局部可见时间、长期确认视角数、旧面退场距离、易变解除时长及重启一致性。
- 以原有 10 Hz、4 GB 设备为目标，记录跟踪与后台线程 P50/P95/P99、RSS 峰值、待处理数、丢弃原因和保存耗时。建议以跟踪 P95 较基线增幅≤10% 为回放目标，超预算先限制后台工作量，禁止放宽证据门控。
- 最终提交须列出变更文件、各批次测试结果、迁移前后样例、运行时开关、已知未覆盖路径、设备回放结论与回退步骤。若实车未验证，不得宣称已解决 40% 以上变化场景，新增写门维持关闭。

## 8. 可直接交给 GLM 的执行指令

> 请以本文件为开发合同，先读第 1～3 节及引用代码，再按 P0～P4 依次实现，每批独立验证。优先保证单工作图、会话子图纯内存、旧 W 等价迁移、真实射线和同一观测一次提交。不要直接放宽 0.60 门限。不要把低 V 当作存在证明，不要把未验证子图直接合入工作图。完成代码、配置、迁移、测试和回放说明，按 T01～T15 报告已通过和未验证的项目。保留工作区已有改动，不修改生产地图。
