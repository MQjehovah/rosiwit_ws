# 长走廊定位代码审查与修复交接

**建议先处理 L01～L05。** 它们影响默认路径的重锁、退化保护和判丢。启用多假设模式前先修 M01～M03，尤其要用远离地图原点的样本验收。暂不建议通过降低重锁分数线、放宽判丢或切换模式处理现场问题。

审查基线为 HEAD `85c53151` 加本地工作区改动，链接行号对应审查时的文件。以下为静态审查和公式核算，复现步骤均为建议测试；2026-12-25 已完成 L01～L09、M01～M03 的代码修复，并补充/扩展对应 C++ 回归测试。P1 表示可能给出错误位姿、错过重锁或解除保护，P2 表示特定输入下误判、确认中断或性能问题。优先级按潜在影响排序，现场发生频率未知。

## 处理状态（2026-12-25）

| 编号 | 状态 | 主要修复与验证 |
|---|---|---|
| L01 | 已修复 | 重锁采纳改为机器人自身位移分解（纵向/横向/高度/倾斜），只应用纵向平移与绕当前车体 yaw；`test_corridor_relock` 覆盖地图原点 0/±350m、横向/高度/倾斜异常。 |
| L02 | 已修复 | 走廊退出/跳变时清提交时间与里程，每段独立；`corridorRelockSubmitDue` 覆盖普通退出再进入。 |
| L03 | 已修复 | 任务/结果携带走廊段编号与位姿参考版本；退出、重锚、换图时 `cancel()` 并推进版本；`corridorRelockResultCurrent` 覆盖旧段/旧位姿/旧图/超时。 |
| L04 | 已修复 | `MatchResult` 增加平移可观测性有效标志，GICP 仅在真正算出时置位；走廊状态机、重锁提交、多假设 3D 更新均检查该标志；`test_corridor_monitor` 覆盖未知帧不退出、真实各向同性可退出。 |
| L05 | 已修复 | 只有完整采纳的强锚才置 `m_abs_strong`；弱轴注入不再豁免整帧判丢；`test_localization_consensus` 覆盖。 |
| L06 | 已修复 | Normal 恢复清旧里程，未收敛/未知帧打断恢复计数，Suspect→Corridor 要求当前帧退化；`test_corridor_monitor` 覆盖。 |
| L07 | 已修复 | 弱轴先与上一帧符号对齐再计算残差，结果返回对齐后的轴供注入；`test_localization_consensus` 覆盖反号。 |
| L08 | 已修复 | 重复/倒序时间戳不增加确认次数、不覆盖运动参考；`test_localization_consensus` 覆盖重复时间戳与后续新观测确认。 |
| L09 | 已修复 | 栅格键改为 `uint32_t` 转换后组合，消除负数左移 UB；`test_corridor_relock` 覆盖四象限/负一/零。 |
| M01 | 已修复 | 四条注入路径统一使用 `corridorLocalProjection` 局部坐标；`test_corridor_longitudinal_belief` 覆盖原点 0/±350m/斜轴。 |
| M02 | 已修复 | 大修正要求两份有效残差且显著改善；非法轴向方差跳过并断开释放计数；`test_corridor_longitudinal_belief` 覆盖。 |
| M03 | 已修复 | 3D 拒绝/未收敛/未知帧不推动后验、不释放；一致性用更新前均值；`corridorBeliefReleaseReady` 覆盖释放条件。 |

验证：`test_corridor_relock` 6 项、`test_corridor_monitor` 16 项、`test_localization_consensus` 21 项、`test_corridor_longitudinal_belief` 13 项、`test_slam_pipeline` 14 项、`test_gicp_localization` 7 项、`test_base_reanchor_arbiter` 15 项、`test_ekf_directional_fusion` 17 项通过。未做录包/实车验证。

[ROS1 默认配置](../../ros1_ws/src/rosiwit_slam_ros1/config/default.yaml#L842) 使用 `legacy`，开启 2D 辅助、沿轴重锁、走廊纯工作图和禁写。默认[匹配器](../../ros1_ws/src/rosiwit_slam_ros1/config/default.yaml#L508)为 fast_gicp，[融合器](../../ros1_ws/src/rosiwit_slam_ros1/config/default.yaml#L538)为 ESKF。部署时须以实际加载参数为准。下文的“纯工作图”排除会话子图，仍可包含已提交结构。

## 一、默认路径及共用逻辑

### L01 · P1 · 重锁限幅受地图原点影响，且未限制横向修正

[精配输出](../../src/rosiwit_slam/src/algorithms/localization/corridor_relock.cpp#L202) 计算 `t_corr = p_best - R_corr * p_guess`。[采纳条件](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L3582) 用其模长与默认 4 m 比较。这个量包含绕地图原点的旋转项，不能代表车体在提交位置的实际位移。精配还允许全姿态变化，通过后整个位姿都被更新。

- **复现**　设弱轴为 X，精配比初值沿轴前进 0.5 m、偏航 1°，其他门均通过。初值在 (0,0) 时模长为 0.50 m，移到 (350,0) 后约为 6.13 m，同一局部修正被拒。反过来，纯横移 2 m、零偏航时沿轴量为 0，也能通过当前几何门。
- **修复与验收**　保存提交点实际位移，分解纵向、横向、高度并限制倾斜。若产品只允许沿轴重锁，仅应用纵向分量。若保留偏航，继续用刚体变换传播到当前时刻，另检验当前点实际位移。整体平移地图后采纳结论应一致，纯横跳、倾斜异常应被拒。

### L02 · P1 · 上一段走廊的提交里程会阻塞下一段搜索

[正常退出](../../src/rosiwit_slam/include/algorithms/localization/corridor_monitor.h#L164) 清零 `m_travel`，[流水线切换](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L6570) 没有同步清除上次提交里程。[提交门](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L3863) 仍拿两者相减。成功重锁和完整重置另有清理，普通退出未覆盖。

- **复现**　A 段在 28 m 提交，结果未被采纳。正常退出后进入 B 段，间隔已超过 3 s，纯工作图有效且线程空闲。B 段走到 3 m 时差值为 −25 m，按默认门限要到 30 m 才能再次提交。短走廊可能整段没有搜索。
- **修复与验收**　每段走廊独立记录提交时间和里程，首次有效纯工作图可提交。覆盖普通退出再进入、单帧跳变清里程、成功重锁三种情况，保留同段内的频率限制。

### L03 · P1 · 异步结果可能在退出走廊或重新定位后生效

[任务提交](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L3870) 只附带地图代号。[重置](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L3625) 只能取走已完成结果，[后台线程](../../src/rosiwit_slam/src/algorithms/localization/corridor_relock.cpp#L118) 可在重置后才发布旧结果。[消费端](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L3564) 检查地图代号、定位状态、时效和分数，缺少走廊段及位姿参考版本校验。采纳会[重置先验和融合器、关闭活动子图](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L3801)。

- **复现**　用可阻塞的模拟匹配器暂停任务，同图内让状态连续恢复退出，保持 LOCALIZED，在 2 s 有效期内放行高分结果。再测退出后马上进入另一段，单查当前是否为 Corridor 也挡不住旧结果。
- **修复与验收**　给任务和结果携带走廊段编号、位姿参考版本。退出、人工设位、其他来源重锚或回滚时作废旧任务。过期结果不得改位姿、重置融合器或关闭子图，同段有效结果仍可用。与 L02 共用生命周期管理。

### L04 · P1 · 未测得平移可观测性会被当成已恢复

[MatchResult 默认值](../../src/rosiwit_slam/include/slam_core/localization_stage_types.h#L105) 把未计算和各向同性都表示为 `trans_ratio=1`，弱轴默认为 X。[GICP](../../src/rosiwit_slam/src/algorithms/localization/matcher/gicp_matcher.cpp#L343) 仅在有效点数和特征分解满足条件时填写指标，跳过后仍可[返回收敛](../../src/rosiwit_slam/src/algorithms/localization/matcher/gicp_matcher.cpp#L382)。[状态机](../../src/rosiwit_slam/include/algorithms/localization/corridor_monitor.h#L117) 只看收敛和比值，默认 1 高于退出线 0.15。

- **复现**　先进入 Corridor，再输入 10 帧 `converged=true`、平移指标未填写的结果。当前会退出，导致[走廊禁写条件](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L6596)解除。实际写图仍有其他门控。未测得的 X 轴也可能被拿去搜索。
- **修复与验收**　增加独立的平移可观测性有效标志，在求解成功处赋值。未知帧不作为恢复证据，不用占位轴发起重锁。测试未知连续 10 帧不退出，真实各向同性连续 10 帧可退出。多假设的 3D 更新也应检查该标志。

### L05 · P1 · 只修正纵向的 2D 观测能清零全局判丢计数

[绝对观测策略](../../src/rosiwit_slam/include/algorithms/localization/localization_consensus.h#L46) 在非电梯走廊只允许弱轴更新。[融合分支](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L5630) 却在区分全量和弱轴之前设置 `m_abs_strong = abs_strong`。该标记能通过[种子复核](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L6952)，也能让[不健康计数](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L7044)清零。小协方差不代表本帧实际约束了横向和航向。

- **复现**　在 legacy 走廊内连续提供沿轴残差 0.3 m、平面标准差 0.10 m、航向标准差 0.03 rad 的同向观测，满足两帧确认，同时令 3D 持续不健康且轴有效。观察每次弱轴注入后 `m_unhealthy_streak` 是否归零。
- **修复与验收**　区分全位姿强锚和纵向有效观测，仅实际采纳的全量强锚可豁免整帧判丢。验证横向持续失配时能按有效耐心值判丢，电梯全量强锚仍可维持定位。

### L06 · P2 · 退化里程跨正常路段累加，连续帧计数可跨失败帧

[更新逻辑](../../src/rosiwit_slam/include/algorithms/localization/corridor_monitor.h#L123) 在 Normal 收到恢复帧时清退化帧数但保留里程。未收敛帧也不会打断已有恢复计数。Suspect 达到里程后，即使当前帧不退化也能进入 Corridor。

- **复现**　先给一帧正常基准，沿 X 每帧走 0.25 m，连续 8 个退化帧后再给 20 个恢复帧。随后原地给 11 个退化帧，旧的 2 m 足以触发进入。另测走廊内 9 个恢复帧、1 个未收敛帧、1 个恢复帧，当前会退出。
- **修复与验收**　Normal 确认恢复时清掉前段里程。无效或未收敛帧打断连续恢复计数，明确中间比值的滞回规则。原地退化应最多进入 Suspect，恢复需满足连续帧要求。

### L07 · P2 · 弱轴特征向量反号导致 2D 确认不断重启

[GICP](../../src/rosiwit_slam/src/algorithms/localization/matcher/gicp_matcher.cpp#L351) 直接取最小特征值的特征向量，正负号都合法。[确认器](../../src/rosiwit_slam/include/algorithms/localization/localization_consensus.h#L166) 用有符号点积小于 0.985 判断转弯，反号时点积为 −1，清空历史。

- **复现与验收**　固定世界系残差 (+0.4,0) m，弱轴交替 (+1,0)、(−1,0)。当前每次只有一次确认。先将轴与前次方向对齐，再计算有符号残差，注入时也要使用一致的轴。第二个独立观测应确认并向 +X 修正，真实 90° 转弯仍需重新确认。

### L08 · P2 · 同一时间戳能重复满足两帧确认

[回调](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L7798) 保存最新观测。[运动检查](../../src/rosiwit_slam/include/algorithms/localization/localization_consensus.h#L193) 只在时间递增时执行，[连续确认](../../src/rosiwit_slam/include/algorithms/localization/localization_consensus.h#L215) 却允许时间相等。若同一条消息分两次到达并分别被消费，就可能被当成两次证据。

- **复现与验收**　连续两次传入同一时间戳、同向 0.4 m 残差和相同估计值。默认第二次即可更新。按来源去重，重复或倒序观测不能增加确认次数或覆盖运动参考。另测下一条真实新观测能够确认，时间轴重置后可恢复。

### L09 · P2 · 重锁粗筛的负栅格索引触发 C++17 未定义行为

[栅格键](../../src/rosiwit_slam/src/algorithms/localization/corridor_relock.cpp#L22) 对有符号 `ix` 左移 32 位。[点坐标](../../src/rosiwit_slam/src/algorithms/localization/corridor_relock.cpp#L40) 相对搜索中心计算，负数是正常输入，工程使用 [C++17](../../src/rosiwit_slam/CMakeLists.txt#L14)。

- **修复与验收**　先把两个坐标分别转换为 `uint32_t`，再用 `uint64_t` 移位和组合，键类型保持一致。覆盖坐标四象限、负一和零的邻格查询，用 UBSan 验证无负数左移报告。

## 二、仅影响 `multi_hypothesis` 的问题

### M01 · P1 · 纵向后验使用局部坐标，注入时却减去世界坐标

[激活时](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L3656) 记录局部原点，预测、[2D 观测](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L5520)和 3D 观测都按 [局部投影](../../src/rosiwit_slam/include/algorithms/localization/corridor_longitudinal_belief.h#L38) 计算。四处注入却直接使用 `p·axis`，涉及接受帧的 [ESKF](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L6322) 和 [direct](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L6402)，以及拒绝帧的 [direct](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L6460) 和 [ESKF](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L6477)。

- **复现**　原点 (−350,0)，轴 (+1,0)，当前位置 (−349,0)，后验均值 1 m 且已置信。正确残差为 0，代码算出 350 m。direct 走到默认 +0.25 m 限幅，ESKF 收到错误创新，实际输出取决于融合器。[现有测试](../../src/rosiwit_slam/test/test_corridor_longitudinal_belief.cpp#L160) 用零原点，无法区分两种计算。
- **修复与验收**　统一封装 `mean - corridorLocalProjection(p, origin, axis)`，四个调用点共用。参数化覆盖两种融合器、接受和拒绝帧、原点 0 与 ±350 m、斜轴。正确对齐时应为零，整图平移不改变修正方向或大小。

### M02 · P1 · 大幅纵向修正缺少有效残差时仍能更新后验

[证据门](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L3721) 默认放行，只有先验残差为正且候选残差偏大时才拒绝。[残差约定](../../src/rosiwit_slam/include/slam_core/localization_stage_types.h#L77) 允许用 −1 表示未计算。[轴向方差](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L3744) 非法时还会先归零，再取最小标准差，给无效输入过高权重。

- **复现与验收**　设纵向差 1.2 m、可观测比值 0.3，分别输入先验残差 −1、候选残差 −1、非有限残差、负方差。当前这些情况可通过相关检查。大修正需两份有效且可比较的残差，并满足[改善比例](../../src/rosiwit_slam/include/algorithms/localization/corridor_longitudinal_belief.h#L66)。证据缺失或方差无效时跳过该观测并断开释放计数。保留真实残差显著改善的正例。

### M03 · P1 · 3D 主路径拒绝的解仍可能推动后验并解除纵向保护

[更新入口](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L3696) 显式忽略 `accepted`，未收敛时直接返回，未清连续计数。[一致性检查](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L3750) 先融合本次观测，再用更新后的均值判断一致。监控器回到 Normal 后，[释放逻辑](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L3769) 可能据此关闭保持。拒绝帧的后验也有[实际输出路径](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L6453)。

- **复现与验收**　保持 belief 激活且监控器为 Normal，输入 9 个合格帧、1 个未收敛帧、1 个合格帧，最后一帧不应释放。另测已收敛但因低支撑或几何冲突被拒的候选反复出现，不应仅靠自身积累解除保持。
- **建议**　区分拒绝原因，允许独立可信的 2D 观测继续工作。3D 写入和释放分别定义资格，用更新前的预测或独立证据判断一致性。缺证、未收敛、明确冲突应打断连续计数。保留 10 帧有效一致后正常释放的用例。

## 三、需要录包验证的优化方向

以下是待验证的工程建议，不能据此认定现场故障根因。

| 场景 | 现有行为与建议 | 验收指标 |
| --- | --- | --- |
| 走廊尽头静止且首次搜索失败 | [提交条件](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L3863) 同时要求经过 3 s 且新增里程至少 2 m。停车后不会仅靠超时重试。仅在底图支撑持续偏低、出现新几何或独立观测时触发低频重试，保留单峰与增益约束，限制次数 | 首次有效重锁等待时间、错误跳变次数、静止期间搜索次数 |
| 自相似区高分却错位 | [提交基准](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L3873) 用最终输出位姿作初值，分数来自[原始匹配结果](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L6553)。两者可能不同。用同一扫描、同一目标、相同预处理分别重评当前位姿与候选，同时记录原始分数。高分饱和时增加独立证据，先离线评估 | 三个分数、候选峰差、沿轴真值误差、错误采纳率 |
| 走廊内重建目标导致帧延迟 | [纯工作图分支](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L4836) 距离或版本变化时同步重建。评估后台预建，按实际需要的目标类型、地图版本和中心距离验收。注意[当前切换条件](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L4821)在桥接且强制纯工作图时不接收纯工作图备用目标 | 重建耗时及定位帧 P95/P99、丢帧率、错误接入联合目标次数 |
| 粗筛耗时波动 | [抽样步长](../../src/rosiwit_slam/src/algorithms/localization/corridor_relock.cpp#L164) 用整数下取整，默认[上限 1500](../../src/rosiwit_slam/include/algorithms/localization/corridor_relock.h#L40)时，2999 点仍全量打分。改用向上取整或等距抽取，观察稀少端墙特征是否丢失 | 实际样本数、粗筛耗时、单峰通过率、正确候选召回率 |

**现场回放重点**　[140045E5 历史记录](TODO-2026-12-22-corridor-end-reanchor.md) 描述了总匹配分高、底图支撑低、最终沿轴修正约 2.4 m。当前代码在 [Corridor 强制纯工作图](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L3618)，legacy 的 Suspect 已禁写但仍可能读联合目标。[桥接判据](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L7242) 仍取总分。回放需对齐状态、`m_on_submap`、`m_cached_target_joint`、工作图分数及其时间戳、重锁拒绝原因。仅凭子图 active 或一次高分无法证明当帧使用了联合目标。

## 四、建议分工与验收顺序

| 任务 | 范围 | 建议测试入口 |
| --- | --- | --- |
| 重锁任务与几何 | L01、L02、L03、L09 | 新增 `test_corridor_relock.cpp`，模拟任务延迟、跨段、地图平移和横向异常 |
| 状态机与健康判断 | L04、L05、L06 | 扩展 [状态机测试](../../src/rosiwit_slam/test/test_corridor_monitor.cpp#L63)，再用流水线夹具验证禁写、判丢和电梯强锚 |
| 2D 纵向观测 | L07、L08 | 扩展 [弱轴测试](../../src/rosiwit_slam/test/test_localization_consensus.cpp#L139)，同时覆盖反号、真实转弯、重复与乱序时间戳 |
| 多假设模式 | M01、M02、M03 | 扩展 [后验测试](../../src/rosiwit_slam/test/test_corridor_longitudinal_belief.cpp#L46)，另测四条流水线注入路径及释放条件 |

各组优先补能复现问题的测试，再改实现。多组共用 `localization_pipeline.cpp`，建议按函数划分改动并由一人合并。最后用同一批录包对比修改前后，覆盖直行、掉头、尽头停车、跨两段走廊、稀疏点云及电梯切换。缺少独立真值时单列人工核验段，不用匹配分数代替定位误差。
