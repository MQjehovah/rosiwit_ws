# 会话子图与地图自更新问题清单

2026-12-25 · ROS1 定位管线 · 对照版本 `85c53151`

优先核查跨楼层数据隔离、待确认结构重启后提前参与匹配，以及无有效子图时的目标切换。下表描述检查时发现的问题。标为“已改”的修改已提交，验证范围以各行记录为准。

## 已复现的问题

| 编号 | 触发条件与影响 | 处理及验证 |
|---|---|---|
| 01 | 不同楼层有相同坐标的点。新图首次生成时查询旧图权重，实测应为 128 的点继承了 80。旧图删除记录也可能影响新图。 | 已改为独立初始化新图。跨楼层权重回归通过。[载图代码](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L2246) |
| 02 | 离开覆盖区或周期结算时，先过滤单帧瞬态点，再按过滤后的点撤票。再次经过时，旧票可能让行人等临时物体满足静态结构门槛。 | 已改为按整批原始点撤票，两种结算路径回归通过。[结算代码](../../src/rosiwit_slam/src/algorithms/localization/local_map/session_map.cpp#L241) |
| 03 | 子图点数依赖点云视图重建。未读取调试点云时可能一直为 0，清空后又可能保留旧值，影响超过 3000 点才允许桥接的判断。 | 已改为增量计数。写入、清空和快照恢复回归通过。[点数维护](../../src/rosiwit_slam/src/algorithms/localization/local_map/session_map.cpp#L282) |
| 04 | 默认可保留 400 个关键帧，单体素计数却在 255 封顶。300 帧重复观测后仅保留两帧时，仍有支持的静态点消失。 | 已扩展计数范围，300 帧回归通过。[体素计票](../../src/rosiwit_slam/src/algorithms/localization/local_map/session_map.cpp#L287) |
| 05 | 首帧沿用开图位姿，且写入用双精度坐标、撤票用单精度坐标。边界点可能落入不同体素，测试中两帧的同一静态点都被过滤。 | 已按实际采集位姿和存储坐标计票，边界用例通过。[关键帧写入](../../src/rosiwit_slam/src/algorithms/localization/local_map/session_map.cpp#L190) |
| 06 | 视图超限时用整数步长抽样。上限为 3、实际有 4 点时仍返回 4 点。 | 已改为按上限抽取，回归通过。[视图生成](../../src/rosiwit_slam/src/algorithms/localization/local_map/session_map.cpp#L407) |
| 07 | 退出子图的关键帧未推进视角计数。测试中移动 2 米后权重仍为 136，按该测试配置应为 144。 | 已与实时帧共用计票逻辑。按帧、按视角两种模式回归通过。[观测计票](../../src/rosiwit_slam/src/algorithms/localization/maintainer/overlay_map_maintainer.cpp#L683) |

## 代码检查发现的问题

| 编号 | 风险与影响 | 处理及验证 |
|---|---|---|
| 08 | 合并叠加层时丢失 `kNovel` 标记。默认配置下，权重达到 64 但不足 128 的新增点可能在重启后按底图点参与匹配。 | 已保留标记。工作图写入、读回及匹配准入判断通过，未做整机重启验证。[保存逻辑](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L1520) |
| 09 | 保存周期与版本由多个实例共用，提交任务时就把版本记为已保存。写盘失败后若没有新变化，可能一直不再保存。 | 已按实例和地图隔离，成功写入后才确认版本。模拟目录不存在，恢复目录后同版本重试通过。[保存调度](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L1406) |
| 10 | 切图时可能残留旧图的待插入点、后台匹配目标和锚定计时。后台构建期间发生的更新还可能被误记为已包含在目标中。 | 已清理缓存、校验地图代号并保留请求时版本。旧任务与待插入点隔离测试通过，未做多线程连续切图压力测试。[切图清理](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L2188) |
| 11 | 后台裁剪结果为空时仍标记目标就绪，跟踪线程可能换入空匹配器。 | 已增加交接检查；空裁剪用例已确认通过。[目标交接](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L1899) |
| 12 | 仅观察模式 `shadow: true` 下，子图结算和周期保存仍可能绕过普通帧写入限制。 | 已拦截结算写入和周期保存，入口测试通过。[结算入口](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L4336) |
| 13 | 权重达到 255 后继续命中仍推进保存版本，可能触发无变化的整图重写。 | 已将饱和命中只计入观测次数，版本回归通过。[权重更新](../../src/rosiwit_slam/src/algorithms/localization/maintainer/overlay_map_maintainer.cpp#L670) |
| 14 | [叠加层回收](../../src/rosiwit_slam/src/algorithms/localization/maintainer/overlay_map_maintainer.cpp#L527)按体素键删除。旧点失效后，同一体素若在回收前重新出现，新点可能随旧点一起被移出叠加层。 | 已改为按被删点坐标回收，回收前同体素重生的新点保留；叠加层快照也按代表点过滤旧死点。回收与快照回归通过。 |
| 15 | [全局重定位环境刷新](../../src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp#L1811)只比较叠加层点数。同数量替换或清空时，支持环境更新的重定位器可能继续使用旧几何。 | 已改用叠加层几何版本判断变化，清空时传空云。等量替换与清空回归通过。 |

## 验证边界

截至记录时，WSL 隔离构建中已确认 `test_session_map` 27 项、`test_overlay_map_maintainer` 46 项、`test_slam_pipeline` 14 项、`test_mapping_frontend_config` 30 项、`test_slam_base_sync` 7 项通过。地图维护模块及对应测试在 `-O0` 下未达到每帧 60 毫秒的耗时要求，改用 `-O2` 后通过原断言。后台底图探测测试未计入上述结果。未验证实车长时间运行、整机重启和连续换层。

相关用例见 [子图测试](../../src/rosiwit_slam/test/test_session_map.cpp)、[地图维护测试](../../src/rosiwit_slam/test/test_overlay_map_maintainer.cpp)、[定位管线测试](../../src/rosiwit_slam/test/test_slam_pipeline.cpp)和[工作图保存测试](../../ros1_ws/src/rosiwit_slam_ros1/test/test_working_map_save.cpp)。
