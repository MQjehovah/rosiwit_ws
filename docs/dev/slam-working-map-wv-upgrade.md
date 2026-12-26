# 定位工作图 W/V 升级说明（P1：单位与文件格式；P2：证据链）

状态：P1、P2 已实现，待实车回放验证。P1 基线 `c7943705`，提交 `54286b01`～`c6e0f32e`；P2 见文件后半部分。
设计决议：[2026-12-26-slam-working-map-wv-design.md](../superpowers/specs/2026-12-26-slam-working-map-wv-design.md)。
基线记录：[slam-working-map-wv-baseline.md](slam-working-map-wv-baseline.md)。

本文件说明升级到这一版后，工作图文件、配置、工具和现场行为有什么变化，以及怎么回退。后面几批（P2 证据链、P3 变化学习、P4 大变化区）在本文件上续写。

## 1. 一句话

工作图的持久度 W 在内存、配置、文件里统一成 0～1；文件升级到 U2，多出变化率 `v` 和版本号；**旧格式照常读，读进内存后与新格式完全一样，重新写出时自动变成新格式**，老版本无缝切换。

## 2. 工作图文件 `map.overlay.pcd`

### 2.1 三代格式的识别

按 PCD 头里的字段名和类型识别，不按 W 的数值大小猜。

| 代 | 文件特征 | 读入后 | 下次保存 |
| --- | --- | --- | --- |
| L0（最老） | 没有独立字段，`intensity` 承载 0～255 的 W | W 除以 255；反射率不可恢复，置 0 | 升级成 U2 |
| L1（2026-11-30 起） | 有 `float w`（0～255）和 `flags` | W 除以 255；反射率、法向、来源标志原样 | 升级成 U2 |
| U2（本版） | `float w`、`float v`、`flags`、`wm_version`（每个点都是 2），W 与 V 都是 0～1 | 原样 | 保持 U2 |

U2 的字段顺序是 L1 的布局再追加 `v` 和 `wm_version`，每点 42 字节（L1 是 37）。100 万个点约多 5 MB。

### 2.2 读写的几条规则

- **旧图首次加载后自动升级。** 读入 L0 或 L1 时打上“待重写”标记，下一个允许保存的时间点（默认每小时一次的周期保存）即使没有任何新票也会写成 U2，之后没变化不再写。
- **认不出或读不了的文件不会被覆盖。** 只带部分新增字段、字段类型不符、版本混用或未知、内容读不了的文件：拒绝加载，日志报出路径和原因；这张图用原始地图在内存里播种做只读定位，不重新生成、不保存工作图。等人工处理（用 `map_convert` 转存，或恢复备份）。
- **“文件不存在”只由文件系统判定。** 文件在但打不开（属主不是本进程、没有读权限）、不是普通文件，都按“读不了”处理。2026-11-25 现场出现过工作图属主是 root、本进程读不了的情况；这种文件必须原样保留，不能被首次生成覆盖。
- **被截断的文件在调 PCL 之前就拦下。** 头部声明的数据比文件实际长度长（断电、磁盘满、写到一半）时按“读不了”处理。melodic 自带的 PCL 1.8.1 读这种文件会直接崩溃（总线错误），所以这一步由程序自己读文件头来完成。
- **W 非法整份拒绝。** U2 里 W 不是 0～1 之间的有限值时整份拒绝，不拿原图补种。
- **V 非法只降级该点。** V 非法时把这个点置成未知（0.5）、清掉状态位和易变标记并计数，其余点照常。
- **死亡记录读入时剔除。** `w <= 0`、带判死或临时态标记、坐标非有限的点不进内存，防止重启后复活。剔除后一个点都不剩的文件按“认不出”处理。
- **文件不存在和读不了分开报。** 文件不存在才首次生成；首次生成走临时文件加改名，不留半截文件。
- 原始底图 `map.pcd` 的字段与 L0 相同。工作图的读写只对 `map.overlay.pcd` 调用，不要把它用在原图上。

## 3. 配置

### 3.1 单位标识

`localization.maintainer` 下新增 `weight_scale`：

| 取值 | 含义 |
| --- | --- |
| `unit` | 这一层配置里的 W 键用 0～1 |
| `legacy255`，或不写 | 用旧的 0～255 刻度，读入时除以 255 |
| 其他值 | 拒绝这一层的全部 W 键并报错（不按数值大小猜单位） |

涉及的键和出厂默认（括号里是旧的 255 格刻度）：

| 键 | 出厂默认（`unit`） |
| --- | --- |
| `base_voxel_w` | 0.5019607843137255（128/255） |
| `persistency_anchor` | 0.5019607843137255（128/255） |
| `match_w_min` | 0.5019607843137255（128/255） |
| `persistency_hit_gain` | 0.03137254901960784（8/255） |
| `target_w_min` | 0.06274509803921569（16/255，此键目前只读不用） |

代码里的类默认值已经是 0～1（满票默认 1/255）。0.60 的覆盖率、米、角度、计票次数、相似度、反射率都不换算。

### 3.2 现场覆盖文件

`/opt/xzrobot/configs/rosiwit_slam/config.yaml` 里的 W 键**按它自己那一层的单位**换算后再叠加到出厂默认上：

- 现场文件里没有 `weight_scale`：它的值是旧的 0～255 刻度，先除以 255 再合并。**旧设备升级后不需要改现场文件。**
- 现场文件自己写了 `weight_scale: unit`：按 0～1 使用。
- 校验不过的键（不是数字、越界、满票不足半格）不应用，保留出厂值，启动日志里报出键名和原因。节点照常启动。
- 现场文件没有声明单位时，程序不会替它声明；合并结果的单位取出厂默认的 `unit`。
- **出厂层也按它自己的单位换算。** 出厂配置是旧刻度时（现场手改过 `default.yaml`，或拿 `simulation.yaml` 当出厂配置），每一层各换算一次，合并结果恒为 `unit`，任何一层都不会被除两次 255。
- **写 0～1 的值必须同时写 `weight_scale: unit`。** 没有这一行，这一层的值按旧的 0～255 刻度处理（除以 255）。换算后不足一格的键多半是这种情况，启动时会有一条提示（`[slam_algo] config: ... 按旧刻度换算后不足一格 ...`），但换算本身不变——程序不按数值大小猜单位。

### 3.3 仿真配置

`simulation.yaml` 显式写了 `weight_scale: legacy255`，里面 `persistency_hit_gain: 1`、`persistency_anchor: 1` 的含义仍是 1/255。数值没有变。

### 3.4 ROS2

ROS2 的 `default.yaml` 里没有这些 W 键，用的是代码默认值，不需要迁移。

## 4. 日志与调试输出

- 日志里的 W 用 0～1。启动时打印一行生效值：`[maintainer] w unit=1 (0~1): base_voxel_w=… persistency_anchor=… match_w_min=… …`，满票同时给出换算后的格数。
- 调试点云 `slam/debug/overlay_map` 的 intensity **仍然承载 0～255 刻度的 W**，现场的配色不用改。旧刻度只留在这类调试点云里：`getWorkingMapCloud`、`getWorkingMapCloudXI`、`MapModel::toWeightedCloud` 给出的点云同样按 0～255 承载 W（共 4 处赋值，都乘同一个调试刻度常量 `kLegacyScale`）；日志和调试状态里的 W 一律是 0～1。
- W 不再经由 intensity 传给在线模块（重定位器收到的叠加层点云、局部图提供器的兜底）。

## 5. 工具

### 5.1 `map_convert`

编解码改用核心的同一份代码，认三代格式，只写 U2。

```bash
map_convert --old <overlay.pcd> --out <new.pcd> [--base <map.pcd>] [--leaf 0.3]
```

- 退出码：0 成功；1 读不了或文件非法（不写出任何文件）；2 用法错误；3 输入已经是 U2，不需要迁移（原样保留）。
- `--base` 的反射率回填只对 L0 生效；L1 起文件自带反射率，忽略该参数。
- 此前的版本把任何输入都当成最老的一代：喂 L1 或 U2 会把反射率写进 W、把标志清零。**不要再把旧版的 `map_convert` 用在新文件上。**

### 5.2 `tools/wmap_diff.py`

按 PCD 头里的字段定位，认三代格式；输出统一成 0～255 的格数，所以可以跨代比较（例如行驶前是 L1、行驶后已升级成 U2）。

### 5.3 `tools/bench/covcache_bench`

只取几何，三代文件都能读。它看到的 intensity 是反射率，不是 W。

## 6. 行为变化（需要现场知晓）

本批只改表示，下面几条是任务书列明的修复，其余决策与升级前逐格相同：

1. 认不出或读不了（打不开、被截断）的工作图不再被覆盖或重新生成，该图只读定位、不保存工作图，日志报原因。
2. 死亡记录和坐标非有限的点读入时剔除。原来判死的底图点有一处会在保存时按默认值复活，现在不会。
3. `.pcd` 路径首次生成工作图走临时文件加改名，写到一半被打断不会留下半截的正式文件。
4. 旧格式的工作图在下一个允许保存的时间点自动升级，不再依赖有新票。
5. 配置里写错的 W 键被拒绝并回落到默认值（原来读不到的键静默忽略，越界只告警）。
6. 接口层不再自己读 `persistency_anchor`（那个值从未被使用）。

## 7. 回退步骤

| 要退回到 | 做法 |
| --- | --- |
| 本批之前的行为，同时保留新文件 | 不可行：旧程序会把 U2 里的 0.5 读成“半格”，并且不认识 `v` 与版本字段 |
| 本批之前的行为 | 还原本批提交，**并恢复升级前的工作图副本和配套配置**（旧配置里是 0～255 刻度的值） |
| 只把文件转回旧格式 | 不提供自动降级：V 会丢失。需要时用离线工具显式处理并接受 V 丢失 |

**升级前务必在部署系统之外留一份工作图的副本。** 升级后的第一次周期保存会把工作图改写成 U2。

## 8. 已知的未覆盖路径与未执行的验证

- 实车数据回放：旧版本与本版本的同输入对比没有做。决策等价靠穷举用例、既有用例按格数重新表述后期望不变、黄金用例和端到端保存用例证明。
- 设备上的性能数据（跟踪与后台线程的耗时、内存峰值）没有测。
- “同一冻结版本的快照”（任务书 3.2 第 1 条）和 V、状态的版本号放在 P3，因为它们只在 V 和状态可以独立变化之后才有意义。
- melodic 自带的 PCL 1.8.1 写二进制 PCD 时会在文件尾部补零，文件比头部声明的多约 4 KB（对所有点类型都是这样，包括标准的 `PointXYZ`）。读取方按头部读，不受影响。
- 调试点云之外的 ROS1 接口层代码没有单元测试，只靠编译和走查。

## 9. 本批验证结果

见本文件末尾“验证记录”。

## 10. 任务书 T01～T05 的状态

| 编号 | 状态 | 落点 |
| --- | --- | --- |
| T01 穷举与门限 | 已通过 | `test_map_evidence`：256×17 组全部还原；63/64、127/128、254/255 两侧；无效输入不改任何值 |
| T02 数值部分 | 已通过 | 横距 0.02/0.03/0.04/0.05/0.058 m 扣 6/4/2/1/0 格；128/255 穿透 16 次归零，255/255 需要 32 次 |
| T03 配置单位 | 已通过 | `test_map_evidence` 的配置用例、`test_slam_pipeline` 的新旧图与新旧配置交叉用例、ROS1 `test_site_config` |
| T04 三代读法 | 已通过 | `test_working_map_io`（独立写入的旧格式样本）：旧 1 → 1/255，新 1 → 1，非整数不取整，两次重存不再缩小 |
| T05 非法文件 | 已通过 | `test_working_map_io`、`test_slam_pipeline`：缺字段、版本混用、非法 W/V、空模型与全是死亡记录的文件、数量不符、存在但打不开、被截断；原文件字节不变，不触发覆盖。被截断的用例在 melodic（PCL 1.8.1）上也通过 |

以上都是单元与集成级的合成数据验证，未经实车验证。

## 验证记录（2026-12-26，P1 提交 `54286b01`～`8076d7ad`；评审修复 `dbc69f01`、`a8107b50` 之后全量重跑）

环境：核心在 WSL `Ubuntu-22.04` 独立构建（构建目录放在 WSL 文件系统内，Release）；ROS1 在 `Ubuntu-18.04`（melodic）；ROS2 在 `Ubuntu-22.04`（humble），`rosiwit_slam_ros2` 在 WSL 文件系统内的独立构建目录里编译（Release）。

| 范围 | 结果 |
| --- | --- |
| 核心：与 W 相关的目标 | 全部通过。`test_map_evidence` 19、`test_working_map_io` 20、`test_map_model` 8、`test_overlay_map_maintainer` 49、`test_slam_pipeline` 21、`test_w_channel` 7、`test_map_update_worker` 13、`test_map_files` 7、`test_localization_debug_state` 5；`test_map_policy`、`test_map_store`、`test_session_map`、`test_base_reanchor_arbiter`、`test_elevator_gate`、`test_localization_consensus`、`test_absolute_anchor` 通过 |
| 核心：全量套件 | 69 个目标，59 个通过。未通过的 10 个与 P0 基线逐个相同：`test_ceres_backend`、`test_grid_map_generator`、`test_gicp_localization` 的一个用例是既有失败；`test_ieskf_*` 3 个和 `test_lidar_*` 4 个在这棵独立构建树里缺 Sophus 头文件路径，编不过。修复前后两次全量的失败用例名字完全相同（7 个） |
| ROS1 melodic | 库编译通过。`test_working_map_save` 1/1（连续三次落盘）、`test_fitness_base_background` 4/4、`test_map_switch_rules` 4/4、`test_map_evidence` 19/19、`test_site_config` 57/57、`test_working_map_io` 20/20（含在 PCL 1.8.1 上被截断的文件）、`test_map_model` 8/8 |
| ROS2 humble | `rosiwit_slam_ros2` 编译通过，无错误；12 条告警都是既有类型（忽略返回值、宏重复定义），没有一条来自本批新增的文件；评审修复后重跑，仍然无错误、本批文件无告警。`test_frame_utils` 3/3、`test_extrinsic_override` 32/32 |
| 迁移工具 | `map_convert` 在 melodic 下构建，在离线副本上运行，输出用不依赖生产代码的解码器逐点核对：L0（含反射率回填）与 L1 迁移成 U2，反射率、来源标志、非整数格都原样；U2 输入退出码 3 且不写文件；非法输入退出码 1 且不写文件；用法错误 2。`wmap_diff.py` 认三代并跨代比较 |
| 解耦检查 | 把 W 赋给 intensity 的只剩 4 处调试导出，每处都乘调试刻度常量；核心里没有旧刻度的整数运算，维护器不再有自己的证据公式副本；新逻辑在新文件里（证据内核 100 行、单位换算 150 行），流水线增加 63 行、维护器增加 20 行，都是接线 |

没有执行：实车数据回放、设备上的性能测量、ROS2 的建图与定位冒烟。

---

# P2：证据链（2026-12-27）

状态：已实现，核心、ROS1、ROS2 的编译与测试结果见 P2.10，待实车回放验证。基线 `8766ae24`（P1 的最后一个提交）；前半（离线模块）提交 `7ccccc9a`、`1bace82b`～`fe5a5b93`，后半（接线）`5c62dd96`～`0704a06e`。
设计决议与任务书同 P1。

## P2.1 一句话

同一扫描只记一次；被货物挡住的墙不扣分；连续可见三个视角的新结构才进工作图；一个视角内的证据先汇总再结算，结果不随帧率和到达顺序变。

## P2.2 行为变化（需要现场知晓；一直生效，没有开关）

1. **每一帧扫描有唯一身份。** 流水线在采集时分配（地图代号、会话号、传感器、扫描序号）和计票单位；实时写入与子图结算带的是同一个身份，维护器只保留一个入口，同一扫描提交两次时第二次是重复。
2. **视角号在采集时生成。** 每移动 2 m 或旋转 30° 进入新视角（阈值不变）；重锚修正和回滚不算运动，历史帧出队也不推进视角。
3. **证据按精确距离判定。** 命中来自扫描端点，穿透来自写图用的射线（光束表，见 P2.4），不再按 0.10 m 步进采样。贴着旧点 4 cm 过去的光束现在每次都能扣到（以前只有采样点恰好落近时才扣；离线对比：沿束 3.05 m 处一格不扣）。
4. **只有端点所在的那一层表面得命中。** 端点后面 0.3 m 内的另一层表面不再被加分（以前两层互相加票）。
5. **回波后面的点是被遮挡，不扣分。** 3 m 的货挡住 8 m 的墙时墙的 W 不变；货搬走后同一束光给旧货位置穿透、给墙命中。
6. **一个视角内的证据先汇总，视角关闭时才结算穿透。** 这个视角对该表面有过可信命中就不扣，哪怕命中量化为 0 格。所以同一视角内先穿透后命中、先命中后穿透结果相同。直接结果：穿透比以前晚一个视角生效（鬼影要多走 2 m 才删掉）。视角持续 60 s 不变（例如机器人停下）时也会封存：停下 60 s 后最后一个视角的穿透生效，之后同一视角的观测不再入账（日志里记为 `sealed_unit`）。`session` / `day` 兼容模式不按时间封存：穿透等到下一个会话 / 第二天才生效。命中仍然即时生效。
7. **新结构要连续 3 个独立视角才入账**（`persist_hits`，出厂 3），第 3 个视角只给一次首票。同一视角里被挡又露出不加票。原地来回旋转对同一个面至多再确认一次。
8. **采集时没过写图门的帧，它的关键帧日后结算时不再入账。** 以前会入账，这是桥接段绕过逐帧准入的来源。结算只补交被队列丢弃过的、采集时受信的观测。
9. **有观测被队列丢弃的视角不扣分**（缺帧的单位不接受孤立的负票，包括单位首尾那一帧被丢的情况），命中照常。任务抛异常时按丢弃处理。
10. **判死的点不再挡住原位重建。** 以前判死的旧点还留在候选去重索引里。同一体素里再现的点是新的表面，W 从首票开始。
11. **端点离活着的旧面 0.30～0.50 m 的新点记为替换候选**，旧面还在就不入账，也不覆盖旧面。
12. **重锚观察窗内（最多 15 s）不写工作图、不结算。** 修正后的位姿确认后恢复；这段时间的地图证据不要了。
13. **`match_w_min = 0` 只关闭新点的附加门。** 新提交的点仍要达到底图的基础门（64/255）才进匹配目标，与重启后的载图门一致。旧行为（入账即进匹配目标）要用开关 `legacy_match_w_min_zero_immediate`，默认关。

## P2.3 配置

只有一个新键，写在 `localization.maintainer` 下：

| 键 | 代码默认 | `default.yaml` | 含义 |
| --- | --- | --- | --- |
| `legacy_match_w_min_zero_immediate` | `false` | `false`（显式写出） | 打开后 `match_w_min = 0` 恢复旧行为：入账即进匹配目标。只影响 `match_w_min = 0` 的配置 |

其余键和数值不变。ROS2 的 `default.yaml` 加了 `persistency_unit: view`：不写这个键时核心按字面量默认落到 `session`（兼容模式，穿透要等到下一个会话才生效），一次会话之内不会清除任何消失的结构，所以出厂配置显式写成 `view`。

## P2.4 写图用的光束表（接口层的新增开销）

写图用的射线现在来自接口层：在抽稀和过滤**之前**，从整帧点云里取每束光的最近回波，做成一张紧凑的表随 `LidarFrame` 传给核心。只给写图用，定位跟踪照旧用抽稀后的点云（输入一个点都不变）。

- **需要消息里有 `ring`（线号）字段。** 没有线号时无法证明回波是首回波，写图只支持命中，不出自由证据——**已消失的结构不会被清除**。设备的点云消息带 `ring`，不受影响。
- **需要逐点时间。** 没有时不出自由证据（这样的束只支持命中），不推导；跟踪点云的去畸变照旧按方位角推导，不受影响。
- **最近回波被自车盒或量程过滤删掉的束整束作废**，不让后面的远点顶替成首回波。
- 光心与扫描端点走同一条去畸变路径（同一个按时间插值的模型）。端点落在高度带外的束（地面、天花板）整束作废。
- 开销（x86、WSL 上测的，不代表设备）：整帧 57,600 点（32 线 × 1800 方位）建表约 7 ms（评审修复前 41～52 ms：排序比较子里每次比较算两次 `atan2`）。地图更新线程处理一帧同样的 57,600 束（`carve_stride` 5，落在 30 m × 30 m 房间的墙上）约 12 ms（评审修复前 111～119 ms：雕刻时每个采样点往哈希表里插一次、每束光分配向量；现在先按 2.4 m 的块沿光束预筛，只对有账本体素或新结构候选的那一段细采样）。两个数分别由 `test_lidar_beams` 和 `test_overlay_map_maintainer` 的 `CarvingCostOnADenseSyntheticFrame` 打印。

## P2.5 文件与工具

工作图文件格式不变（仍是 P1 的 U2），`map_convert` 与 `tools/wmap_diff.py` 不用改。回退 P2 不需要动任何文件。

## P2.6 日志

- `[maint] ... replace=N`：`[maint]` 那行多一项替换候选的个数。
- `[session_map] settle(...) N kfs queued -> w ledger (total=…, settled_ok=…)`：`N` 是投递数，`settled_ok` 是结算任务里真正入账的累计数（重复的、采集时没过写图门的都不入账）。
- `[maint] submit(近 1 s): accepted=… duplicate=… untrusted=… beyond_watermark=… stale_generation=… sealed_unit=…`：近 1 s 里有观测被唯一入口拒绝时每秒打一行，按原因分类。`sealed_unit` 是视角封存之后的观测（例如停下超过 60 s）。
- 观察窗内丢弃的受信观测数、推迟的结算次数在诊断计数里（`m_window_dropped`、`m_settle_deferred`），还没接进每秒的状态输出。

## P2.7 回退步骤

| 要退回到 | 做法 |
| --- | --- |
| P2 之前的行为 | 还原 P2 的提交。工作图格式与 P1 相同，不需要动文件，也不需要改配置（新键删不删都可以） |

## P2.8 已知的未覆盖路径与未执行的验证

- 实车数据回放（旧版本、P1、P2 的同输入对比）：没有做。
- 设备上的耗时与内存峰值：没有做。新增的开销在接口层（建光束表）和维护器（每束光的精确判定）。
- 光束表在 ROS2 上只做到能编译、能测提取逻辑，没有上机。
- 没有光束表的输入（直接调用旧入口 `onLocalized`、`mergeChunk` 的调用方）只支持命中，不出自由证据；这两个旧入口会用扫描端点合成射线，所以行为与以前一致。
- 回滚观察窗内受信的观测直接丢弃，不留待确认。
- ROS1 接口层的光束表只在合成点云上测了字段提取，没有接整条链路。

## P2.9 任务书 T08～T11 的状态与 W01～W07 的落点

以上都是单元与集成级的合成数据验证，未经实车验证。

| 编号 | 状态 | 落点与说明 |
| --- | --- | --- |
| T08 重复与乱序 | 部分通过 | 重复结算、采集时不可信、旧地图代号、回滚观察窗、队列丢弃回执与补交、缺帧单位不扣分都有用例；静止重启在 P3（重启不创建有效比较）；流水线层面的乱序回放没有用例 |
| T09 货挡墙 | 已通过 | `OverlayWEvidence.OccludedWallIsNotEroded`、`RaySurface.PointBehindTheReturnIsOccludedNotFree`、`EveryVanishedLayerBeforeTheReturnGetsFree` |
| T10 移位与复现 | 部分通过 | 替换候选、原位复现、前移只遮挡后移才穿透、距离不随格界变化有用例；邻格擦边、玻璃、近点被滤掉没有单独用例；V 的部分在 P3 |
| T11 三视角与顺序 | 已通过 | 连续 3 个合格视角入账、原地闪烁不加票、同一单位内两种顺序同结果、5/10/15 Hz 视角边界相同（视角跟踪层）；没有在整条流水线上按不同帧率回放 |

| 问题 | 落点 |
| --- | --- |
| W01 连续可见只有 1 票、闪烁凑票 | 候选按独立视角计数；`NewSurfaceNeedsThreeQualifyingViews`、`InPlaceFlickerDoesNotAccumulateVotes` |
| W02 采样漏票 | 光束到代表点的精确距离；`RaySurface.LateralDistanceGivesSixFourTwoOneZeroTicks`、`ExactDistanceDoesNotDependOnSamplingOrVoxelEdges` |
| W03 判死点挡住重建 | 候选查询只看账本里活着的表面；`DeadPointDoesNotBlockRebirth` |
| W04 邻层互相加票 | 只有端点层得命中；`RaySurface.HitGoesOnlyToTheNearestDepthLayer` |
| W05 重复记账、历史位姿推进视角、结算绕过准入 | 观测身份、唯一入口、采集时的单位；`SettledKeyframesAreCountedOnce`、`UnitComesFromCaptureNotFromJobPose`、`UntrustedObservationIsNotWritten`、`SettlementCarriesTheCaptureTimeIdentity` |
| W06 射线不可靠 | 光束表；`HitOnlyWhenNoBeams`、`FilteredBeamContributesNothing`、`BeamsFollowTheSameDeskewAsTheScan`、ROS1/ROS2 的 `BeamExtract` |
| W07 结果取决于到达顺序 | 按单位聚合后结算；`FreeAndHitOrderInsideAViewDoesNotMatter`、`OrderInsideAUnitDoesNotMatter` |

## P2.10 验证记录（2026-12-27）

环境同 P1：核心在 WSL `Ubuntu-22.04` 独立构建；ROS1 在 `Ubuntu-18.04`（melodic），构建树在 WSL 文件系统内；ROS2 在 `Ubuntu-22.04`（humble）。

| 范围 | 结果 |
| --- | --- |
| 核心：证据链相关目标 | 全部通过。`test_overlay_map_maintainer` 60、`test_slam_pipeline` 26、`test_map_update_worker` 16、`test_session_map` 28、`test_lidar_beams` 10、`test_ray_surface` 13、`test_view_voting` 11、`test_unit_settlement` 10、`test_observation_ledger` 10；`test_working_map_io` 20、`test_map_model` 8、`test_w_channel` 7、`test_map_files` 7、`test_localization_debug_state` 5、`test_map_policy`、`test_map_store` 与 P1 相同 |
| 核心：全量套件 | 74 个目标（P1 的 69 个加 5 个新模块测试），59 个通过；未通过的 10 个与 P0 基线逐个相同（3 个既有失败，7 个缺 Sophus 头文件编不过）。最后一次全量在最终提交上重跑，结果相同 |
| ROS1 melodic | 库编译通过。证据链相关 19 组全部通过：`test_overlay_map_maintainer` 60、`test_site_config` 57、`test_slam_pipeline` 26、`test_working_map_io` 20、`test_map_evidence` 19、`test_map_update_worker` 16、`test_ray_surface` 13、`test_view_voting` 11、`test_lidar_beams` 10、`test_unit_settlement` 10、`test_observation_ledger` 10、`test_session_map` 28、`test_map_model` 8、`test_w_channel` 7、`test_map_policy` 6、`test_fitness_base_background` 4、`test_map_switch_rules` 4、`test_beam_extract` 4、`test_working_map_save` 1（真实帧驱动整条流水线，连续三次落盘） |
| ROS2 humble | `rosiwit_slam_ros2` 编译通过；`test_frame_utils` 3/3、`test_extrinsic_override` 32/32、`test_beam_extract` 3/3。未上机 |
| 解耦检查 | 通过：把 W 赋给 intensity 的仍只有 4 处调试导出；没有旧刻度的整数运算。相对 P0 基线，`localization_pipeline.cpp` 增加 253 行、`overlay_map_maintainer.cpp` 增加 169 行，其余新逻辑都在新文件里 |

**关于 `test_working_map_save`。** 这是唯一一个用真实帧驱动整条流水线的用例（ROS1 没有手动触发工作图保存的入口）。它的配置写的是 `persistency_unit: 0`，以前被解析器静默忽略、实际按视角计票，靠旧的“隔帧出现也算一票”的规则通过。现在数字取值被正确识别（按帧计票），柱子在第 3 次出现时提交；写错的取值会在启动时报出来。

没有执行：实车数据回放、设备上的性能测量、ROS2 的建图与定位冒烟、光束表在真实点云上的端到端验证。

**评审修复（2026-12-27，整批评审之后）。** 修了 8 处：视角持续 60 s 的超时封存以前永远不触发（基准写错成最后一次观测）；单位首尾那一帧被队列丢弃时漏判（完整性只看收到的序号区间）；同一视角里更强的命中把原地旋转的那次额外确认提前用掉；唯一入口的拒绝以前是静默的（现在按原因计数并打 `[maint] submit` 行，结算日志区分投递数与入账数）；`session` 模式下穿透要等下一个会话而 ROS2 出厂配置正好落在 `session`（ROS2 显式写 `persistency_unit: view`）；没有逐点时间时接口层不再推导时间（回到用户裁定，束只支持命中）；雕刻与建表的开销（见 P2.4）。验证：核心 13 个相关目标全部通过（`test_overlay_map_maintainer` 65、`test_slam_pipeline` 26、`test_map_update_worker` 16、`test_lidar_beams` 11 等）；ROS2 编译通过，42 个用例全过。ROS1 的验证与 P3 一并做（接口层的改动只有 ROS1 的 `beam_extract.h` 一处，与 ROS2 同样的改法）。
