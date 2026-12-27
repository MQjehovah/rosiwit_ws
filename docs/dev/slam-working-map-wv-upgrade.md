# 定位工作图 W/V 升级说明（P1：单位与文件格式；P2：证据链；P3：变化学习）

P1 至 P4 已接入。各批次测试数字为当时记录，当前行为、复测结果和实机缺口见[联合验收记录](slam-working-map-wv-acceptance.md)。开发合同见[W/V 实施约定](slam-working-map-wv-implementation.md)。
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
- **V 非法只降级该点。** 将 V 置为未知值 0.5，清掉占据状态，保留已有易变标记，禁止立刻恢复锚资格。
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
- 输出不得指向输入或底图，含硬链接和符号链接。工具先在输出目录写临时 PCD，经核心校验后原子替换指定输出。运行 `python3 ros1_ws/src/rosiwit_slam_ros1/test/check_map_convert.py /path/to/map_convert` 可在临时目录验证迁移与保护逻辑。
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
- 保存现在由 `snapshotForSave` 同时冻结有效代表点、几何、完整 meta 和版本。锁外压缩并校验临时文件，发布前复核地图代号与路径。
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
11. **近距离替换需独立基线。** 距离超过命中半径且不超过 `delta_min`（默认场景 0.30～0.50 m）的新表面，需真实首回波和至少三个基线一致支持。旧面是否扣分由真实穿透决定。新面从首票起算。
12. **重锚观察窗内不写工作图、不结算。** 只在新的独立探测连续确认后恢复。超过 15 s 仍未确认或时间倒退时隔离并转 LOST。变换过的关键帧撤销原写权限，回滚可恢复原快照。
13. **`match_w_min = 0` 只关闭新点的附加门。** 新提交的点仍要达到底图的基础门（64/255）才进匹配目标，与重启后的载图门一致。旧行为（入账即进匹配目标）要用开关 `legacy_match_w_min_zero_immediate`，默认关。

## P2.3 配置

只有一个新键，写在 `localization.maintainer` 下：

| 键 | 代码默认 | `default.yaml` | 含义 |
| --- | --- | --- | --- |
| `legacy_match_w_min_zero_immediate` | `false` | `false`（显式写出） | 打开后 `match_w_min = 0` 恢复旧行为：入账即进匹配目标。只影响 `match_w_min = 0` 的配置 |

其余键和数值不变。ROS2 的 `default.yaml` 加了 `persistency_unit: view`：不写这个键时核心按字面量默认落到 `session`（兼容模式，穿透要等到下一个会话才生效），一次会话之内不会清除任何消失的结构，所以出厂配置显式写成 `view`。

## P2.4 写图用的光束表（接口层的新增开销）

接口层在抽稀和过滤前提取每束光的最近回波，随 `LidarFrame` 传给核心。写图按真实首回波判定遮挡和穿透。另开 `bridge.beam_visibility` 时，FastGICP 还用它屏蔽当前帧被遮挡的目标点，独立评分不借用该屏蔽结果。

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
- 无光束表时不从抽稀端点合成 FREE。旧 `onLocalized` 只提供端点证据。流水线丢弃无观测身份的 Localized 和 Merge 任务，结算也不能给不可信帧补权限。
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


---

# P3：变化学习（2026-12-27）

状态：已实现，核心、ROS1、ROS2 的编译与测试结果见 P3.10，待实车回放验证。基线 `cedd8450`；本批提交 `ac8a3776`、`e2e633c8`、`9b63589c`，评审修复 `5347a6e5`、`e9cbdc39`（接口层的登记与配置文件另有提交）。
设计决议与任务书同 P1。

## P3.1 一句话

工作图学出每个表面的变化率 V：只在两次可信访问之间比较，一个视角一票；由 V 和 W 决定匹配资格与锚资格，资格的升降双向传到匹配目标；只变 V 也能存盘，重启后与在线一致。

资格变更在本次观测结算后发布。帧边界应用 Store 增删与局部图变更。FastGICP 在旧目标上跳过退出匹配的体素。后台目标的地图、模式和资格版本须仍匹配才交接。原写门检查实际匹配所用的版本，桥接新写门另需冻结结构证明。

## P3.2 行为变化

**一直生效、没有开关（资格的升降双向传播）：**

1. **已入图的点在 W 跌破门限后退出匹配和锚资格，回升后恢复。** 以前只有升格：一个点进过目标就一直在，重启后却按载图门被挡掉，前后不一致。底图点跌破 64/255、新提交点跌破 `match_w_min` 都算退出；退出不是判死，点仍写在工作图里。
2. **每一条建匹配目标的路径都做有效性过滤**：同步建的目标、后台建的目标、联合目标里的底图部分、纯底图探测、有界恢复。以前这些路径只剔判死的点。重定位器收到的环境点云不再包含升过又退出的点；从未达到匹配资格的新结构照旧交（P2 的行为）。
3. **过期的后台构建结果不接管目标。** 连续变动可能延迟交接。旧目标仍可跟踪，不能凭旧资格开原写门。
4. **判死的点退出时也发通知**（以前只让目标缓存失效，局部图和存储里的点要等下次重建才少）。

**由 `volatility_mode` 控制（任务书 5.2）：**

| 档 | 含义 |
| --- | --- |
| `off`（代码默认） | 不学、不用 V 调整匹配；文件里已有的 V、状态位、易变标记原样保留 |
| `observe`（出厂） | 在内存里旁算 V 和资格，不提交，不改定位和写门；诊断里能看到（数字后面带 `(旁算)`） |
| `apply` | V、状态位、易变标记写进工作图；易变结构退出匹配和锚资格；重启后同样隔离 |

## P3.3 V 是怎么学的（现场需要知道的）

- **访问**：地图按 5 m 分块。机器人到块边界的距离超过学习半径 + 2 m、再沿连续里程行驶 2 m，这个块的一次访问才结束；下次再来另算一次。原地不动、边界抖动、掉帧、跨日都不产生新的访问。
- **证据**：一个访问里每个表面只用已经封存的视角结论（命中 / 穿透）；一个结论要至少 2 个有基线（≥ `view_min_trans`）的视角支持同一结果。只被一个视角看到的表面学不到 V。
- **比较**：只在相邻两次可信访问之间；第一次只建立参照，不改 V。两个方向都有强证据（≥ 2 个视角说有、≥ 2 个说没有）算冲突：暂时撤下锚资格，不改 V。
- **衰减**：半衰期 8 次比较。同态 8 次后 V 从 0.5 降到 0.25，翻转 8 次后升到 0.75。V ≥ 0.6 确认易变；V ≤ 0.2 且结论一致才解除。
- **学习锚**：可匹配、W ≥ `persistency_anchor`、V ≤ 0.2、状态是连续占据、不是易变点、没有冲突。一个新结构至少要 11 次同态访问才能当锚。
- **判死位置的记录**：最后一次穿透把 W 扣到 0 时，这个位置的 V 和状态转交一条内存记录（最多 4096 条）。同一体素、同一层（离旧代表点 ≤ 0.15 m）复现时继承，W 从首票开始，复核前不作锚。记录不落盘：重启、换图后按未知重新学。
- **跟踪中断**（失锁后恢复、回滚）：打开的访问丢弃，不当作空闲；恢复处所在的块要等一次可信离开再比较。

## P3.4 配置

都写在 `localization.maintainer` 下：

| 键 | 代码默认 | `default.yaml` | 含义 |
| --- | --- | --- | --- |
| `volatility_mode` | `off` | `observe` | `off` / `observe` / `apply`；拼错时报错并回落到 `off` |
| `volatility_half_life` | 8 | 8 | V 的半衰期，单位是有效比较次数；必须 > 0 |
| `volatility_enter` | 0.6 | 0.6 | V 到这里确认易变 |
| `volatility_exit` | 0.2 | 0.2 | V 回到这里（且结论一致）解除易变；也是学习锚的上限；要求 exit < enter |
| `volatility_range` | 15 | 15 | 学习半径（m）：只统计这个距离内的证据；任务书要求随现场量程标定 |

每个键单独校验：不合法的键回落到代码默认并报错指出键名和取值，其余键照常。ROS2 的 `default.yaml` 没有这些键，按代码默认 `off`。

## P3.5 诊断

- `[quality]` 行末尾：`vol=<off|observe|apply> learned=<n> volatile=<n> conflict=<n> visits=<open>/<closed> tomb=<n> q_sup=<x|n/a> stab_cov=<x|n/a>`。`observe` 下 `learned / volatile / conflict` 三个数后面带 `(旁算)`。
- `q_sup`：对每个参与评估的扫描点取最近的目标点，内点落点的 Q 之和 / 全部落点的 Q 之和（与 `sup=` 的 W 支撑率同口径），Q = W·(1−V)²，未学习的点 Q = 0。`stab_cov`：落在学习锚上的内点 / 参与评估的扫描点。目标里没有已学习的点、或者目标没有权重通道（联合目标）时都是 `n/a`（JSON 里是 `null`）：报告未知，不能当作授权成功。两者只旁算，不改配准、不改写门。
- 调试状态 JSON（ROS1 `/slam/debug/state`）：`match.q_support`、`match.stable_coverage`；`memory.maintainer` 里多一个 `volatility{mode, tentative, learned, volatile, conflicts, tombstones, visits_open, visits_closed, visits_dropped, range_m}` 和 `unmatchable`。
- `[maint]` 行（每 100 帧）：多一项 `unmatchable=N`（退出匹配的账本体素数）和 `vol= learned= volatile= conflict= visits= tomb=`。

## P3.6 文件与工具

工作图文件格式不变（仍是 U2）。`apply` 下写出的 V、状态位、易变标记，P1、P2 的程序照常读，只是不用它们。`map_convert` 与 `tools/wmap_diff.py` 不用改。

## P3.7 回退步骤

| 要退回到 | 做法 |
| --- | --- |
| 不用 V（但保留升降级传播） | `volatility_mode: off`。已写入的 V 保留在文件里，不参与匹配 |
| P2 的行为（没有升降级传播） | 还原 P3 的提交。工作图格式不变，不需要动文件；`apply` 期间写入的易变标记留在文件里，P2 的程序不认它，等同于不隔离 |

## P3.8 已知的未覆盖路径与未执行的验证

- 实车数据回放、设备上的耗时与内存、ROS2 的建图定位冒烟：没有做。
- 真实关键帧和虚拟分块共用按工作图体素索引的增删记录。同一体素在所有关键帧中的旧代表点都被覆盖。加载时按账本过滤原始关键帧，再补回已确认新增点。大图上的查询时间、峰值内存和目标重建延迟仍需上机测量。
- Store 按提交顺序在跟踪线程删除再插入。只改变资格版本的提交也推进消费版本。全局粗定位只提候选，精配使用独立的可匹配点快照，过期结果不能确认位姿。
- 学习半径 15 m、半衰期 8、进 0.6 / 出 0.2 都是任务书的建议值或首版取值，未经现场标定。
- `volatility_mode` 只在启动时读，运行中不能切换。
- 块的访问结论依赖机器人离开后再回来；一直在同一片区域里巡逻时 V 不会变（诊断里 `visits` 的第一个数一直不降）。
- 冲突标记只在内存里，重启后忘掉。
- `session` 与 `day` 单位的访问独立性见 `OverlayReview.VisitsAreIndependentOfSessionAndDayWeightUnits`。

## P3.9 任务书 T06、T07、T12、T13 的状态

以上都是单元与集成级的合成数据验证，未经实车验证。

| 编号 | 状态 | 落点与说明 |
| --- | --- | --- |
| T06 半衰期与序列 | 已通过 | `test_map_evidence` 的 `MapVolatility.*`：`EightSameStateComparisonsHalve`（0.25）、`EightFlipsReachThreeQuarters`（0.75）、`ComplementarySequencesAgree`（0.336625）、`ReviewIsNotAFlip`、`HysteresisNeedsConsistencyToClear` |
| T07 稳定占据、持续为空、遮挡、同次访问内反复 | 已通过 | 递推：`ElevenSameStateComparisonsReach0_1928`、`MapEligibility.AnchorNeedsConfirmedLowVAndAnchorWeight`（状态为空的点永不当锚）。场景：`test_working_map_visits` 的 `OcclusionOnlyIsUnobserved`、`ToggleInsideOneVisitIsConflict`、`OneOccludedViewDoesNotVetoTwoTrusted`、`JitterDropsAndStillnessDoNotClose` |
| T12 W 饱和只变 V、跌破门限、再升格、重启一致 | 已通过（合成数据） | `test_overlay_map_maintainer`：`OverlayEligibility.DemotedWhenWeightDropsBelowTheGate`、`BasePointBelowFloorLeavesTheTarget`、`OverlayVolatility.SaturatedWeightStillRecordsTheVisit`、`OverlaySnapshot.OverlayMetaCarriesVolatilityAndState`；`test_slam_pipeline`：`EligibilityPropagationReachesProviderAndTarget`（升格 / 降格 / 恢复到 provider 与目标，各只一次）、`StoreErasesDemotedPoints`、`RestartMatchesTheOnlineEligibility`（同一份带易变点的工作图，在线与重启后目标相同）、`SaveCarriesVolatility`、`BackgroundTargetIsSwappedOnlyWhenNotOlder` |
| T13 已删位置复现、重启复现、保存时换图 | 部分通过 | `OverlayVolatility.RebirthInheritsVolatilityFromTheSameLayer`（同层继承、另一层不继承、换图清空）、`ChangeLearning.TombstoneIsInheritedOnlyByTheSameLayer`。重启后“无点历史未知”由记录不落盘保证，没有端到端用例；替换代表点沿用 P1 的 `RebornVoxelDropsOldDeadGeometry`；写入失败后重试沿用 P1 的 `WorkingMapRetryAndFloorIsolation`，没有针对 V 的单独用例 |

## P3.10 验证记录（2026-12-27）

环境同 P1、P2。

| 范围 | 结果 |
| --- | --- |
| 核心：P3 相关目标 | 全部通过。`test_overlay_map_maintainer` 75（P2 的 65 加 10 个新用例）、`test_slam_pipeline` 33（加 7 个）、`test_w_channel` 9（加 2 个）、`test_map_evidence` 34（加 15 个）、`test_working_map_visits` 15（新）、`test_change_learning` 10（新）；`test_map_update_worker` 16、`test_session_map` 28、`test_map_model` 9、`test_working_map_io` 20、`test_map_policy` 6、`test_map_store` 8、`test_map_files` 7、`test_localization_debug_state` 5、`test_lidar_beams` 11、`test_ray_surface` 13、`test_view_voting` 11、`test_unit_settlement` 10、`test_observation_ledger` 10 与 P2 相同 |
| 核心：全量套件 | 76 个目标（P2 的 74 个加 2 个新模块测试），未通过的 10 个与 P0 基线逐个相同（3 个既有失败，7 个缺 Sophus 头文件编不过） |
| ROS1 melodic | 库编译通过（`beam_extract.h` 改过，近全量重编 936 s）。14 组全部通过：`test_overlay_map_maintainer` 75、`test_slam_pipeline` 33、`test_map_evidence` 34、`test_map_update_worker` 16、`test_session_map` 28、`test_working_map_io` 20、`test_working_map_visits` 15（新登记）、`test_map_model` 9、`test_change_learning` 10（新登记）、`test_w_channel` 9、`test_map_policy` 6、`test_fitness_base_background` 4、`test_beam_extract` 4、`test_working_map_save` 1 |
| ROS2 humble | `rosiwit_slam_ros2` 编译通过；42 个用例全过（跑了两次）。未上机 |
| 解耦检查 | 通过：把 W 赋给 intensity 的仍只有 4 处调试导出；没有旧刻度的整数运算；变化学习的公式都在 `change_learning.cpp` 里，维护器与流水线只找候选、调模块、写账本 |

**第一次统一测试抓到并修掉的问题。** 真缺陷 2 个：穿透扣分之后没有重算资格（命中、入账、判死处都加了，漏了穿透这一处，跌破门限的点退不出目标）；P2 留下的一处——表面代号到体素键的映射在关单位时被删，同一个表面的穿透在更新的单位里还挂着时，它最后一次被看到的负票会丢（离开视野前的最后 2 m）。测试写错 4 处：把 Merge 任务的世界系点云填成了车体系；判死阶段的远处端点被当成新结构提交；把“恢复”写成了不等帧边界（设计是退出立即生效、恢复在帧边界）；提供者的兜底分块在第一次查询时才建，之前的加点被丢掉。

**评审修复（2026-12-27，整批评审之后）。** 修了 6 处：证据不完整（队列丢帧）的单位的穿透以前只被 W 拒绝、V 照收，现在 V 也不收；`volatility_*` 的取值不是标量时不再让异常冒出启动，只写大 `volatility_exit` 时会报错而不是静默整组回落；后台建好的目标改成“只要不比手里的旧就交接”（以前要求版本完全相等，变化密集时手里的目标一直是旧的）；升格时不再在跟踪线程上做整帧线性去重；没有任何证据的单位以前永远留在等待关闭的表里（P2 时只是漏内存，现在会卡住访问的水位核对），现在照常关掉；重定位器不再收到升过又退出的点，降格也会触发它的刷新。补了 6 个用例（重启后目标与在线一致、重定位器不收退出匹配的点、备用目标的交接规则、叠加层 meta 透传 V 与状态位、提出关闭后再提出、迟到观测不动参照）。

没有执行：实车数据回放、设备上的耗时与内存、ROS2 的建图与定位冒烟、`apply` 模式在任何真实点云上的运行。`apply` 的行为只在合成数据上验证过，出厂配置是 `observe`。



---

# P4：大变化区（2026-12-27）

状态：已实现，核心与 ROS 的编译与测试结果见 P4.8，待实车回放验证。基线 `3fc284f8`（P3 收尾）；本批提交 `42243334`（两个纯模块）、`072d9657`（流水线接线）、`3ca2b246`（配置、登记与文档），以及之后的评审修复提交（见 `git log`）。
设计依据：任务书 5.2、桥接设计（`docs/dev/slam-session-map-bridging-design.md`）、持久工作图设计 6.1。实车回放怎么跑见 [回放说明](slam-working-map-wv-replay.md)。

## P4.1 一句话

底图分数掉下来时不再只有“等判丢”一条路：逐帧的桥接状态机决定何时切到联合目标、何时允许继续局部跟踪、何时隔离；期间用进入变化区前冻结的稳定结构做独立验证，按里程和时长累计误差预算，独立验证通过才刷新。两个开关出厂都关；关着时状态机只在旁算，不改任何流水线状态。

## P4.2 行为变化（开关打开后；关着时没有）

- **进入准备**：可信跟踪中底图分数低于 `monitor.degraded_fitness` 持续 0.5 s，或单帧低于 `accept.min_coverage`。进入的那一帧：切到联合目标（写图门照旧关着，不写长期图）、冻结稳定点集（取纯底图目标，版本过期时先按账本重筛，联合目标不能充当独立证据；优先学习锚，没有时退回 W ≥ `persistency_anchor` 的点并记上“没有来源证明”）、把第一个“分数不够但过桥接写入下限”的局部有效帧强制存成子图的一个新关键帧（临时层的进入帧；机器人静止时子图本来不建帧，不这样做联合目标永远解释不了新结构）。每次进入准备最多强制一帧；冻结只做一次，空就是空。
- **局部桥接**：连续 3 个**连续**的有效帧（运动一致、联合分数 ≥ 0.60，不要求被全局接受；中间一帧无效就重新数）之后进入。
- **准备与局部桥接期间“底图证据不足”都不计入判丢**（帧收敛、运动一致、分数 ≥ `write_fitness_bridging` 时；真实匹配失败、持续分歧、种子失败照旧计）。准备最长 3 s。局部桥接里由状态机自己的计数器与预算决定何时隔离：局部不健康（匹配不被接受或联合分数 < 0.60）累计 3 s；全局不确定度（新鲜的底图探测低于 `monitor.lost_fitness`）累计 3 s；误差预算超限。
- **独立验证**（每帧，对冻结点集）：有效点 ≥ 30、法向扇区 ≥ 2 且法向合矢量（按点数加权）≤ 0.95（两面墙夹角不到约 37° 算一个方向；点数悬殊的垂直墙也可能过不了）、跨度 ≥ 2 m、残差 ≤ 0.2 m、次峰差 ≥ 0.10（或覆盖很低时 ≥ 0.03 且 ≥ 0.3 × 覆盖）。候选位姿 = 固定的平移（±0.5 / 1 / 2 / 3 m 两轴、±1 m 对角）与 ±10° 偏航，**加上从本帧匹配上的稳定点里找出的重复周期**：把抽样的稳定点两两作差，按（长度 0.2 m、方位 10°）分桶数支持，支持多的桶取平均向量做候选，平移后仍有 ≥ 60% 落在稳定点上的才算（周期向量从数据里取，货架行在地图里斜着放也能找到；0.6～4.0 m；每 2 帧找一次、结果缓存，正反两个方向都进候选）——柱距不是 1 m 的、任意朝向的货架整排错位都判多解。验证通过的帧同时刷新误差预算、清全局不确定度；验证不通过且底图探测新鲜并持续低分 3 s → 隔离；探测停更时不计也不清，由预算兜底。
- **回到可信跟踪**需要纯底图连续支撑、经新探测确认的重锚或重新独立定位。同一探测只计一次。下发纠偏不代表已确认。确认后仍在桥接时只刷新预算，退出子图时才恢复可信跟踪。
- **隔离**：准备 3 s 还没凑够有效帧、任一计数器到 3 s、误差预算超限、失锁、切图。隔离走原来的判丢路径（清子图、LOST、重定位），另外作废手里的联合目标与在途的构建结果——否则下一帧的恢复匹配会对着按当前位姿注册的子图原地重锁。
- **误差预算**：误差估计 = 0.05 m + 未验证里程 × (0.02 + sin 1°)。严格大于容差、或未验证里程 / 时长超限 → 隔离。独立验证通过的帧把未验证里程与时长清零；进入新阶段时上一段最后一帧的位移不带进去。
- **新写门**由 `new_write_gate` 独立控制，要求桥接已启用、连续三个新帧满足位姿接受、运动一致、独立验证、学习锚来源和预算约束。机器人需位于冻结中心 10 m 内。最终健康判定后再投递，失锁、假锁、乘梯及交接、走廊退化、回滚窗和 shadow 等禁写条件始终生效。只有本帧学习锚支持的 2 m 空间单元可以入账，命中、穿透和新增分别检查位置。缺少来源证明时不授权。
- 开关打开时，1 Hz 诊断块里原来的“进入桥接”判定不再用；退出桥接仍走原来的两条路。
- 开关关着时（旁算）：冻结点集同样取手里的目标；独立验证每 5 帧做一次、用缩小的固定样本（600 / 300 点、不找周期），冻结点集超过 5000 点就不做，其余帧不复用前次验证作为新证据；进入准备之前发布的底图探测值不算数（与开关打开时的判定一致，旁算不能作废探测值，用时间下限达到同样效果）。

## P4.3 配置

`localization.bridge`（ROS1 `default.yaml` 有同样七键与调整说明；ROS2 出厂配置不加，代码默认关）：

| 键 | 默认 | 说明 |
| --- | --- | --- |
| `enabled` | `false` | 桥接状态机是否改变行为。`false` 时只旁算（`[quality]` 里 `bridge=...(shadow)`） |
| `new_write_gate` | `false` | 新写门。`true` 而预算三个键里有被拒绝的 → 启动时报错并保持关闭（设计决议 5.2：参数未标定时保持关闭） |
| `beam_visibility` | `false` | FastGICP 当前帧遮挡过滤。缺少原始光束时不推断遮挡。 |
| `independent_motion` | `false` | 从可信锚点累计原始轮速与去偏陀螺。数据缺失或机体竖轴无效时不能确认桥接。 |
| `budget_tolerance_m` | `0.30` | 误差估计容差（m）。按路径净空与停靠精度标定；0.30 m 约等于 6.7 m 未验证里程 |
| `max_unverified_m` | `20.0` | 最长未验证里程（m）。要比容差先触发需配到 6.7 m 以下 |
| `max_unverified_s` | `60.0` | 最长未验证时长（s） |

逐键校验：不是布尔 / 不是正数 / 不是标量 → 只拒绝那个键，回落默认值并在启动时报错（布尔键解析失败也报错并回落 `false`）。`bridge` 段写成标量或序列 → 整段按默认值并报错。状态机的其余门限从既有的 `monitor.degraded_fitness`、`monitor.lost_fitness`、`accept.min_coverage` 装配，没有新键。

桥接要求子图开着（`session_map.enabled: true`，出厂就是）且有维护器（`map_maintainer: overlay`）：没有联合目标可切 / 取不到稳定点集时 `bridge.enabled: true` 会被拒绝并在启动时报错，两个开关都保持关闭。

## P4.4 诊断

- `[quality]` 行末尾：`bridge=<stage>[(shadow)] err=<m> unv=<m>/<s> local_bad=<s> global_bad=<s> stable=<0|1>/<有效点>/<扇区>`（没做验证时 `stable=n/a`）。
- 调试 JSON：`bridge{stage, reason, enabled, new_write_gate, err_est_m, unverified_m, unverified_s, local_bad_s, global_bad_s, over_budget, candidate_write, frozen_points, stable_verified, stable_effective, stable_sectors, stable_coverage, stable_coverage_ref, stable_margin}`（`stable_coverage_ref` 是次峰差用的那个子样本上的覆盖，与 `stable_coverage` 抽样数不同时会差一点；没做验证时 `stable_verified` 为 `null`，与 `match.q_support` 同一约定）。
- 阶段变化与每 5 s 一行 `[bridge] [shadow ]stage=... reason=... fit= base= stable= eff= cov= sectors= nres= margin= alias=<周期数>/<候选位姿数> err= unv= local_bad= global_bad= cand= on_submap=`。`cand=` 是状态机的候选授权，**不等于放行**（新写门开关、机器人位置、位姿稳定在写图门里再判；`[quality]` 行的 `stable=` 也只是验证结论）。进入准备时 `[bridge] [shadow ]frozen stable points: N (target M, learning anchors K, source=anchors|w>=anchor)`、`[bridge] submap temp-layer keyframe forced`；子图切换沿用 `[submap_state] OPEN->BRIDGING cause=bridge_controller(prepare)`；隔离 `[bridge] isolate reason=... -> LOST`。

## P4.5 回退步骤

将 `enabled`、`new_write_gate`、`beam_visibility`、`independent_motion` 设为 `false` 并重启。桥接回到旁算，冻结点集、预算和计数器随进程释放。已保存的工作图继续使用 U2，文件回退另见第 7 节。

## P4.6 已知的缺口与未执行的验证

- 短窗运动对照默认生效，可额外打开独立累计对照。需实车标定机体竖轴、轮速时间同步、陀螺偏置及打滑时的容差。
- 空间授权粒度为 2 m 单元，单元内的不同物体仍依赖独立射线和候选证据区分。
- 准备期的临时层进入帧不要求被全局接受（它本来就不可能被接受：底图解释不了）。保护是运动一致、位姿稳、分数过桥接写入下限、关键帧不可信（结算不入账）与后面的独立验证、预算。2026-11-26 那条“桥接时无条件注册会让错位姿污染子图”的风险由这些兜，不再靠 `accepted`。
- 独立验证：次峰差只探平移与偏航，不探旋转周期（环形柱列）；`visible` 用车体原点当传感器位置（只做诊断）；准备与可信跟踪之间可能来回（底图分数在弱线附近时每次都要重建一次联合目标，后台做）；周期候选最多 12 个（含正反方向），混合场景里可能挤掉别的周期；斜置周期的查找靠两两作差分桶，柱距 0.6～4 m 之外的不找。
- 只有平行墙、或门洞规则分布的走廊，独立验证不通过 → 全局不确定度 3 s 后隔离。这是有意的（沿墙不可辨），但意味着这类场景里桥接只能撑 3 s。
- 乘梯与出梯交接均在逐帧禁写条件中。仍需录包验证进出梯状态与时间戳。
- 机器人静止时只强制一帧临时层进入帧；桥接期间再出现的新结构要等机器人移动 / 转向建新关键帧后才进子图。
- 稳定结构验证要求底图带法向（法向为零的点不算扇区）。没有法向的底图永远验证不通过——这是有意的（没有独立支撑就不授权），但意味着这样的图上打开桥接开关只能得到“有界桥接后隔离”。
- 独立验证的开销（**没有在设备上量过**）：开关打开时每帧 1 趟主样本（≤ 3000 点）+ 至多 47 趟候选位姿（22 固定 + 至多 24 周期 + 当前位姿）× 子样本（按覆盖率自适应 400～1200 点），最坏约 5.7 万次最近邻；每 2 帧另加一次周期查找（300 点两两作差 4.5 万对 + 至多 80 个候选 × 300 点）。x86 合成帧上未见帧时延变化，覆盖很低、冻结点集上万点时在设备上可能到几十毫秒——这是回放时要量的第一个数，超了先限 `max_offset_points_cap` 与周期候选数。旁算固定小样本、每 5 帧一次、大树不做。
- 尚缺两个实车 T14 回放、真机性能、5 / 10 / 15 Hz 端到端对照和真实探测触发的完整回滚。合成流水线已覆盖桥接期间纠偏超时隔离，子图单测覆盖纠偏撤权和快照恢复。

## P4.7 任务书 T14、T15 的状态

以上都是单元与集成级的合成数据验证，未经实车验证。

| 编号 | 状态 | 落点与说明 |
| --- | --- | --- |
| T14 原图 0.40、子图 0.99、稳定锚足够 / 一排货架错位 | 部分通过 | 新增 `IndependentStructureSupportsBridgeAtFortyPercent` 和 `AmbiguousStructureRejectsWriteAtFortyPercent`，实测两组合成输入的底图首帧约 0.40、联合分 1.00，分别验证持续跟踪和拒写隔离。另有以下用例。前者：`test_slam_pipeline` 的 `BridgeEndToEndSwitchOnKeepsTrackingThroughOcclusion`（前向视场、不规则门洞的房间、底图 0.49：开关打开后 6 s 不判丢、保持 LOCALIZED；开关关着照旧判丢）；状态机级 `TwoCountersAreIndependent`（验证通过则预算与全局不确定度一起刷新，底图一直低分也不隔离）、`NoteGlobalSupportRefreshesBudgetWithoutChangingStage`（探测重锚落地、桥接保留：只刷新预算）。后者：`NewWriteGateStaysShutWithoutIndependentSupport`（验证不通过 → 不放行、不写，全局不确定度 3 s 后隔离，隔离后不重锁）；状态机级 `RackOffsetNeverWritesAndIsolatesOnBudget`、`StableAnchorsRefreshBudgetAndAuthorize`；独立验证 `StableStructureVerifier.RackPitchOtherThanOneMetreIsNotConstrained`（1.37 / 1.5 / 2.0 / 2.7 / 3.3 m 柱距）、`RackRowRotatedOffAxisIsNotConstrained`（偏离坐标轴 10° / 22.5° / 41°、细柱、2.7 m 柱距）、`RackRowAloneIsAmbiguousEvenAtTruePose`、`RackRowWithAWallIsConstrained`、`LongWallWithSmallCrossFeatureIsNotConstrained`（相对次峰差的反例）、`ShiftedRackRowIsNotConstrained`、`HalfMetrePoseErrorIsVisible`；写门 `CanWriteVerifiedFrameNeedsAllFour`。“回滚无 W/V 污染”由关键帧可信标记保证（没过写图门的帧结算时不入账，P2 已有用例），超时隔离和子图回滚分别有用例 |
| T15 off / observe / apply，及新写门关闭、走廊、电梯、失锁 | 部分通过 | 新写门关闭：`NewWriteGateNeedsBothSwitches`（含 10 m 边界）、`BridgeEndToEndSwitchOnKeepsTrackingThroughOcclusion`（桥接期间长期工作图版本不变、没有投递写图任务）；没有来源证明：`NewWriteGateNeedsLearningAnchorsNotJustBasePoints`（两个开关都开、验证通过、但没有学习锚 → 桥接持续、不授权、不写）、`NewWriteGateProvenanceWiring`（有来源证明 + 连续 3 帧验证通过 → 授权）、`NewWriteGateWritesDuringBridgingWithProvenAnchors`（端到端：从磁盘加载已学习的 U2 图，经 keyframe_submap 的工作图分块路径筛出学习锚 → 桥接期间只经新写门放行、写图任务投递并处理）；走廊 / 电梯 / 假锁 / 失锁 / 回滚窗口 / `shadow`：`ForbiddenConditionsAlwaysBlockWrite`（先拿到授权再逐条打开 → 不授权、不改阶段）、流水线侧 `BridgeForbiddenConditionsAreWired`；只开新写门不开桥接开关：`NewWriteGateNeedsBothSwitches`。V 的三档见 P3.9 |

## P4.8 验证记录（2026-12-27）

环境同 P3。

| 范围 | 结果 |
| --- | --- |
| 核心：P4 相关目标 | 全部通过。`test_slam_pipeline` 47（P3 的 33 加 14 个：2 条直接驱动 `runBridge`、1 条新写门授权、1 条授权接线、1 条配置、1 条退出下限、1 条禁写条件接线、1 条探测年龄、5 条端到端、1 条追踪配置）、`test_bridge_controller` 18（新）、`test_stable_structure_verifier` 16（新）、`test_voxel_trace` 5（新）、`test_map_policy` 7（加 1）、`test_session_map` 29（加 1）、`test_overlay_map_maintainer` 86（含追踪用例与另一会话的用例） |
| 核心：全量套件 | 79 个目标（P3 的 76 个加 3 个新模块测试），69 个通过；未通过的 10 个与 P0 基线逐个相同（3 个既有失败，7 个缺 Sophus 头文件编不过）。最后一次全量在追踪钩子加入后重新链接重跑 |
| ROS1 melodic | 库编译通过。17 组全部通过：`test_slam_pipeline` 47、`test_overlay_map_maintainer` 86（含另一会话提交 `2cadf416` 的用例与追踪用例）、`test_map_evidence` 34、`test_session_map` 29、`test_working_map_io` 20、`test_map_update_worker` 16、`test_working_map_visits` 15、`test_bridge_controller` 18（新登记）、`test_stable_structure_verifier` 16（新登记）、`test_voxel_trace` 5（新登记）、`test_change_learning` 11、`test_w_channel` 9、`test_map_model` 9、`test_map_policy` 7、`test_fitness_base_background` 4、`test_beam_extract` 4、`test_working_map_save` 1。最后一次在追踪钩子加入后的代码上重跑（三路串行） |
| ROS2 humble | `rosiwit_slam_ros2` 编译通过；42 个用例全过。未上机 |
| 解耦检查 | 通过：把 W 赋给 intensity 的仍只有 4 处调试导出；没有旧刻度的整数运算。状态机只依赖 std / Eigen；独立验证只依赖 PCL / Eigen；流水线只接线。相对 P0 基线，`localization_pipeline.cpp` 增加 844 行、`overlay_map_maintainer.cpp` 增加 650 行（后者是 P2 / P3 与另一会话的） |

**接线与第一次统一测试时发现并改掉的问题。** 真缺陷 3 个：独立验证通过以前只刷新预算、不清全局不确定度，真变化区里底图一直低分，桥接撑不过 3 s；`base_credible_streak` 退出的底图下限可以低于进入准备的弱线（`credible_fitness` 配得比 `degraded_fitness` 低时），状态机被反复拉回可信跟踪；隔离以后手里还攥着按当前位姿注册的联合目标，下一帧的恢复匹配对上它、原地重锁，隔离形同虚设。接线本身的 2 处：准备阶段还用底图目标时“有效帧”永远凑不够（新结构不在目标里），改成进入准备就切联合目标；机器人静止时子图不建关键帧，新结构进不了临时层，加了“每次进入准备最多强制一帧”。测试写错 3 处：新写门的冻结点集没传权重通道（按接口约定返回空集）；把“预算键非法时新写门保持关闭”写成了照开；`size()` 是视图点数不是关键帧数。自查（全量回归期间）又抓到 2 个并改掉：底图探测的年龄把稳态钟的纳秒计数当成秒算，年龄恒为 0，停更保护在流水线里形同虚设；独立验证的内点距离没有接 `matcher.inlier_dist`。

**评审修复（2026-12-27，两位评审员：Critical 2、Important 19（两组有重叠）、Minor 30 余条）。** Critical：次峰差只探 ±1 m / ±10° 六个位姿，柱距不是 1 m 的重复货架整排错位会被判“已约束”（未验证写入 + 无界错锁）——改为从本帧匹配上的稳定点里找重复周期加进候选位姿，并补 1.37～3.3 m 柱距的用例；开关关着时旁算在跟踪线程上另建目标（拿维护器锁）、每帧 7 趟最近邻、还打 `[TargetBuild]`——改为冻结点集直接取手里的目标、旁算每 5 帧验证一次。Important：学习锚为空时用没有来源证明的底图点授权新写门（任务书 5.2 禁止）——验证带来源标记，授权只认学习锚；候选授权要连续 3 个新帧验证通过；准备阶段的有效帧要连续；上一段预算漏进下一段；探测重锚落地不退出桥接时既不刷新预算又把修正量算成位移；冻结集为空时每帧重冻结、强制关键帧每帧可触发；次峰差是绝对量惩罚“变化多”——改成相对量；布尔键解析失败静默回落；没有维护器时开关“打开”但状态机不运行；旁算被变化前的旧探测值拉回“回升”；文档漏了准备阶段也不计判丢、准备 3 s 超时、退出在 1 Hz 节拍；“验证不通过 3 s 必隔离”过度承诺；“每帧一次 KD 查询”实为 7 次以上。另按评审补了 10 个用例、删掉状态机里永不触发的“切图”禁写位。

**复审修复（2026-12-27，对上面那一提交）。** Critical：重复周期的候选向量是世界系 8 个方向，货架行斜置（偏 22.5°）时整个漏掉——改为从数据里取（匹配上的稳定点两两作差、按长度与方位分桶数支持），补 10° / 22.5° / 41° 斜置货架的用例。Important：上一轮把“探测重锚落地但底图仍不够”的分支也回到可信跟踪，下一帧就退出子图，保留分支形同虚设——改为只刷新预算、阶段不动；正向写入丢了端到端用例——恢复；验证开销无上界、旁算仍在跟踪线程上付重活——子样本上限 1200、旁算固定小样本、大树不做。Minor 另处理 16 条。

## P4.9 指定体素的逐项追踪（回放工具，出厂关；2026-12-27）

任务书 7.3 要求回放时对指定体素输出观测身份、计票单位、访问号、表面代号、投影距离、判定与拒绝原因、W / V / 状态前后、版本、目标应用时刻。本批加了默认关闭的钩子：`localization.maintainer.trace_voxel: [[x, y, z], ...]`（最多 16 个体素；空 = 关，不打任何行、不做任何事）。行格式与各行的含义见[回放说明 4.2](slam-working-map-wv-replay.md)。

- 实现在维护器的证据落地处（唯一入口、证据聚合、命中与穿透应用、新结构入账、资格翻转），每处最多几行；纯模块 `voxel_trace`（只依赖标准库）负责有界输出与格式，维护器只把字段交进去。
- 开销：关着时零；开着时每次观测最多 64 行标准输出，放在回放里用，不要在设备上常开。
- 用例：`test_voxel_trace`（格式、有界、最多 16 个）、`test_overlay_map_maintainer` 的 `OverlayTrace.WatchedVoxelsGetEvidenceLines`（遮挡—搬走场景：证据、命中、穿透、拒绝各一行；没指定体素一行都不打）、`test_slam_pipeline` 的 `TraceVoxelConfigIsReadPerItem`。
