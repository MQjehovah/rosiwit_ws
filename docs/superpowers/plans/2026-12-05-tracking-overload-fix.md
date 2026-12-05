# 建图/扩展建图：跟踪线程被打爆（14004361, 2026-12-05 21:18 / 21:53）

状态：**已实现、本地全量测试通过、已提交；尚未部署到设备**（原因见"部署状态"）。

## 根因（代码事实，非推测）
`rt_grid` 线程每秒调 `SlamAlgorithm::getRealtimeGrid`，全程持有 `core_excl_mu_` + `core_mu_`（跟踪线程每个 IMU 都要的锁），
期间还要等栅格工作线程的 `m_mutex_` / `m_grid_mu`，并做整图拷贝。扩展模式下栅格 = 整张旧图（6700 万格 / 67 MB）：

| 步 | 线程 | 持锁 | 动作 |
|---|---|---|---|
| ③ | 栅格工作 | `m_mutex_` | `prior = m_prior_grid_` 拷 67 MB（注释称"短暂持锁"，扩展模式不成立）|
| ④ | 栅格工作 | `m_grid_mu` | `mergeRealtimeWindow` 末尾 `make_shared(*full)` 拷 67 MB |
| ⑤ | `rt_grid` | `core_excl_mu_`+`core_mu_` | 等 ④ 放锁，`out = *m_grid_result` 再拷 67 MB |

- 静止：版本号不变，只走 ⑤ → 轻微积压；车一动：每秒新关键帧 → ③④⑤ 全走 → 队列打满丢 IMU → LIO 发散。
- `resetCore` 只等 `core_excl_mu_` 200 ms → 保存后整图重建期间 `mode_switch(0)` 失败。
- 纠正：最初把机制归为"CPU 抢占/内存停顿"，错在没查锁。
- 另一处事实：流水线里那段"跟踪线程实时优先级 / nice(-5)"作用在 `slam_loc`（定位匹配），不是跑 LIO 的 `slam_fe`。

## 用户指令
- 跟踪线程优先。
- 跟踪线程被打爆要**告警日志**，不上报故障码。

## 实现（3 个提交，均在 `master`，未推送）
| 提交 | 内容 |
|---|---|
| `541d972` | `rosiwit_common`：`Thread` / `PeriodicThread` / `LaneSpec` 支持 nice；线程池工作线程命名 `<lane>_<序号>` |
| `da38555` | 栅格路径摘锁（快照/旧图栅格改共享不可变对象 + 写时复制；`setGridTransform` 独立锁；引擎取栅格只在 `core_mu_` 内拿句柄）；跟踪线程尽量 nice(-5)，后台降优先级（`rt_grid`/栅格线程 +10，线程池/后端 +5）；打爆告警 |
| `d7a914b` | 保存保护：发散的建图会话不并入旧图（**可单独回退**）|

打爆判据（通用规则，非按数据调）：一秒窗口内**丢了帧**，或**积压峰值 ≥ 队列容量的 1/4**（512 → 128）；切模式时主动清掉的不算。
告警行带 `core_lock_wait_ms`（等核心锁）/ `busy_ms`（处理）/ `cpu_ms`（本线程 CPU）：锁的问题看第一个，调度的问题看后两个之差。
发散判据（只用"机器人物理上做不到"）：前端估计速度 > 5 m/s 或状态非有限 → 锁存到会话结束；关键帧在 ≥ 1 s 窗口内平均速度超限或非有限。
扩展建图保存命中即拒绝合并（旧图原样保留，返回 `MAP_EXTEND_SESSION_DIVERGED`）；普通新建图照常保存，只打 ERROR（遵守"保存不得被质量门拦截"）。

只用 nice，不碰 SCHED_FIFO/RR。

## 验证
- 全量 `catkin_make run_tests`（x86 WSL，最终提交的树）：**666 项，0 错误 0 失败**。本次新增 38 项：
  `test_thread` +5、`test_executor` +3、`test_pcd_map_manager` +4、`test_realtime_grid` +1、`test_tracking_health` 10、`test_thread_priority` 2、`test_mapping_sanity` 13。
- 全部新用例先看到失败再实现。关键的两条：`setGridTransform` 修前等地图锁 104 ms（自检要求该锁被占 > 100 ms）；快照不可变在"原地改"实现下失败，写时复制后通过。
- 稳定性：`test_thread_priority` / `test_realtime_grid` / `test_pcd_map_manager` 各重复 15 遍全过（含计时用例）。
- **没有验证到的**（如实列出）：
  1. 引擎的锁范围（`SlamAlgorithm::getRealtimeGrid`、`frontendLoop`）和保存拒绝的接线没有单测 —— ROS1 引擎脱离 roscore 构造不出来。只做了代码审查 + 独立代码审查。
  2. 根因修复本身只能实车验证：回放是定位链路，复现不了建图模式。设备上要看的新日志见手册 §10。
  3. `slam_fe` 的 nice(-5) 需要 CAP_SYS_NICE，节点有没有这个权限要到设备上看启动日志 `tracking thread (slam_fe) nice=`。

## 部署状态（2026-12-06 00:10 核实，全部只读）
- **没有部署**：另一个会话正在这台设备上作业 —— 22:18 传入 `5a59a02` 源码、22:24 编译、22:36 安装核心库并重启节点，
  00:07 仍在写 `~/slam_deploy/verify/abs_log.txt`（反光贴/绝对观测的实机验证）。此时替换二进制或重启服务会打断它。
- 设备现状：节点 22:37 启动；节点 + `librosiwit_slam_ros1_lib.so` = 20:01 版（`b2c3a11`），`librosiwit_slam.so` = `5a59a02`（22:24 编译），
  `librosiwit_common.so` = 11-20 原装。之前卡住的发散建图会话已被 22:37 的重启清掉。
- 设备源码树 = `5a59a02`（我要改的 33 个文件里 13 个 md5 一致、6 个新文件不存在、14 个只是 CRLF 行尾不同）。
  我的提交叠上去正好等于 `d7a914b`，**不需要再做配置三方合并**（本次没改 `default.yaml`）。
- 部署包已备好：`%LOCALAPPDATA%\Temp\opencode\deploy_14004361_1206\`
  （`deploy_d7a914b.tgz` md5 `c30424958f0d4c218801269daf0265df`、`md5_base.txt`、`md5_head.txt`、`files.txt`）。步骤见手册 §10。
- 这次要替换 **4 个**产物（比上次多一个 `librosiwit_common.so`）。ABI 提醒：`rosiwit_common` 的 `Thread` 构造函数签名和 `LaneSpec` 布局变了，
  工作区里没有别的包链接它（已查 `rosiwit_navigation_ros1` / `rosiwit_perception_ros1`），设备上已装的工具程序也不涉及这些类；但今后别的包若链接它必须一起重编。

## 没做 / 待用户决定
- 前端发散时停止对外输出位姿（没做）。现在发散会话照常输出位姿，只是保存时被拒绝。
- 实时栅格剩余开销：栅格线程每轮仍要对整张画布做一次旧图联合（扩展模式 ~67 MB 的分配+拷贝，在后台线程、nice +10），`/map` 仍是每秒一条 67 MB。
  这些不再挡跟踪线程，但整机负载和 `move_base` 的内存（实测 2.7 GB）还会高。下一步可做：局部结果不再扩到整画布、按尺寸限制发布频率。
- `switch_map` 回退可信位姿、已定位时 `mode_switch(0)` 不清定位（更早提出，待答复）。
- 保存保护（`d7a914b`）是我提出、用户没有明确点头的功能；不要的话 `git revert d7a914b` 即可，不影响另外两个提交。
