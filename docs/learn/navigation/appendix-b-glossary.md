# 附录 B 术语表（中英对照）

## 地图、坐标与定位

| 中文 | 英文 | 说明 |
|---|---|---|
| 导航 | navigation | 定位、规划、控制与安全的整体系统 |
| 点到点导航 | point-to-point navigation | 从起点到单个目标的任务 |
| 覆盖作业 | coverage task | 按区域完成清扫/巡检等覆盖任务 |
| 世界系/地图系 | map / world frame | 全局固定参考系 |
| 里程计系 | odom frame | 连续但有漂移的参考系 |
| 车体系 | base_link / base_footprint | 固定在车体上的参考系 |
| 足迹/碰撞轮廓 | footprint | 用于避障的真实车体多边形轮廓 |
| 外参 | extrinsic | 传感器/车体间的刚体变换 |
| 位姿 | pose | 位置 + 姿态（2D 为 `x,y,yaw`；3D 为 SE(3)） |
| 定位健康 | localization health | 位姿可信程度的整体判断，统一五态：INIT / CREDIBLE / DEGRADED / LOST / RELOCATE |
| 初始化/未确认 | INIT | 启动、换图、尚未确认位姿，或重定位候选位姿的验证期 |
| 可信 | CREDIBLE | 定位正常、位姿可信跟踪 |
| 降级 | DEGRADED | 位姿仍可用但可信度下降，需限速/限制任务 |
| 丢失 | LOST | 位姿不可信，必须安全停车 |
| 重定位 | RELOCATE | 主动重定位阶段；实现上可并入 INIT 或独立枚举 |
| 位姿年龄 | pose age | 当前时间与位姿时间戳之差 |
| 重定位 | relocalization | 丢失后重新确定全局位姿 |
| 定位跳变 | pose jump | 位姿在相邻时刻发生非连续跳变 |

## 地图与代价地图

| 中文 | 英文 | 说明 |
|---|---|---|
| 占据栅格 | occupancy grid | 表示占据/自由/未知的栅格地图 |
| 未知区域 | unknown space | 没有观测信息的区域，策略需显式配置 |
| 可通行区域 | traversable / free space | 允许规划/通行的区域 |
| 代价地图 | cost map / costmap | 规划用的分层代价场 |
| 代价地图图层 | costmap layer | 静态、障碍、体素、禁行等分层 |
| 膨胀 | inflation | 让障碍附近产生递增代价/清障距离 |
| 清障距离 | clearance | 到最近障碍的距离 |
| 禁行区 | keepout / forbidden zone | 禁止进入或特别标记的区域 |
| 距离场 | distance field / ESDF | 每个位置到最近障碍的距离查询 |
| 局部窗口 | local window / rolling window | 随车移动的局部地图范围 |
| 局部代价地图 | local costmap | 用于局部避障/控制的高频地图 |

## 规划

| 中文 | 英文 | 说明 |
|---|---|---|
| 全局规划 | global planning | 起点到目标的可通行路径搜索 |
| 局部规划 | local planning | 短时域内避障与速度/轨迹生成 |
| 路径 | path | 有序路点/曲线，通常不含时间 |
| 轨迹 | trajectory | 含时间、速度、加速度的路径 |
| 启发式函数 | heuristic | A* 中预估到目标的代价 |
| 可采纳启发式 | admissible heuristic | 不高估真实代价的启发式 |
| 混合 A* | Hybrid A* | 考虑车辆运动基元的连续状态规划 |
| 运动基元 | motion primitives | 车辆可执行的基本运动片段 |
| 路径平滑 | path smoothing | 优化转角/曲率/贴边程度 |
| 路径居中 | path centering | 让路径尽量处于通道中央、保留余量 |
| 速度剖面 | speed profile | 路径上每点的速度/加速度限制 |
| 轨迹参数化 | trajectory parameterization | 将路径转为带时间/速度的轨迹 |
| 重规划 | replanning | 障碍/偏离/失败后重新生成路径 |
| 路径进度 | path progress | 沿整条路径的累计弧长/索引 |

## 局部规划与控制

| 中文 | 英文 | 说明 |
|---|---|---|
| 纯跟踪 | Pure Pursuit | 基于前视点的圆弧路径跟踪控制器 |
| 调节纯跟踪 | RPP / Regulated Pure Pursuit | 带曲率/障碍/目标调速的 Pure Pursuit |
| 动态窗口法 | DWA / Dynamic Window Approach | 在速度空间采样并前向评价的局部规划器 |
| 时间弹性带 | TEB / Timed Elastic Band | 用图优化求解局部轨迹的方法 |
| 模型预测控制 | MPC | 滚动时域优化控制 |
| 模型预测路径积分 | MPPI | 采样式轨迹优化控制 |
| 线性二次调节 | LQR | 基于线性二次型代价的反馈控制 |
| 前视距离 | lookahead distance | Pure Pursuit 在路径上取前视点的距离 |
| 横向误差 | cross-track / lateral error | 车体相对参考路径的横向偏差 |
| 航向误差 | heading / yaw error | 车体朝向相对路径切向的偏差 |
| 曲率 | curvature | 路径弯曲程度，`κ = ω/v` |
| 侧向加速度 | lateral acceleration | `v²·κ`，影响弯道速度上限 |
| 速度整形 | velocity shaping | 对加速度/jerk/角速度做限幅平滑 |
| 前馈 | feedforward | 按参考运动直接给出的控制量 |
| 饱和 | saturation | 执行器达到速度/加速度上限 |

## 安全与恢复

| 中文 | 英文 | 说明 |
|---|---|---|
| 安全层 | safety monitor / safety filter | 最终输出前的独立限速/停车闸门 |
| 控制屏障函数 | CBF / Control Barrier Function | 通过最小修改控制量满足安全约束 |
| 看门狗 | watchdog | 独立检测超时并触发停车 |
| 减速 | slowdown | 按清障/定位健康降低速度 |
| 安全停车 | safe stop / emergency stop | 零速/刹车并禁止继续前进 |
| 恢复 | recovery | 重规划、等待、后退、任务降级等动作 |
| 脱困 | escape | 从卡住/窄道中退出 |
| 动态障碍 | dynamic obstacle | 会移动的障碍物 |
| 碰撞检测 | collision checking | 用 footprint 与障碍做几何相交检测 |
| 旋转包络 | swept/rotation envelope | 原地旋转时车体扫过的范围 |
| 误停 | false stop | 无实际风险却触发停车 |
| 漏停 | missed stop | 有风险但安全层未触发 |

## 任务与覆盖规划

| 中文 | 英文 | 说明 |
|---|---|---|
| 任务状态机 | task state machine | IDLE / PLANNING / EXECUTING / RECOVERY 等状态迁移 |
| 目标 | goal | 任务下发的终点/作业目标 |
| Action | ROS Action | 带反馈/取消的长时间任务接口 |
| 区域分解 | zone partitioning | 把大区域分成规则子区 |
| 弓字形路径 | boustrophedon / zigzag path | 往返平行路径覆盖 |
| 子区 | zone / subregion | 分区后的作业子区域 |
| 覆盖率 | coverage rate | 已覆盖面积占可作业面积比例 |
| 重复率 | overlap / repeat rate | 重复覆盖面积占已覆盖面积比例 |
| 漏扫 | missed area | 可作业区域内未覆盖的部分 |
| 断点续扫 | resume from breakpoint | 中断后从记录进度继续作业 |
| 掉头 | U-turn | 相邻覆盖行/子区之间的转向衔接 |

## 评估与工程

| 中文 | 英文 | 说明 |
|---|---|---|
| 任务成功率 | task success rate | 端到端成功完成任务的比例 |
| 横向误差 RMS | cross-track RMSE | 横向误差的均方根统计 |
| 最小清障距离 | minimum clearance | 全程 footprint 到障碍的最小距离 |
| 安全层干预率 | safety intervention rate | 触发限速/停车/恢复的任务占比 |
| 回放 | replay | 用录制的 bag 离线复现运行 |
| 仿真验收 | simulation acceptance | 在仿真中批量执行回归场景 |
| 参数联动 | parameter coupling | 速度、加速度、窗口、安全距离等需一致约束 |
| 启动自检 | startup self-check | 启动阶段检查话题、地图、外参、footprint 等 |
| 灰度发布 | canary / staged rollout | 小范围先验证再全量部署 |
| 可观测性 | observability | 通过日志、指标、调试话题定位问题 |
