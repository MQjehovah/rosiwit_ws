# 地面约束 ground_plane 与 none 乘梯位姿修复 — 设计

日期：2026-12-09　状态：已实现；AO3 原生 arm64 编译 + 单测通过；待现场验证

## 背景

现场 BP6 / AO7 两台车的雷达都是 ~39° 俯装。两个独立问题：

1. **`planar.mode: ground_plane` 在工作站附近姿态（roll/pitch）被带歪。**
2. **`planar.mode: none` 进出电梯时位姿歪（z 掉、姿态偏）。**

## 根因

### ground_plane

`PlanarConstraint::apply` 的 ground_plane 分支：

- `up = pose.rot * UnitZ`：`pose` 是 **lidar→map**，`pose.rot * UnitZ` 是雷达自身 +Z，不是车体竖直。
  39° 俯装时这会把它自己的安装角“拧平”，现场 `after_planar roll≈-0.2°、pitch≈4.8°` 即由此来。
- `z = gz + sensor_height`，`sensor_height` 首帧自标定 `pose.z - gz`；首帧位姿不对就永久污染，
  且 `setMap()` 不重置标定。现场 `z≈0.15`。
- 地图地面用 `groundAt()` 的 1.5m 半径最低点带；工作站/充电桩下方有更低的金属结构，最低点不是地面，
  `gz` 取到桩子底部。

另外：地面点一旦被遮挡，本分支没有有效性判断和回退，匹配结果直接落进输出。

另外两个现场才暴露的前提（builder check 补充）：

- 传给匹配/平面约束的 `scan` 是 `prepareScan()` 的输出：**已转到 IMU/车体系并做了高度带裁剪**
  （`matcher.match_z_min: 0.15`，地板点已被去掉）。ground_plane 必须使用**裁剪前**的点云，
  否则拟合到的是墙底边，不是地面。
- 雷达→IMU 外参在本机是 identity（启动日志 `r_il = I`），但代码按通用情况处理：
  地面点云的安装旋转用 `base←IMU = r_base_lidar * r_ilᵀ`。

### none + 电梯

`none` 在 `PlanarConstraint::apply` 第一行就返回，核心 `planarizePose` 也不生效。
电梯（金属盒 + 弱几何 + 换图）里 ICP 能给出 fitness 0.99 但 z/roll/pitch 错的解，没有约束能拦住。

## 目标 / 非目标

目标：

1. `ground_plane` 在任意安装角下，用**车体系**估计地面并约束位姿；地面不可观测时保持水平姿态、不拽 z。
2. 地图地面参考对“桩子/结构最低点”鲁棒。
3. `none` 在电梯期间使用 2D 位姿的同时，把 z / roll / pitch 一起约束：
   - 进入电梯时记下当前 z 和**当前姿态**，电梯期间保持；
   - 2D 强拉只改 x/y/yaw，z 与 roll/pitch 沿用锁定值（不依赖标称安装角）。
4. 退出电梯立即恢复 `none` 的完全自由，且不发生 z 回跳。

非目标：

- 不改 2D AMCL 算法、不改绝对观测融合/EKF “2D 不观测 z”的假设。
- 不改 `lock_zrp` 行为。
- 不做自动出 deb / 自动装机。

## 设计

### A. `ground_plane`（核心 `PlanarConstraint`）

1. `PlanarConstraint::setMountExtrinsic(R_base_imu)`。来源与 `planarizePose` 一致：
   `LocalizationPipeline::init()` 里解析出的 `m_base_r`（IMU==lidar 时）和运行时
   `setMountExtrinsic(r_base_lidar, r_il, ...)` 注入的 `r_base_lidar * r_ilᵀ`。
2. 地面点云 = `prepareScan()` **裁剪前**的车体系点云（`prepareScan` 增加可选 out 参数），
   不是匹配用的裁剪后点云。
3. 每帧 `R_base = pose.rot * R_blᵀ`；地面法向先从传感器/车体系拟合，再转到 map 系：
   `n_map = R_base * n_body`。
4. **扫描地面在车体系拟合**：`p_base = R_bl * p_sensor`，取最低 z 带、PCA 最小特征向量为法向。
   有效条件：点数 ≥ `floor_min_points`、`n_body.z() ≥ cos(max_tilt_deg)`、平面内两个方向都要有延展
   （排除细线/圆环）、候选点上方同一 0.2m 柱**没有大量竖直结构**（排除墙底边/货架底边）。
5. roll/pitch：扫描地面在 map 系的法向 `n_map` 对到**地图地面法向 `gn`**（平地 `gn≈+Z`，
   坡道跟随地面）；单帧修正 ≤ `max_correction_deg`。不能用 `pose.rot*UnitZ` 当车体上轴。
6. z：`dz = gz - F`（`F` = 扫描地板平面在机器人 (x,y) 处的高度），单帧限幅 `max_z_step`；
   `|dz|>5m` 视为异常整帧不修。
7. **地图地面参考鲁棒化**：邻域 9 点调 `groundAt` 取中值，离散超过 `ground_spread` 判不可信；
   `setMap()` 时额外算**全图地面高度中值**，局部地面与全图中值差超过 `max_z_step`（桩子/结构）时
   用全图中值；邻域全被结构占满也退回全图中值。
8. **地面不可观测（遮挡）**：保持车体水平（保留 yaw），z 不动。
9. 删除 ground_plane 路径上的 `sensor_height` 首帧自标定。
10. 平面约束在**融合之后、输出限速之前**调用，保证发布出去的位姿就是被约束过的；
    依赖 `prepareScan` 的裁剪前点云。

### B. `none` 电梯 z / 姿态锁（核心 `LocalizationPipeline`）

1. 新增 `ILocalization::setElevatorActive(bool)`，经 `SlamPipeline` 转发到 `LocalizationPipeline`；
   `ISlamAlgorithm` + ROS1 `SlamAlgorithm` 同步转发。
2. ROS1 `liftTypeCB`：`area_type == 1` → active，`0/-1` → inactive。
3. `LocalizationPipeline`：
   - `std::atomic<bool> m_elevator_active`（跨线程写）。
   - `std::atomic<bool> m_elevator_lock`、`std::atomic<double> m_elevator_z`、`m_elevator_rot`（帧线程读写，mutex 保护）。
   - `onLidar` 帧首：**只有状态 LOCALIZED** 的上升沿才捕获
     `m_elevator_z = m_pose.trans.z()`（雷达系 z）和 `m_elevator_rot = m_pose.rot`；
     下降沿清锁。
   - `setMapImpl()` 换图时清锁，等新图位姿 LOCALIZED 后重新捕获（各层图地面 z=0，
     `switch_map` 的 `force_z_zero` 保证新图 base z=0）。
   - `planarizePose()` 增加电梯锁：`m_fix_planar || m_elevator_lock` 时锁车体姿态；
     电梯锁时用 `lockPoseToAttitude(p, hold_rot, hold_z)`：
     **roll/pitch 直接保持进梯瞬间的值**（含安装角/匹配残差，不依赖标称安装角），
     yaw 用当前位姿，z 用保持值。
   - 该函数作用于猜测、匹配结果，因此融合/EKF 内部状态也保持在锁定值；退出时不回跳。
   - 融合后、输出限速前再调一次 `planarizePose(out_pose)` 作最终兜底。
4. 2D AMCL 位姿本来就用当前位姿 z 填写 `position.z`；锁定后即等价于“强拉时也给定 z”。

### C. 配置

`PlanarConstraintConfig` 增加：

| 键 | 默认 | 含义 |
|---|---|---|
| `floor_min_points` | 80 | 车体系地面带最少点数 |
| `max_z_step` | 0.30 | 单帧 z 修正上限 / 与地图地面的最大可信偏差 |
| `ground_spread` | 0.15 | 邻域地图地面高度离散上限 |

`default.yaml` 补注释，不改变出厂 `mode` 与其它值。

## 测试

`src/rosiwit_slam/test/test_planar_constraint.cpp`：

1. 39° 俯装下，平坦地图 + 车体系水平地板，位姿带 5° 错误倾斜 → 修正后车体系 roll/pitch≈0，
   地板落到地图地面。
2. 地面被遮挡（扫描只有竖直墙）→ 车体保持水平，z 不变。
3. 地图中心有一块更低的“桩子”结构，周围是地面 → 不被最低点拉走。
4. 电梯锁 helper：任意错误姿态 + 安装角 → 车体水平、yaw 保持、z 命中保持值。

## 现场验证

- BP6：`ground_plane` 在工作站/电梯口确认 roll/pitch 与 z；再 `none` 进出梯确认 z/姿态保持。
- AO7 复核 `accept.mode=1` 不受影响。
- 验证通过后再出 0.1.17 deb。回滚：删现场覆盖或改回 `lock_zrp`。

## 已知边界

- **各层地图地面 z 基准**：电梯期间保持的 z 是进梯时雷达在地图系的 z。该方案假设每层图
  地面 z 都是 0（`switch_map` 的 `force_z_zero` 已保证新图 base z=0）。换图时清锁并等新图
  LOCALIZED 后重新捕获；若某站点图不是归一化基准，需要在现场复核。
- **释放时机**：`area_type` 从 1 变 0/-1（应用层“出梯后到达电梯前点”）立即释放。
  如果新图地面基准与保持值不一致，释放时可能有一次性 z 台阶；目前按归一化地图假设不做渐变。
- `ground_plane` 的地面点云来自 `prepareScan` 裁剪前的车体系点云；若将来 `match_z_min`
  以上仍有地面残留，不影响最低带拟合。
