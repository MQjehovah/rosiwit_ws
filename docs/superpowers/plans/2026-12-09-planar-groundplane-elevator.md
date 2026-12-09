# 地面约束 ground_plane 与 none 乘梯位姿修复 — 实施计划

设计：`docs/superpowers/specs/2026-12-09-planar-groundplane-elevator-design.md`

约定：每个任务先写/改测试并确认失败，再改实现；改完跑目标测试。工作区有其它未提交改动时只 `git add` 本计划的文件。

## 任务 1：测试基建 + 新测试（先红）

文件：`src/rosiwit_slam/test/test_planar_constraint.cpp`

1. 增加辅助函数：
   - `M3D mountPitched(double deg)`：`AngleAxisd(deg, UnitX())`，模拟 ~39° 俯装。
   - `floorPointsBase(h)`：车体系地面 `z=-h` 的网格。
   - `wallPointsBase()`：车体系竖直墙（2m 方框，z=-1.2..1.5），**没有水平地面**。
   - `sensorCloud(R_bl, base_pts)`：`p_sensor = R_blᵀ * p_base`，生成雷达/IMU 系扫描。
   - `mkTiltedLidarPose(R_bl, yaw_deg, tilt_deg, z, x, y)`：
     `pose.rot = AngleAxisd(tilt, UnitX()) * Rz(yaw) * R_bl`（在正确姿态上叠错误倾斜）。
   - `mkFlatMap()`：z=0 的平面。
   - `mkMapWithLowPatch(cx,cy,cell)`：机器人所在格是 z=-0.6 的低结构，其余 z=0。
   - `baseRP(pose, R_bl)`：`R_base = rot*R_blᵀ` 的 roll/pitch（deg）。
2. 新测试：
   - `GroundPlaneLevelsBodyUnderPitchedMount`：39° 安装 + 5° 错误倾斜 + 位姿 z=0.8（真实应 1.5），
     扫描是用**固定传感器高度**生成的地面（不随位姿 z 变化）；连跑 15 帧后车体系
     roll/pitch < 0.5°，`pose.z → 1.5 ± 0.1`。
   - `GroundPlaneHoldsLevelWhenFloorOccluded`：扫描只有竖直墙，位姿带 5° 倾斜；
     apply 后 roll/pitch < 0.5°，`pose.z` 不变。
   - `GroundPlaneIgnoresDockLowPatch`：地图在机器人所在 1m 格有一块 z=-0.6 的低结构，周围 z=0；
     扫描有水平地面；连跑 12 帧后 `pose.z → 1.5 ± 0.1`（不被 -0.6 拉走）。
   - `ElevatorLockLevelsBodyAndHoldsZ`：见任务 5。
3. 跑 `test_planar_constraint`，确认新测试失败。

## 任务 2：配置字段

文件：`src/rosiwit_slam/include/slam_core/localization_stage_types.h`

在 `PlanarConstraintConfig` 增加：

```cpp
int    floor_min_points = 80;   // ground_plane: 车体系地面带最少点数
double max_z_step = 0.30;       // ground_plane: 单帧 z 修正限幅(m); 超过 5m 视为异常拒绝
double ground_spread = 0.15;    // ground_plane: 邻域地图地面高度离散上限(m)
```

文件：`src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp`（init 里 planar 段）

```cpp
m_planar_cfg.floor_min_points = getv<int>(plc, "floor_min_points", m_planar_cfg.floor_min_points);
m_planar_cfg.max_z_step       = getv<double>(plc, "max_z_step", m_planar_cfg.max_z_step);
m_planar_cfg.ground_spread    = getv<double>(plc, "ground_spread", m_planar_cfg.ground_spread);
```

## 任务 3：PlanarConstraint 注入安装外参 + 裁剪前点云

文件：`src/rosiwit_slam/include/algorithms/localization/constraints/planar_constraint.h`

```cpp
void setMountExtrinsic(const M3D& r_base_lidar);
void apply(PoseStamped& pose, const CloudType::Ptr& scan = nullptr,
           const CloudType::Ptr& ground_scan = nullptr);
...
M3D m_R_bl = M3D::Identity();
bool m_have_mount = false;
double m_ground_ref_z = 0.0;
bool m_ground_ref_valid = false;
bool fitFloorBody(const CloudType& scan, Eigen::Vector3d& n_body,
                  Eigen::Vector3d& c_body) const;
bool robustGroundAt(double x, double y, double& gz, Eigen::Vector3d& gn) const;
void applyGroundPlane(PoseStamped& pose, const CloudType::Ptr& ground_scan);
```

文件：`localization_pipeline.{h,cpp}`
- `prepareScan(..., CloudType::Ptr* uncropped = nullptr)`：在高度裁剪前把车体系点云写出去。
- `onLidar` 的定位路径：`CloudType::Ptr ground_scan; scan = prepareScan(f, guess, &ground_scan);`
- `init()` 里 `m_planar.configure()` 后：`if (m_base_r_valid) m_planar.setMountExtrinsic(m_base_r);`
- `setMountExtrinsic()` 里：`m_planar.setMountExtrinsic(r_base_lidar * r_il.transpose());`
  （ground_scan 是裁剪后的 IMU 系点云，安装旋转是 base←IMU）
- 平面约束移到**融合之后、输出限速之前**：`m_planar.apply(out_pose, scan, ground_scan);`

## 任务 4：ground_plane 重写

文件：`src/rosiwit_slam/src/algorithms/localization/constraints/planar_constraint.cpp`

1. `fitFloorBody`：
   - 点数 < 200 → false。
   - 扫描点乘 `m_R_bl` 变到车体系，取 z 的 5% 分位 `zlo`。
   - 拟合 `[zlo-0.2, zlo+0.35]` 带：点数 < `floor_min_points` → false。
   - PCA 最小特征向量为法向，`n.z()<0` 翻转；`n.z() < cos(max_tilt_deg)` → false。
   - 输出 `n_body`、质心 `c_body`。
2. `robustGroundAt`：
   - 采样中心 + 0.4/0.8m 八方向共 9 点；优先 `m_store->groundAt`，否则 `query`。
   - 法向 `n.z() < cos(max_tilt_deg)` 丢弃；有效 < 3 → false。
   - 取中值，保留与中值差 ≤ `ground_spread` 的点；保留 < 3 → false；输出其中值。
3. `applyGroundPlane`：
   - `R_bl = m_have_mount ? m_R_bl : Identity`；`R_base = pose.rot * R_blᵀ`。
   - 地面不可用：只把车体姿态锁水平（保留 yaw）：`pose.rot = Rz(yaw)*R_bl`，z 不动，返回。
   - 地面可用：`robustGroundAt` 得 `gz, gn`（不可信则整帧返回，不改姿态/高度）。
   - `n_map = R_base*n_body`；`n_map.z() ≥ cos(max_tilt)` 且 `gn.z() ≥ cos(max_tilt)` 且
     修正角 ≤ `max_correction_deg` 时，`q = setFromTwoVectors(n_map, gn)`，
     `pose.rot = (q*R_base)*R_bl`。**不要用 pose.rot*UnitZ 当车体上轴**。
   - z：用旋转后的 `R_base` 求地板在机器人 (x,y) 处的 map 高度 `F`；`dz = gz - F`；
     `|dz|>5` → 不修；`pose.z += clamp(dz, ±max_z_step)`。
4. `robustGroundAt`：邻域 9 点取中值；`setMap()` 时算全图地面高度中值；局部与全图差
   超过 `max_z_step` 或邻域全被结构占满 → 用全图中值。
5. `fitFloorBody`：车体系最低 z 带 + PCA；点数/法向/平面内两方向延展/候选点上方同柱
   有竖直结构（墙底边）都要过滤。

跑任务 1 的测试至全绿。

## 任务 5：电梯锁 helper + 测试

文件：`src/rosiwit_slam/include/slam_core/slam_types.h`（`PoseStamped` 定义之后）

```cpp
/// 锁住进入电梯时的姿态: roll/pitch 用 hold_rot 的"去 yaw"部分, yaw 用当前位姿的,
/// 并把雷达 z 设为 z. 不依赖标称安装角 (现场安装角可能不准).
inline void lockPoseToAttitude(PoseStamped& p, const M3D& hold_rot, double z) {
    const double yaw_now = std::atan2(p.rot(1, 0), p.rot(0, 0));
    const double yaw_hold = std::atan2(hold_rot(1, 0), hold_rot(0, 0));
    const M3D R_tilt =
        Eigen::AngleAxisd(-yaw_hold, V3D::UnitZ()).toRotationMatrix() * hold_rot;
    p.rot = Eigen::AngleAxisd(yaw_now, V3D::UnitZ()).toRotationMatrix() * R_tilt;
    p.trans.z() = z;
}
```

文件：`test_planar_constraint.cpp` 增加 `ElevatorLockHoldsEntryAttitudeAndZ`：
进梯姿态 yaw 30° + 安装角 + 3° 倾斜；当前位姿 yaw 60° + 7° 倾斜；
`lockPoseToAttitude(p, R_hold, 1.48)` 后去掉各自 yaw 的 roll/pitch 部分完全一致、z=1.48、
yaw 是当前 60°。

## 任务 6：核心电梯状态

文件：`src/rosiwit_slam/include/slam_core/i_localization.h`

```cpp
/// 电梯期间: 2D 定位为主, 同时把 z/roll/pitch 锁到进梯时的值.
virtual void setElevatorActive(bool /*on*/) {}
```

文件：`src/rosiwit_slam/include/slam_core/i_slam_algorithm.h`

```cpp
/// 电梯状态转发给定位流水线 (默认忽略).
virtual void setElevatorActive(bool /*on*/) {}
```

文件：`src/rosiwit_slam/include/slam_core/slam_pipeline.h`

```cpp
void setElevatorActive(bool on) override;
```

文件：`src/rosiwit_slam/src/slam_core/slam_pipeline.cpp`

```cpp
void SlamPipeline::setElevatorActive(bool on) {
    if (m_localization) m_localization->setElevatorActive(on);
}
```

文件：`src/rosiwit_slam/include/algorithms/localization/localization_pipeline.h`

```cpp
void setElevatorActive(bool on) override;
...
std::atomic<bool> m_elevator_active{false};
std::atomic<bool> m_elevator_lock{false};
std::atomic<double> m_elevator_z{0.0};
mutable std::mutex m_elevator_mu;
M3D m_elevator_rot = M3D::Identity();
```

文件：`localization_pipeline.cpp`

```cpp
void LocalizationPipeline::setElevatorActive(bool on) { m_elevator_active.store(on); }
```

`onLidar()` 持 `m_state_mu` 后、处理 pending init 之前：

```cpp
const bool elev_now = m_elevator_active.load();
if (elev_now && m_status == LOCALIZED && !m_elevator_lock.load()) {
    m_elevator_z.store(m_pose.trans.z());
    { std::lock_guard<std::mutex> lk(m_elevator_mu); m_elevator_rot = m_pose.rot; }
    m_elevator_lock.store(true);
} else if (!elev_now && m_elevator_lock.load()) {
    m_elevator_lock.store(false);
}
```

`setMapImpl()` 开头：`m_elevator_lock.store(false);`（换图后旧 z 基准作废，等新图 LOCALIZED 重新捕获）。

`planarizePose()` 开头：

```cpp
const bool elev_lock = m_elevator_lock.load();
if ((!m_fix_planar && !elev_lock) || !m_base_r_valid) return;
if (elev_lock) {
    M3D hold_rot;
    { std::lock_guard<std::mutex> lk(m_elevator_mu); hold_rot = m_elevator_rot; }
    lockPoseToAttitude(p, hold_rot, m_elevator_z.load());
    return;
}
```

融合块结束后、输出限速前：

```cpp
if (m_elevator_lock.load()) planarizePose(out_pose);
```

## 任务 7：ROS1 接线

文件：`ros1_ws/src/rosiwit_slam_ros1/src/engine/slam_algorithm.h`

```cpp
/// 电梯状态: 2D 定位期间同时锁 z/roll/pitch.
void setElevatorActive(bool on) { if (algo_) algo_->setElevatorActive(on); }
```

文件：`ros1_ws/src/rosiwit_slam_ros1/src/interface/subscribers.cpp`（`liftTypeCB`）

在解析出 `area_type` 后：

```cpp
engine_.setElevatorActive(area_type == rosiwit_slam::kElevatorAreaTypeOn);
```

## 任务 8：配置注释

文件：`ros1_ws/src/rosiwit_slam_ros1/config/default.yaml` 的 `localization.planar`

- 在 mode 注释里写清：`none` = 不约束，但电梯期间由应用层 `lift_type=1` 触发 z/roll/pitch 锁；
- `ground_plane` = 车体系地面估计，地面不可观测时保持水平；
- 增加三个新键与默认值。

## 任务 9：构建与测试

WSL Ubuntu-18.04：

```bash
source /opt/ros/melodic/setup.bash
cd /mnt/e/rosiwit_ws/ros1_ws
catkin_make --pkg rosiwit_slam_ros1 --make-args test_planar_constraint -j8
./devel/lib/rosiwit_slam_ros1/test_planar_constraint
```

（若目标名不对，用 `catkin_make run_tests_rosiwit_slam_ros1_gtest_test_planar_constraint`。）

**实际执行（2026-12-09）**：在 14003AO3（arm64 原生）编译，因为本机 WSL 的 SLAM 工作区没有现成 build。
- 同步 `src/rosiwit_slam`、`src/rosiwit_common`、`ros1_ws/src/rosiwit_slam_ros1` 到
  `/home/xzrobot/rosiwit_ws`；原目录备份在 `backup_planar_1209/`。
- `catkin_make --pkg rosiwit_slam_ros1 --make-args test_planar_constraint -j4` → `EXIT=0`（全核心 + ROS1 接口）。
- `test_planar_constraint` → **10/10 通过**。

## 任务 10：现场验证（代码合入后）

1. BP6 现场配置 `planar.mode: ground_plane`，重启；在工作站、电梯口看
   `/slam/info` 与 `[pose_cmp] after_planar` 的车体 roll/pitch、z。
2. BP6 改 `planar.mode: none`，进出电梯；确认 `lift_type=1` 期间
   roll/pitch 水平、z 不下降，出梯后恢复自由且无 z 回跳。
3. 失败回滚：删 `/opt/xzrobot/config/rosiwit_slam/config.yaml` 或改回 `lock_zrp`，重启。
4. 验证通过后再定 0.1.17 deb，不自动装机。
