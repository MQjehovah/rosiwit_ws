# 顶视鱼眼关键帧视觉辅助定位（VSLAM sidecar）设计

- 日期：2026-12-30
- 状态：方案评审中（未实现）
- 关联：
  - `docs/superpowers/specs/2026-12-30-topview-fisheye-vo-aux-design.md`（M1：帧间平面 VO）
  - `docs/superpowers/plans/2026-12-30-topview-fisheye-vo-aux.md`（M1 实施计划）

## 0. 与上一版方案对照

| 项 | 上一版（已提交 M1） | 本方案（M2） |
|---|---|---|
| 定位形态 | 帧间 3DoF 平面 VO | 关键帧特征地图 + 回环/重定位候选 + 局部 pose graph（VSLAM sidecar） |
| 输出 | `/slam/fisheye_vo_odom` 相对增量 | 保留 VO；新增 `/slam/fisheye_candidate` 候选（loop/reloc） |
| 视觉地图 | 无 | sidecar 内部关键帧特征地图（ORB + 天花板平面点 + 位姿），不持久化、不写全局地图 |
| 累计漂移 | 无修正能力 | 多帧确认 + 候选检索 + 经核心激光校验后加回环约束 |
| 回环/重定位 | 无 | 先出候选；核心用轨迹一致性 + 激光 ICP/NDT 匹配校验，通过才注入 |
| 尺度/退化 | 已知天花板平面高度，仅短时辅助 | 不变；平面退化时质量分降权，失败不出约束并退回激光 |
| 默认开关 | `global.input.use_fisheye_vo: false` | 保持；新增 `use_fisheye_vslam: false` 控制候选消费 |
| 对激光主定位 | 不改变 | 不改变；激光仍是唯一全局定位与地图写入来源 |

## 1. 目标与非目标

### 目标
1. 顶视鱼眼 sidecar 维护**内部视觉关键帧地图**：关键帧时间戳、视觉位姿、ORB 描述子、天花板平面 2D 点、质量统计。
2. 支持两类候选：
   - `loop`：当前关键帧与历史关键帧重访，给相对 3DoF 位姿与协方差/得分；
   - `reloc`：跟踪丢失或启动后，当前帧与历史关键帧的匹配候选。
3. 核心新增 ROS 无关的 `VisualCandidateValidator`：
   - 用核心位姿历史做轨迹一致性检查；
   - 用激光扫描与地图做匹配（复用现有 `IScanMatcher`/NDT）复核候选位姿；
   - 校验通过的 loop 才允许进入后端位姿图或软校正；校验失败的只记录拒绝原因。
4. 默认关闭，分阶段落地，先只读观测再注入。

### 非目标
- 视觉不持久化/写入核心全局地图，不替换激光主定位。
- 不引入 ORB-SLAM3/VINS 等重依赖（后续若评估认为开源 VIO 更优，可单独方案替换 sidecar 前端）。
- 不改导航、debug_bridge、地图保存格式。

## 2. 坐标系与候选约定

- 视觉地图坐标系：`fisheye_map`，3DoF `(x, y, yaw)`，原点为 sidecar 首个关键帧，单位米/弧度。
- 平面位姿组合沿用 `planar_vo.compose_planar_pose` 约定：
  - `delta` 表示把当前 base 系坐标映射到参考 base 系的 `P_ref = R(theta) Q_cur + t`；
  - 对机器人原点 `Q=0`，`(tx, ty)` 即当前原点到参考系下的位置，`theta` 为相对 yaw。
- `FisheyeVisualCandidate.relative_pose`：
  - 语义为 `T_from_to`：`from` 是匹配到的历史关键帧，`to` 是当前关键帧；
  - `position.x = tx, position.y = ty, orientation = yaw(theta)`；
  - `from_time`/`to_time` 为两关键帧图像时间戳；
  - 协方差沿用现有相对观测布局：`c[0], c[7], c[14]` 为旋转方差，`c[21], c[28], c[35]` 为平移方差。
- 注意：候选相对位姿的语义与 M1 `/slam/fisheye_vo_odom` 相同，核心可直接复用 3DoF 相对比较代码。

## 3. Sidecar 内部结构（ROS 无关核心 + ROS1 包装）

### 3.1 关键帧特征地图（`fisheye_feature_map.py`，纯 Python 2.7 兼容）
- `Keyframe`：`kf_id`、`stamp`、`pose`、`points_xy`（每个特征在关键帧 base 系天花板平面上的 2D 点）、`keypoints_uv`、`descriptors`（opaque，由节点提供）、`quality`。
- 关键帧创建条件（节点参数，默认）：
  - 平移 >= 0.25m 或 yaw >= 6°；
  - 距上关键帧 >= 2.0s；
  - 跟踪质量下降/恢复时；
  - 保留上限 `max_keyframes`（默认 200，超过后淘汰最旧索引，内存有界）。
- 回环检索：
  - 跳过最近 `neighbor_skip=3` 个关键帧，只在历史关键帧中搜索；
  - 由节点注入 `matcher(kf_from, kf_to) -> matches`（OpenCV BFMatcher/Hamming），核心只做几何验证，便于无 ROS 单测；
  - `verify_loop_candidate` 用 `planar_vo.fit_rigid_2d_ransac` 求 `T_from_to`，要求内点数、内点空间分布 `spread_m`、`rms_m` 门限；
  - `select_unique_candidate` 做歧义检查：最优候选内点数相对次优必须至少 `1.5x`，否则丢弃；
  - 节点再做多帧确认：同一 `from_id` 连续 2 次检索命中才发布候选。
- 重定位检索：
  - 使用同一关键帧库和 `verify_loop_candidate`，搜索范围包含全部历史关键帧；
  - 跟踪丢失后触发，发布 `kind=RELOC`；正常跟踪时不频繁触发。

### 3.2 视觉局部 pose graph（`fisheye_pose_graph.py`）
- 节点：视觉关键帧 id -> 3DoF 位姿。
- 边：相邻关键帧 VO 边；**只有核心回传确认的回环边**才加入 pose graph。
- `PoseGraph` 提供 `add_node`、`add_odom_edge`、`add_loop_edge`、`optimize(anchor_id, iterations)`；优化仅影响 sidecar 内部视觉地图位姿，不影响核心。
- M2a 阶段 pose graph 可以只建 VO 边，预留 `add_loop_edge`，待核心校验链路完成后再启用回传优化。

### 3.3 ROS1 包装 `vo_fisheye_node.py`（在 M1 节点上扩展）
- 保留现有 MEI 反投影、特征跟踪、RANSAC、`/slam/fisheye_vo_odom` 发布逻辑。
- 新增：
  - 关键帧创建：在现有 GFTT 帧上另外用 ORB 提取关键帧特征（有效掩码 + 过曝掩码），反投影到天花板平面；质量不足不建关键帧。
  - 候选发布：`/slam/fisheye_candidate`（`rosiwit_slam_ros1/FisheyeVisualCandidate`）。
  - 状态发布：`/slam/fisheye_vslam_status`（`std_msgs/String` JSON，1Hz）：关键帧数、候选数、拒绝原因计数、最新 CPU/耗时。
  - 可选接收核心回传 `/slam/fisheye_loop_validated`（M2b 接入）后对 sidecar pose graph 加边并优化。

### 3.4 候选消息
`ros1_ws/src/rosiwit_slam_ros1/msg/FisheyeVisualCandidate.msg`：

```
uint8 KIND_LOOP=0
uint8 KIND_RELOC=1

Header header
uint8 kind
string from_id
string to_id
float64 from_time
float64 to_time
geometry_msgs/PoseWithCovariance relative_pose
float32 inliers
float32 score
float32 rms_m
```

## 4. 核心校验层（`VisualCandidateValidator`，ROS 无关）

文件：
- `src/rosiwit_slam/include/algorithms/visual/visual_candidate_validator.h`
- `src/rosiwit_slam/src/algorithms/visual/visual_candidate_validator.cpp`
- `test/test_visual_candidate_validator.cpp`

### 4.1 输入
- `VisualCandidate`：由 ROS1 接口把消息转为 ROS-free 结构（kind/from/to/time/relative_pose/cov/inliers/score/rms）。
- 核心位姿历史：环形缓冲 `(time, PoseStamped)`，由 ROS1 接口在现有里程/定位输出处采样写入；供轨迹一致性和历史时刻位姿查询。
- 激光校验回调：`LaserVerifier(candidate, candidate_pose_world) -> {ok, fitness, trans_err, yaw_err}`；由 `LocalizationPipeline`/现有 `IScanMatcher` + 地图实现（只读评估，不改变主匹配状态）。

### 4.2 校验流程
1. **质量门**：`inliers >= min_inliers`、`score >= min_score`、`rms_m <= max_rms_m`、候选时间不超龄。
2. **历史位姿**：按 `from_time`/`to_time` 在核心位姿历史中找最近样本（默认容差 0.15s）；缺失则拒绝。
3. **轨迹一致性**：
   - 用核心历史位姿计算预测相对 `T_from_core_to`（`pose_from^-1 * pose_to`）；
   - 比较候选 `T_from_to` 与预测的平移/ yaw 残差，超过阈值拒绝；
   - 该步骤只用相对量，避免视觉地图自身原点漂移影响。
4. **候选世界位姿**：`candidate_pose_world = pose_world_from * T_from_to`。
5. **激光复核**：
   - 要求 `kind=LOOP` 和 `RELOC` 都通过激光匹配（可通过配置允许 `trajectory_only` 做离线对照，默认必须激光）；
   - 用当前扫描在 `candidate_pose_world` 附近对地图做 ICP/NDT/现有 `IScanMatcher` 匹配，要求 `fitness >= min_laser_fitness`，必要时做小范围修正但不得大改位姿；
   - 失败则拒绝并记录 `LASER_FITNESS_LOW`/`LASER_NOT_AVAILABLE` 等原因。
6. **输出**：`ValidationResult{accepted, reason, corrected_pose, trans_residual_m, yaw_residual_deg, laser_fitness}`。
   - 仅当 `accepted` 且 `observation_only=false` 时，后续阶段才注入：
     - `LOOP`：映射核心时间戳到核心关键帧 id，作为视觉回环约束提交后端（复用 `VisualConstraintSource::makeLoopConstraint`/`addConstraints` 思路）；
     - `RELOC`：作为带协方差的候选校正，经现有定位门控/重定位路径（如 `onAbsolute`/adopt 逻辑）生效，不直接覆盖激光位姿；
     - 任何情况都不直接写图。

### 4.3 独立开关与配置
`ros1_ws/src/rosiwit_slam_ros1/config/default.yaml`：
```yaml
global:
  input:
    use_fisheye_vo: false
    fisheye_vo_topic: /slam/fisheye_vo_odom
    use_fisheye_vslam: false            # 顶视鱼眼 VSLAM 候选消费开关
    fisheye_candidate_topic: /slam/fisheye_candidate

vision:
  fisheye_vslam:
    enabled: false                      # 校验器总开关；默认只观察不注入
    observation_only: true
    max_trans_residual_m: 0.20
    max_yaw_residual_deg: 5.0
    min_inliers: 20
    min_score: 0.55
    max_rms_m: 0.05
    candidate_timeout_s: 0.5
    min_laser_fitness: 0.55
```
- `use_fisheye_vo` 与 `use_fisheye_vslam` 完全独立；任一打开都不影响另一条。
- 默认全部 false；先部署节点只观察候选，再开校验日志，最后才考虑注入。

## 5. 质量门控与降级

- 前端画面：黑边/无效圆区掩码 + 过曝掩码（现有参数），有效特征不足不建图不出候选。
- 几何：内点数、内点空间分布、RMS、最优/次优歧义、关键帧质量分共同决定 `score` 和协方差。
- 时间：图像间 `dt` 超限、跟踪丢失、大跳变后重新锚定；重定位需连续帧一致。
- 运动学：沿用 M1 最大速度/最大角速度门限；侧滑/打滑时视觉可能不一致，仍由核心 chi2/激光校验拒绝。
- 相机遮挡、过曝、标定外参错误、天花板高度错误、纯平面无纹理时自动降权/停止输出，激光主定位不受影响。

## 6. 现场前置条件与评估指标

前置条件（未完成前不启用）：
1. 实测 `base_footprint <- camera_optical` 外参与 `ceiling_z`。
2. 录制真实行驶 bag：`/camera_fisheye/image_raw`、`camera_info`、激光点云、IMU、`/odom`、TF、核心位姿/扫描；
3. 确认相机-激光时间同步和外参误差在容忍范围内。

评估指标：
- 特征存活率、关键帧质量分、候选召回率/误匹配率、歧义拒绝率；
- 候选与核心轨迹一致性残差分布；
- 激光复核后通过率、误通过率；
- sidecar CPU/内存（RK3588 10Hz 目标不抢主跟踪线程）；
- 开启注入后的轨迹闭环误差、回环误修正次数、退化场景退回率。

## 7. 分阶段落地

- **M2a（先做，只读观测）**：sidecar 关键帧特征地图、ORB 匹配、几何验证、歧义过滤、候选消息发布、状态 JSON、单元测试；节点在台上/设备只发布不消费；录制 bag 离线评估候选质量。
- **M2b**：核心 `VisualCandidateValidator`（轨迹一致性 + 激光回调）及 ROS1 接口订阅、位姿历史、观察模式日志；不注入，仅统计通过率。
- **M2c**：通过现场门限后接入注入：`LOOP` 映射核心关键帧提交后端约束，`RELOC` 走现有定位门控；核心回传确认给 sidecar 更新 pose graph；保留全部降级路径。
- **备选评估**：若现场顶视场景在 VINS/ORB-SLAM3 上表现显著更好，可按同样接口替换 sidecar 前端，但候选仍需经过核心激光校验，语义不变。

## 8. 风险

- 天花板重复纹理/灯过曝导致相似关键帧歧义；靠多帧确认、歧义检查、激光复核降低风险。
- 视觉地图漂移使回环相对位姿误差变大；轨迹一致性与激光复核只看相对/局部，不信任视觉绝对地图。
- RK3588 CPU 资源紧张；关键帧 ORB 与检索限频（如每 5 帧/1Hz），候选搜索只用历史关键帧子集。
- Python 性能上限：若现场耗时超标，将 `fisheye_feature_map.py` / 匹配热路径迁 C++，保持接口与测试不变。
