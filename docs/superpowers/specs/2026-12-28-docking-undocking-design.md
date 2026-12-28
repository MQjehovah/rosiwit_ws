# 对桩 / 退桩移植设计（旧 robot_movebase navi_cmd=10/11）

## 目的

把旧 `robot_movebase` 的对桩/退桩功能补进 `rosiwit_navigation_ros1`：
- `navi_cmd=10` 对桩：用激光强度识别充电桩反光板，开到桩前 1 m 中点，对正桩
  法向后低速直线前怼，底盘 `ChassisInfo.dock` 置位成功。
- `navi_cmd=11` 退桩：`tracking_path[path_index]` 为目标趴窝点；校验在车后、
  距离 <= `dock_set_dist`、朝向差 <= `dock_undock_max_yaw_diff` 后直线后退到目标附近，
  非法目标回 `RESULT_DOCKING_POSE_ERROR(-7)`。

## 模块

- `core::ChargerDetector`（`nav_core/charger_detector.*`）：移植旧
  `costmap::getChargerPose`：前向 `charge_angle_threshold`、强度
  `charge_intensity_threshold`、距离 `charge_distance_threshold` 内找连续等距
  反光板段（索引跨度 >15、相邻弦长 <0.01 m），取最近段中点+法向；离桩 <0.35 m
  视为不可信。
- `core::DockingController`（`nav_core/docking_controller.*`）：状态机
  `WAIT_PERCEPTION -> APPROACH -> ALIGN -> PUSH -> SUCCESS/FAILED`；桩位姿跳变
  > `dock_jump_threshold` 回等待；感知丢失但距桩 <1 m 继续前怼；总超时
  `dock_timeout`(60 s) 返回 `-6`；PUSH 输出 `bypass_safety=true`（旧实现最后
  前怼跳过前向停障）。
- ROS1 节点：`scanCallback` 用原始索引/强度构造 map 系采样送 `ChargerDetector`；
  订阅 `/driver/chassis/info`（`chassis_info_topic`）取 `dock`；`movebase_goal`
  10/11 分发；对桩走独立 `docking_active_` 控制分支（期间不触发倒车恢复），
  退桩复用 `ActionTask::BACK_OFF`；其余 odom/scan 超时、速度整形照常生效。

## 参数（default.yaml）

`charge_intensity_threshold: 450`、`charge_distance_threshold: 1.8`、
`charge_angle_threshold: 0.85`、`chassis_info_topic: /driver/chassis/info`、
`dock_approach_distance: 1.0`、`dock_approach_speed: 0.15`、`dock_forward_speed: 0.05`、
`dock_turn_speed: 0.30`、`dock_jump_threshold: 0.20`、`dock_timeout: 60.0`、
`dock_charger_timeout: 0.8`、`dock_set_dist: 2.3`、`dock_check_reach_dist: 0.3`、
`dock_undock_max_yaw_diff: 0.64`。

## 测试

`test_charger_detector`（7）、`test_docking_controller`（13）、
`test_movebase_protocol`（新增 10/11 解码，共 21）在核心独立构建与 ROS1 catkin 下
通过；节点 `rosiwit_navigation_ros1_node` 编译通过。未在设备实车跑。
