# 清洁导航的水扒覆盖约束与自动沥水

## 交付范围

导航负责规划、轨迹约束、沥水行驶和任务结果。业务负责开关刷盘、出水、落扒、吸水，并根据实际执行情况回传许可。导航不读取清洁硬件信号。通用控制器不依赖水扒模型。

| 场景 | 插件开启后的行为 |
| --- | --- |
| 区域自动覆盖 | 对扫线和覆盖内的贴边段计算可刷区间。转场保持收水。收尾时按实际未回收区域规划并执行沥水，必要时停车等待 |
| clean 模式的 FOLLOW_PATH | 默认检查各段和控制输出。按下发路线提前关刷，业务需要预留末段。导航不会擅自越过指定终点 |
| 点到点、回桩、独立手动贴边 | 不启动本插件 |

默认配置保持关闭。设备仍缺少铰接参数，业务端也需要接入确认协议。若已选择插件但加载失败或几何无效，受约束的清洁任务会拒绝启动。

## 配置与标定

参见 `ros1_ws/src/rosiwit_navigation_ros1/config/default.yaml`。以下是节点私有参数，长度单位为米，角度为弧度。启用前必须替换铰接标定值。

```yaml
cleaning_kinematic_plugin: "cleaning/WaterPickup"
cleaning_constrain_follow_path: true
cleaning_runout_speed: 0.12
cleaning_runout_timeout: 20.0
water_pickup:
  mount: hinged
  base_link_x: 0.0
  base_link_y: 0.0
  brush_width: 0.50
  brush_x: 0.30
  brush_y: 0.0
  bar_width: 0.81
  bar_x: -0.30
  bar_y: 0.0
  margin: 0.01
  arm: 0.0          # 待实测，0 会拒绝铰接任务
  swing_limit: 0.0  # 待实测，0 会拒绝铰接任务
  measured_joint: false
```

- 车头为 x 正向，左侧为 y 正向。工具偏移相对 base_link。导航位姿应对应驱动轴中心。base_link_x/y 为 base_link 原点在驱动轴坐标系中的平移，两个坐标系必须同向。若位姿本身已经在 base_link 且与驱动轴重合，保持零偏移。不要重复换算。
- 用实际有效刷洗宽度和连续收水宽度。水扒中心后移约 300 mm 尚需复核。margin 从水扒两端各扣除 10 mm。碰撞检查还计入工具外伸和摆动范围，若支架或外壳更宽，应扩大车体碰撞轮廓。
- 固定水扒选 `fixed`。被动铰接选 `hinged`，假设铰点位于回正时水扒中心正前方。arm 是两者间距，当前支持至少 0.05 m。swing_limit 是对称单侧机械极限，范围为 (0, 0.8]。存在偏置、回中弹簧、侧滑或机械滞后时，应对比实测摆角与模型。
- 默认按铰点运动和水扒无侧滑假设估计摆角，任务初始假定回正。设置 measured_joint 为 true 时使用业务回传的实际摆角，前向预测仍使用被动铰接模型。模型没有测量地面残水的能力。
- 插件启用时覆盖统计采用同一套几何，收紧已有覆盖转弯曲率上限，强制要求业务反馈。关闭插件时沿用原有独立配置。

## 业务接口与时序

导航发布相对话题 `nav/kinematic_request`，消息为 `rosiwit_navigation_ros1/KinematicRequest`，保留最后一条。业务需校验时间，不能在重连后直接执行过期的 WORK。

| phase | primary_requested | secondary_requested | 业务动作 |
| --- | --- | --- | --- |
| PREPARE | false | true | 关闭刷洗与出水，准备收水 |
| TRANSIT | false | true | 保持收水，允许干转场 |
| WORK | true | true | 允许刷洗，业务按工艺决定出水，持续收水 |
| DRAIN | false | true | 确认停刷和停水，继续收水，等待导航走完沥水段 |
| IDLE | false | false | 任务结束或中止。结合任务结果和 pending 决定后处理 |

pending 表示待回收的离散刷盘记录数，不能直接换算成面积。runout_distance 是直行预留距离参考值，实际路径随剩余记录和障碍物变化。reason 是模型诊断，执行模式以 phase 为准。

业务持续发送 `nav/coverage_permit`，类型为 `rosiwit_navigation_ros1/CoveragePermit`。valid 表示反馈有效，primary_pass 表示正在刷洗，wet_pass 表示正在出水，recovery_pass 表示实际具备收水条件。不能简单回显请求。即使已经发出停水指令，在仍有出水时也应保持 wet_pass。导航等待在模式切换之后采集的确认，停刷、停水且保持收水后才允许沥水行驶。

两类反馈的 header.frame_id 应等于导航 robot_frame，通常为 base_footprint。时间戳按 ROS 时钟递增，不能超前或过期。建议 20 Hz 持续反馈，默认 clean_feedback_timeout 为 0.5 s。实测摆角通过 `nav/coverage_offset` 的 geometry_msgs/PointStamped.point.z 传递，车体朝向逆时针转到水扒前向为正。业务应对导航请求失联设置独立的停刷停水保护。

## 计算与失败处理

1. 规划时按约 2 cm 的工具运动步长细分路径。刷盘按圆盘处理，半径增加采样余量。沿后续路径将圆心投影到水扒坐标系，纵向距离为 u，横向距离为 y。相交时检查 `|y| + sqrt(r² - u²)` 及误差余量是否落在有效半宽内。只有后续水扒能通过整个圆盘才允许开刷。不能用未来的倒车、原地转向或停车容差内的路径证明已覆盖。
2. 控制时根据实际定位轨迹和业务确认维护未回收记录，重规划保留历史。沿运动方向预检查约 0.10 m，提前请求停刷。用左右弧线求曲率上限，速度整形后尝试减小转向并做足迹检查。轮速限制和安全控制后再检查最终输出。有积水待收时禁止倒车、原地旋转和无法收水的曲率，零速始终允许。
3. 覆盖进入收尾时先停稳等待业务确认。按直线及不同左右曲率尝试最多 11 条短路径，检查实时地图、工具轮廓、区域和扫掠碰撞，逐周期重算。直行基准约为 0.30 + 0.25 + 0.30 = 0.85 m，另有离散和标定余量。已走完有效沥水段且没有待回收记录时无需再走固定距离。
4. 业务不确认、没有可用沥水路线或超时会停车，不能报告成功。检测到漏扫、反馈过期、轨迹不连续或摆角越界时中止。取消任务不会自行续走。失败后根据 IDLE 中的 pending、任务结果和现场情况处理残水。记录只在本次任务内有效。
5. 沥水完成后仍检查原有覆盖率、收水统计和质量要求。短扫线、急转、墙边空间不足可能导致关刷区间变长、覆盖不全或规划失败。当前候选为短直线和圆弧，不搜索跨区域多段回收路线。

## 验证

在仓库根目录运行纯算法测试。需要 CMake、编译器和 GTest。

```bash
cmake -S src/rosiwit_navigation -B /tmp/nav-pickup
cmake --build /tmp/nav-pickup --target test_water_pickup
/tmp/nav-pickup/test_water_pickup
```

构建 ROS1 包并加载 ROS 和工作空间环境后，逐个运行隔离仿真。脚本使用私有 roscore、模拟地图、里程计和业务回执。

```bash
port=12861
for mode in hinged fixed follow stale blocked obstacle invalid
do
  NAV_TEST_CLOCK=1 NAV_TEST_PICKUP="$mode" bash ros1_ws/src/rosiwit_navigation_ros1/scripts/smoke_movebase.sh "$port" || exit 1
  port=$((port+1))
done
```

仿真铰臂 0.25 m、摆角 0.52 rad 只用于测试。测试将 10 m² 区域的收尾阈值设为 4.5% 以触发带未收水记录的提前结束。正常场景要求完成自动沥水、记录清零、两个速度输出均停止。follow 检查 App 固定路线在指定终点前停刷和回收，不额外越过终点。异常场景分别检查反馈失联、未停刷、前方被挡及铰接未标定。该测试不验证默认 99.5% 的整区覆盖率。

现场验收应先空载验证业务时序和急停，再在受控区域低速试水。记录实际刷洗边界、左右转和掉头水痕、吸水滞后、停刷后余水、不同地面打滑、避障重规划、取消以及整区覆盖率。按最差误差调整 margin，并对照实测摆角核验模型。在完成这些验证前不能据仿真结果判定现场无漏水。
