# 标定工具链 (无外部真值, 三源互验)

标定 odom / IMU / 雷达几何的相对尺度与时间偏移。**不需要卷尺、不需要"正好 10 m / 一圈"**：
以纯几何雷达里程为参考，轮速与 IMU 都对它拟合；已标定的 odom 反过来补 GICP 失效段。

## 采集 (一次约 10 分钟)

| 段 | 动作 | 用途 |
|---|---|---|
| A | 静止 60 s | 陀螺零偏、重力模长 |
| B | 大厅 8 字 5~8 圈，0.4 / 0.6 / 0.8 / 1.0 m/s 各一组 | 尺度 + 时间偏移激励 |
| C | 每圈之间原地各转 2~3 s | yaw 尺度、杆臂 |

场地 ≥10×6 m、有墙/桩等特征即可（不需要画线）。记录 `/imu /odom`，参考轨迹用
**纯 GICP 定位**（`motion_prior` 不参与、不加 IMU 先验）跑同一段 bag 导出。

> 参考轨迹必须是纯几何雷达里程：用 LIO 会让 gyro 尺度自证。

## 使用

```bash
# 1) 从 bag 导出 (需要 ROS 环境; IMU 俯装时用 --up 指定机体系 up)
python3 tools/calib/extract_bag.py calib.bag --out /tmp/calib \
    --ref /lio_odom --odom /odom --imu /imu --up 0,0,1

# 2) 求解
python3 tools/calib/solve_calib.py --ref /tmp/calib/ref.csv --odom /tmp/calib/odom.csv \
    --imu /tmp/calib/imu.csv --out /tmp/calib/calib_report.yaml
```

产物：

- `calib_report.yaml`：参数 + 残差 + 警告；
- `segments.csv`：每段 ref/odom 的距离与 yaw（即"雷达里程输出前进距离/角度供 odom 标定"）。

## 参数含义

| 参数 | 含义 |
|---|---|
| `wheel_scale` | 乘到 odom 距离上，使其与雷达几何一致（1.0 = 不改） |
| `yaw_scale` | 乘到 odom yaw 增量上（吸收轮距误差） |
| `gyro_scale` | 乘到 IMU 角速度上，使其与雷达 yaw 一致 |
| `gyro_bias` | rad/s，先减再乘 scale |
| `tau_odom` / `tau_imu` | 时间偏移（s），互相关估计 |

结果只写设备端 `~/slam_deploy/site_<sn>.sh`，仓库 `default.yaml` 保持出厂值。

## 验收

- 距离三源差 < 0.5%，yaw 三源差 < 0.5°，时间偏移三法差 < 10 ms；
- 达不到时看 `segments.csv`：剔除 `valid=0` 的段（静止/过快/odom 不动）或重采。

## 边界

- 所有源最终都以雷达几何为尺度基准（地图同源，属共模），因此是"雷达自洽"级标定；
- 轮子打滑、地面湿滑无法标定掉，只能靠在线估计；
- 陀螺 x/y 尺度在地面机器人上激励不足，保持 1.0。
