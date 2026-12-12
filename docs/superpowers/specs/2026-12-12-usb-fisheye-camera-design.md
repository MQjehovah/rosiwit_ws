# USB 200° 鱼眼相机接入设计（感知基础层）

- 日期：2026-12-12
- 状态：已批准方向（采集 + 标定 + ROS1 接口）；AO3 外参/部署后续单独排期
- 前置 spike：`C:\Users\mqjeh\AppData\Local\Temp\opencode\camera-spike\SPIKE_RESULT.md`
- 标定结果：`calib_rigid/camera_calib_mei.yaml`（MEI，RMS 0.8846 px，28/40 视角）

## 1. 目标

把 `DECXIN-3081V1-USB3.0`（AR0234 全局快门，200° 鱼眼，USB3 UVC）做成感知层的一等传感器：

1. **ROS 无关的 MEI 相机模型**：读标定 YAML，提供 `project` / `unproject`；
2. **ROS1 采集节点**：稳定出图（raw + compressed JPEG）和 `camera_info`，可配置设备/分辨率/帧率；
3. **可复现的采集/录包**：launch、录制脚本、合成模式，便于无相机环境下测试；
4. **冻结标定**：使用刚性板 MEI 标定（K/xi/D），随包保存。

## 2. 非目标

- 不做垃圾识别、清洁效果检测、语义地图、VSLAM、避障策略；
- 不做相机到 `base_link`/lidar/IMU 的外参标定（后续 Task，需要安装位置确定）；
- 不在本阶段切换 AO3 出厂配置或部署/重启设备；
- 不替换现有 5 路深度相机或 `/camera_01` 接口。

## 3. 约束

- ROS1 Melodic / Ubuntu 18.04 / GCC 7.5 / C++17；
- 相机走 USB3 UVC；**必须优先 MJPG**（1920×1200 YUYV 只有 5 fps）；
- 不依赖 OpenCV contrib（设备上的 OpenCV 可能没有 `omnidir`）；MEI 数学自己实现，只依赖 `opencv_core` 的 YAML/投影基础函数；
- 不引入 `usb_cam` 运行时依赖；节点用 `cv::VideoCapture`（V4L2，开发机可 DSHOW）；
- 默认分辨率 1280×720@30 MJPG（实测约 45 fps，留余量）；1920×1200 可选；
- 核心不依赖 ROS，ROS1 包只做薄接口。

## 4. 标定与模型

### 4.1 标定文件

`camera_calib_mei.yaml`（OpenCV FileStorage 格式）：

```yaml
image_width: 1280
image_height: 720
distortion_model: omnidir_mei
camera_matrix: 3x3
xi: 0.95003
distortion_coefficients: 1x4   # k1,k2,p1,p2
rms: 0.88459
used_views: 28
```

冻结值（刚性板）：

```
K  = [[395.2574, 0, 637.8274],
      [0, 394.6934, 381.5206],
      [0, 0, 1]]
xi = 0.95003
D  = [-0.33828, 0.07328, 0.00235, -0.00434]
```

### 4.2 MEI 投影模型

相机系点 `p=(x,y,z)`，`r=||p||`：

```
denom = z + xi*r
if denom <= eps: 不可投影
mx = x/denom, my = y/denom
像素 = cv::projectPoints((mx,my,1), rvec=0, tvec=0, K, D)
```

反投影：

```
(mx,my) = cv::undistortPoints(pixel, K, D)   # 归一化、去畸变
q = mx^2+my^2
if |xi| < eps: z = 1
else: z = (1 - xi*sqrt(1 + q*(1-xi^2))) / (1-xi^2)
ray = normalize(mx, my, z)
```

该模型可覆盖 >180°（只要 `denom>0`），与 spike 的 MEI 标定一致。

## 5. 架构

```
src/rosiwit_camera/                 # ROS 无关核心
  include/rosiwit_camera/mei_camera_model.h
  src/mei_camera_model.cpp
  test/test_mei_camera_model.cpp
  test/data/camera_calib_mei.yaml
  CMakeLists.txt

ros1_ws/src/rosiwit_camera_ros1/    # ROS1 薄节点
  src/usb_fisheye_camera_node.cpp
  src/camera_config.cpp
  include/rosiwit_camera_ros1/camera_config.h
  config/camera_calib_mei.yaml
  launch/usb_fisheye_camera.launch
  scripts/record_fisheye.sh
  test/test_camera_node_synthetic.py
  test/camera_node_synthetic.test
  CMakeLists.txt / package.xml
```

ROS1 包通过 `add_subdirectory` 复用 `src/rosiwit_camera`，与 `rosiwit_perception_ros1` 的集成方式一致。

## 6. ROS1 接口

节点名：`usb_fisheye_camera`；命名空间默认 `camera_fisheye`。

| 话题 | 类型 | 说明 |
|---|---|---|
| `image_raw` | `sensor_msgs/Image` | `bgr8`，原始鱼眼图（相对 `camera_fisheye` 命名空间） |
| `image_compressed` | `sensor_msgs/CompressedImage` | JPEG，默认质量 80 |
| `camera_info` | `sensor_msgs/CameraInfo` | `distortion_model="omnidir_mei"`，`D=[xi,k1,k2,p1,p2]` |
| `status` | `std_msgs/String` | JSON：fps、帧数、丢帧、分辨率（可选） |

参数：

```
~device        /dev/video0
~backend       v4l2 | dshow | any   (default v4l2)
~width         1280
~height        720
~fps           30
~fourcc        MJPG
~calib_file    <pkg>/config/camera_calib_mei.yaml
~frame_id      camera_fisheye_link
~publish_compressed true
~jpeg_quality  80
~synthetic     false
~synthetic_fps 10
```

`CameraInfo.D` 采用 5 元扩展（`xi` 在首位），下游必须读 YAML/模型，不要直接用 `image_geometry::PinholeCameraModel`。

## 7. 采集与录包

launch：

```bash
roslaunch rosiwit_camera_ros1 usb_fisheye_camera.launch \
  device:=/dev/video0 width:=1280 height:=720 fps:=30
```

录包脚本默认录压缩图 + camera_info + lidar/IMU/TF/odom（不录 raw，避免爆盘）：

```bash
rosrun rosiwit_camera_ros1 record_fisheye.sh /data/fisheye_bags 120
```

## 8. 测试与验收

1. **核心单测**（standalone）：
   - 加载真实/合成 MEI YAML；
   - 中心、边缘（>90°）、无效点；
   - `unproject(project(ray))` 方向误差 < 1e-6；
   - `project` 拒绝 `denom<=0`。
2. **ROS1 合成模式**：
   - `synthetic:=true` 不打开相机，发布移动测试图；
   - `rostest` 订阅 raw/compressed/camera_info 各 ≥5 帧；
   - 检查 `camera_info.distortion_model=="omnidir_mei"`、`D.size()==5`、`K` 有限。
3. **真实相机 smoke**：
   - WSL/开发机或 AO3 上打开 `/dev/video0`，1280×720 MJPG，连续 30 s；
   - 无崩溃、帧率>20、raw/compressed/info 时间戳一致；
   - 无硬件时记录 BLOCKED，合成模式验收仍然通过。
4. **构建**：ROS1 Melodic `/opt/ros/melodic`，`catkin_make --pkg rosiwit_camera_ros1`；核心 `cmake/ctest` 通过。

## 9. 风险

- Linux V4L2 对 MJPG 的支持/带宽：节点先设分辨率后设 FOURCC；失败时明确报错并提示用 `v4l2-ctl`；
- OpenCV 版本差异：只用 `opencv_core` 的 `FileStorage`、`projectPoints`、`undistortPoints`，不依赖 contrib；
- 时间戳：UVC 无曝光时间戳，使用 `ros::Time::now()`；与 lidar/IMU 的硬同步后续用触发/硬件时间戳；
- 200° 边缘精度：当前 4.6 px 最差；外参/感知使用前需在 AO3 上复验；
- MEI 不是标准 `CameraInfo` 模型，下游必须用本模型类。

## 10. 后续（不在本设计内）

- AO3 安装位置确定 → 相机到 `base_link`/lidar/IMU 外参；
- 感知节点接 raw 图像 + MEI 模型（避障/识别）；
- 硬同步/触发、时间戳对齐；
- 部署/重启 AO3 需用户确认。
