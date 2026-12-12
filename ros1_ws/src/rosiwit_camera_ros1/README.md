# rosiwit_camera_ros1

USB 200° 鱼眼（DECXIN-3081V1-USB3.0，AR0234 全局快门）ROS1 采集薄节点。

- 算法模型在 `src/rosiwit_camera`（ROS 无关的 MEI 相机模型，独立单测）
- 本包只做：V4L2/OpenCV 采集 → `sensor_msgs/Image` + JPEG + `CameraInfo`
- 标定：刚性板 MEI，冻结在 `config/camera_calib_mei.yaml`（RMS 0.8846 px）

## 构建

```bash
cd ros1_ws
source /opt/ros/melodic/setup.bash
catkin_make -DCATKIN_WHITELIST_PACKAGES=rosiwit_camera_ros1
source devel/setup.bash
```

## 运行

```bash
# 真实相机
roslaunch rosiwit_camera_ros1 usb_fisheye_camera.launch \
  device:=/dev/video0 width:=1280 height:=720 fps:=30

# 无相机：合成测试图
roslaunch rosiwit_camera_ros1 usb_fisheye_camera.launch synthetic:=true
```

节点在 `camera_fisheye` 命名空间下：

| 话题 | 类型 | 说明 |
|---|---|---|
| `/camera_fisheye/image_raw` | `sensor_msgs/Image` | `bgr8` 原始鱼眼图 |
| `/camera_fisheye/image_compressed` | `sensor_msgs/CompressedImage` | JPEG（`format="jpeg"`） |
| `/camera_fisheye/camera_info` | `sensor_msgs/CameraInfo` | `distortion_model="omnidir_mei"`，`D=[xi,k1,k2,p1,p2]` |
| `/camera_fisheye/status` | `std_msgs/String` | 1 Hz JSON：fps/frames/read_failures |

常用参数（private，launch 已暴露）：

```
~device /dev/video0        # 或索引 "0"
~backend v4l2|dshow|any
~width 1280 ~height 720 ~fps 30 ~fourcc MJPG
~calib_file <pkg>/config/camera_calib_mei.yaml
~frame_id camera_fisheye_link
~publish_compressed true ~jpeg_quality 80
~synthetic false ~synthetic_fps 10.0
```

> **注意**：MEI 不是标准 `CameraInfo` 模型。`D` 为 5 元扩展
> `[xi,k1,k2,p1,p2]`；下游必须读 YAML 并用 `rosiwit_camera::MeiCameraModel`
> （或等价 `cv2.omnidir` 实现）做 project/unproject，不能直接用
> `image_geometry::PinholeCameraModel`。

## 采集检查

```bash
# 确认 UVC 实际支持的格式/帧率
v4l2-ctl --list-formats-ext -d /dev/video0

# 看帧率
rostopic hz /camera_fisheye/image_raw
rostopic hz /camera_fisheye/image_compressed
```

优先 MJPG；1920×1200 YUYV 只有约 5 fps。默认 1280×720@30 MJPG。

## 录包

```bash
# 默认录 compressed + camera_info + 3D lidar/IMU/TF/odom，120 秒
rosrun rosiwit_camera_ros1 record_fisheye.sh /data/fisheye_bags 120

# 需要 raw 时加 --raw（体积很大）
rosrun rosiwit_camera_ros1 record_fisheye.sh /data/fisheye_bags 60 --raw
```

## 测试

```bash
# ROS 无关模型单测
cd ../src/rosiwit_camera
cmake -S . -B build && cmake --build build -j4
(cd build && ctest --output-on-failure)

# 合成模式 rostest（不需要相机）
cd ../../ros1_ws
rostest rosiwit_camera_ros1 camera_node_synthetic.test
```

## 实测状态（2026-12-12）

- **合成模式**：`rostest rosiwit_camera_ros1 camera_node_synthetic.test` 通过
  （1 test, 0 failures）；`roslaunch ... synthetic:=true` 时 raw/compressed
  约 10 Hz，`camera_info` 为 `omnidir_mei`、`D` 5 元。
- **真实设备**：开发机 **BLOCKED** —— 相机接在 Windows，WSL 没有
  `/dev/video*`；待接 AO3/Linux 后执行：

  ```bash
  v4l2-ctl --list-formats-ext -d /dev/video0
  roslaunch rosiwit_camera_ros1 usb_fisheye_camera.launch \
    device:=/dev/video0 width:=1280 height:=720 fps:=30
  rostopic hz /camera_fisheye/image_raw /camera_fisheye/image_compressed
  ```

  连续 30 s，帧率 >20、无崩溃、raw/compressed/info 时间戳一致即可。

## 标定来源

`config/camera_calib_mei.yaml` 来自 200° 鱼眼刚性板标定：

- 模型：OpenCV MEI / unified camera
- K/xi/D 见文件；RMS 0.8846 px，28/40 视角
- 边缘最差约 4.6 px；如需更高精度，重新用刚性板采集并重跑标定

外参（相机 → `base_link`/lidar/IMU）尚未标定，等安装位置确定后单独做。
