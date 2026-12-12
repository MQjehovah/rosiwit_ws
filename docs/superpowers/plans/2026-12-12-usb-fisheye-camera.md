# USB 200° 鱼眼相机接入实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 把 DECXIN-3081V1 USB 200° 鱼眼接入 `rosiwit` 感知层：ROS 无关 MEI 相机模型 + ROS1 采集节点（raw/compressed/camera_info）+ 冻结标定 + 录包/测试。

**Architecture:** `src/rosiwit_camera` 是 ROS 无关核心（MEI 模型、YAML 加载、单测）；`ros1_ws/src/rosiwit_camera_ros1` 是薄 ROS1 节点（V4L2/OpenCV 采集、发布、合成模式、rostest）。标定使用刚性板 MEI 结果（RMS 0.8846 px）。

**Tech Stack:** C++17、Eigen、OpenCV（core/calib3d）、ROS1 Melodic、catkin、gtest、rostest、Python（测试）。

**Spec:** `docs/superpowers/specs/2026-12-12-usb-fisheye-camera-design.md`

## Global Constraints

- GCC 7.5 / ROS1 Melodic / Ubuntu 18.04；C++17；不使用 OpenCV contrib。
- 相机必须优先 MJPG；默认 1280×720@30；先设分辨率/FPS，再设 `FOURCC`。
- 核心 `src/rosiwit_camera` 不依赖 ROS。
- 标定冻结值：`K=[[395.2574,0,637.8274],[0,394.6934,381.5206],[0,0,1]]`，`xi=0.95003`，`D=[-0.33828,0.07328,0.00235,-0.00434]`，图像 1280×720，RMS 0.8846。
- `CameraInfo.D` 使用 5 元扩展 `[xi,k1,k2,p1,p2]`，`distortion_model="omnidir_mei"`；下游必须读 YAML/模型。
- 不切换 AO3 出厂配置；不部署/重启设备；不做外参/避障/识别/VSLAM。

## Review Focus

- `project` 在 `z + xi*r <= 0` 时必须返回 false，不能除零/产生 NaN。
- `unproject` 对中心、>90°、接近 `xi→1` 的像素不能发散；`xi=0` 要走针孔分支。
- `CameraInfo` 的 `D`/`distortion_model` 必须和模型一致，不能让下游误用 `PinholeCameraModel`。
- 节点在相机打开失败/读帧失败时必须重试并报清晰错误，不能忙等或崩溃。
- 合成模式必须不依赖硬件，rostest 能在无相机环境通过。

---

### Task 1: ROS 无关 MEI 相机模型 + 单测

**Files:**
- Create: `src/rosiwit_camera/CMakeLists.txt`
- Create: `src/rosiwit_camera/include/rosiwit_camera/mei_camera_model.h`
- Create: `src/rosiwit_camera/src/mei_camera_model.cpp`
- Create: `src/rosiwit_camera/test/test_mei_camera_model.cpp`
- Create: `src/rosiwit_camera/test/data/camera_calib_mei.yaml`
- Create: `src/rosiwit_camera/README.md`

**Interfaces:**
- Produces:
  - `struct rosiwit_camera::MeiCameraModel { int width; int height; Eigen::Matrix3d K; double xi; Eigen::Vector4d dist; bool loadFromYaml(const std::string& path, std::string* error = nullptr); bool project(const Eigen::Vector3d& p_cam, Eigen::Vector2d* uv) const; bool unproject(const Eigen::Vector2d& uv, Eigen::Vector3d* ray) const; bool valid() const; };`
- `project`: `denom = z + xi*||p||`；`denom <= 1e-9` 返回 false；`mx=x/denom,my=y/denom`；用 `cv::projectPoints`（rvec/tvec=0，K，D）得到像素。
- `unproject`: `cv::undistortPoints` 得 `(mx,my)`；`q=mx^2+my^2`；`xi≈0` 时 `z=1`，否则 `z=(1-xi*sqrt(1+q*(1-xi^2)))/(1-xi^2)`；返回归一化 `(mx,my,z)`。

- [ ] **Step 1: 写失败测试**

测试文件包含：
```cpp
TEST(MeiCameraModel, LoadsFrozenCalibration) {
  rosiwit_camera::MeiCameraModel m;
  std::string err;
  ASSERT_TRUE(m.loadFromYaml(kCalibPath, &err)) << err;
  EXPECT_EQ(m.width, 1280);
  EXPECT_EQ(m.height, 720);
  EXPECT_NEAR(m.K(0,0), 395.2574, 1e-3);
  EXPECT_NEAR(m.xi, 0.95003, 1e-5);
  EXPECT_NEAR(m.dist[0], -0.33828, 1e-4);
}
TEST(MeiCameraModel, ProjectCenterRay) {
  // p=(0,0,1) -> pixel (K(0,2), K(1,2))
}
TEST(MeiCameraModel, RoundTripDirections) {
  for (double deg : {0, 30, 60, 89, 100, 120}) {
    Eigen::Vector3d p(std::sin(deg*M_PI/180), 0, std::cos(deg*M_PI/180));
    Eigen::Vector2d uv; if (!m.project(p, &uv)) continue;
    Eigen::Vector3d ray; ASSERT_TRUE(m.unproject(uv, &ray));
    EXPECT_GT(ray.normalized().dot(p.normalized()), 1.0 - 1e-6);
  }
}
TEST(MeiCameraModel, RejectsBehindCamera) {
  EXPECT_FALSE(m.project(Eigen::Vector3d(0,0,-1), &uv));
}
TEST(MeiCameraModel, RejectsBadYaml) { /* missing file -> false + error */ }
```
`test/data/camera_calib_mei.yaml` 写入冻结 K/xi/D（OpenCV FileStorage 格式）。

- [ ] **Step 2: 运行并确认失败**

```bash
cmake -S src/rosiwit_camera -B src/rosiwit_camera/build
cmake --build src/rosiwit_camera/build -j4
# 期望：编译失败（模型头/实现不存在）
```

- [ ] **Step 3: 实现模型 + CMake**

- `CMakeLists.txt`：C++17；`find_package(Eigen3 REQUIRED)`、`find_package(OpenCV REQUIRED COMPONENTS core calib3d)`；`add_library(rosiwit_camera src/mei_camera_model.cpp)`；`target_include_directories(... include)`；standalone 时 `enable_testing()` + gtest glob。
- 头文件包含 `<Eigen/Core>`、`<Eigen/Geometry>`、`<string>`；不 include ROS。
- 实现使用 `cv::FileStorage` 读 `camera_matrix`、`xi`、`distortion_coefficients`、`image_width`、`image_height`；校验 3x3、D 长度 4、`xi` 有限。
- `cv::projectPoints`/`cv::undistortPoints` 使用 `std::vector<cv::Point3d>`/`cv::Point2d`，`K`/`D` 转 `cv::Mat`（`D` 1x4）。

- [ ] **Step 4: 运行单测**

```bash
cmake --build src/rosiwit_camera/build -j4
cd src/rosiwit_camera/build && ctest --output-on-failure
# 期望：test_mei_camera_model 全部 PASS
```

- [ ] **Step 5: Commit**

```bash
git add src/rosiwit_camera
git commit -m "feat(camera): ROS-free MEI fisheye camera model + tests"
```

---

### Task 2: ROS1 采集包 + 节点 + 合成模式

**Files:**
- Create: `ros1_ws/src/rosiwit_camera_ros1/CMakeLists.txt`
- Create: `ros1_ws/src/rosiwit_camera_ros1/package.xml`
- Create: `ros1_ws/src/rosiwit_camera_ros1/include/rosiwit_camera_ros1/camera_config.h`
- Create: `ros1_ws/src/rosiwit_camera_ros1/src/camera_config.cpp`
- Create: `ros1_ws/src/rosiwit_camera_ros1/src/usb_fisheye_camera_node.cpp`
- Create: `ros1_ws/src/rosiwit_camera_ros1/config/camera_calib_mei.yaml`
- Create: `ros1_ws/src/rosiwit_camera_ros1/launch/usb_fisheye_camera.launch`

**Interfaces:**
- Consumes: `rosiwit_camera::MeiCameraModel`（Task 1）。
- Produces: 节点 `usb_fisheye_camera`，话题 `image_raw`、`image_compressed`、`camera_info`、`status`（相对 `camera_fisheye` 命名空间）。
- `CameraConfig::load(ros::NodeHandle&, CameraConfig&, std::string* error)` 读 design §6 参数。

- [ ] **Step 1: 先手动确认合成模式能启动**

本任务先让节点可构建/启动；完整 rostest 在 Task 3。先手动验证：

```bash
cd ros1_ws && catkin_make --pkg rosiwit_camera_ros1
roslaunch rosiwit_camera_ros1 usb_fisheye_camera.launch synthetic:=true
rostopic hz /camera_fisheye/image_raw
```

- [ ] **Step 2: 实现配置 + 节点**

- `CameraConfig` 默认值按 design §6；`fourcc` 转 4 字符。
- 节点：
  - `ros::init`、`pnh`、`spinner`；加载 config/model；失败 `ROS_FATAL` 退出。
  - `synthetic`：`cv::Mat` 1280×720 画移动圆/棋盘，按 `synthetic_fps` 发布。
  - 真实采集：`cv::VideoCapture`，backend `v4l2`→`cv::CAP_V4L2`、`dshow`→`cv::CAP_DSHOW`、`any`→`cv::CAP_ANY`；先 width/height/fps 再 FOURCC；打开失败每秒重试并报错。
  - 发布：`cv_bridge::CvImage(header,"bgr8",frame)`；`cv::imencode(".jpg",...)`；`sensor_msgs::CameraInfo` 按 design §6 填 `K/D/R/P`、`distortion_model="omnidir_mei"`；`~status` JSON 1 Hz。
  - 时间戳 `ros::Time::now()`；`frame_id` config。
- `CMakeLists.txt`：`add_subdirectory(../../../src/rosiwit_camera ...)`；`add_executable`；link `rosiwit_camera ${catkin_LIBRARIES} ${OpenCV_LIBS}`；install launch/config。
- `package.xml`：`roscpp sensor_msgs std_msgs cv_bridge eigen`（OpenCV CMake 查找）。

- [ ] **Step 3: 构建并合成模式 smoke**

```bash
cd ros1_ws && source /opt/ros/melodic/setup.bash
catkin_make -DCATKIN_WHITELIST_PACKAGES=rosiwit_camera_ros1
roslaunch rosiwit_camera_ros1 usb_fisheye_camera.launch synthetic:=true
# 另一个终端：rostopic hz /camera_fisheye/image_raw /camera_fisheye/image_compressed
# 期望：都有 ~10 Hz；camera_info 有消息
```

- [ ] **Step 4: Commit**

```bash
git add ros1_ws/src/rosiwit_camera_ros1
git commit -m "feat(camera): ROS1 USB fisheye capture node + synthetic mode"
```

---

### Task 3: rostest + 录包脚本 + README

**Files:**
- Create: `ros1_ws/src/rosiwit_camera_ros1/test/test_camera_node_synthetic.py`
- Create: `ros1_ws/src/rosiwit_camera_ros1/test/camera_node_synthetic.test`
- Create: `ros1_ws/src/rosiwit_camera_ros1/scripts/record_fisheye.sh`
- Create: `ros1_ws/src/rosiwit_camera_ros1/README.md`
- Modify: `CMakeLists.txt`（`add_rostest`、install script）
- Modify: `package.xml`（`rostest`、`rospy`）

**Interfaces:**
- Consumes: Task 2 节点/话题。
- Produces: `rostest` 通过；录包脚本。

- [ ] **Step 1: 写 Python rostest**

```python
class CameraSyntheticTest(unittest.TestCase):
    def test_topics(self):
        raw = rospy.wait_for_message('/camera_fisheye/image_raw', Image, timeout=10)
        comp = rospy.wait_for_message('/camera_fisheye/image_compressed', CompressedImage, timeout=10)
        info = rospy.wait_for_message('/camera_fisheye/camera_info', CameraInfo, timeout=10)
        self.assertEqual(raw.width, 1280)
        self.assertEqual(raw.height, 720)
        self.assertEqual(comp.format, 'jpeg')
        self.assertEqual(info.distortion_model, 'omnidir_mei')
        self.assertEqual(len(info.D), 5)
        self.assertGreater(info.K[0], 0.0)
```
`camera_node_synthetic.test` 用 `<group ns="camera_fisheye">` 启动节点 + 该测试（话题为 `/camera_fisheye/...`）。

- [ ] **Step 2: 写录包脚本**

```bash
#!/usr/bin/env bash
# usage: record_fisheye.sh OUT_DIR [SECONDS] [--raw]
```
默认录 `/camera_fisheye/image_compressed /camera_fisheye/camera_info /vanjee_points722 /vanjee_lidar_imu_packets /tf /tf_static /odom`；`--raw` 加 `image_raw`；`timeout` 限制时长。

- [ ] **Step 3: 跑 rostest + 录包 smoke**

```bash
cd ros1_ws && source /opt/ros/melodic/setup.bash
catkin_make -DCATKIN_WHITELIST_PACKAGES=rosiwit_camera_ros1
rostest rosiwit_camera_ros1 camera_node_synthetic.test
# 期望：1 test, 0 failures
```

- [ ] **Step 4: Commit**

```bash
git add ros1_ws/src/rosiwit_camera_ros1
git commit -m "test(camera): synthetic rostest + recording script + README"
```

---

### Task 4: 真实相机/目标机 smoke（可 BLOCKED）

**Files:**
- Modify: `ros1_ws/src/rosiwit_camera_ros1/README.md`（实测记录）
- Test: `/dev/video0` 或 AO3

- [ ] **Step 1: 在能访问 USB 的 Linux（WSL usbipd 或 AO3）上运行**

```bash
v4l2-ctl --list-formats-ext -d /dev/video0
roslaunch rosiwit_camera_ros1 usb_fisheye_camera.launch \
  device:=/dev/video0 width:=1280 height:=720 fps:=30
rostopic hz /camera_fisheye/image_raw /camera_fisheye/image_compressed
```

- [ ] **Step 2: 记录结果**

连续 30 s，帧率 >20、无崩溃、raw/compressed/info 时间戳一致；把命令/输出/设备节点写入 README。无硬件则明确写 BLOCKED，合成模式验收仍算通过。

- [ ] **Step 3: Commit**

```bash
git add ros1_ws/src/rosiwit_camera_ros1/README.md
git commit -m "docs(camera): real-device smoke results"
```

---

### Task 5: AO3 外参/部署（后续，单独排期）

不在本计划内：安装位置确定后做相机到 `base_link`/lidar/IMU 外参；切换 AO3 配置/重启需用户确认。
