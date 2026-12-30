# 顶视鱼眼视觉辅助定位设计（M1：平面约束 VO）

- 日期：2026-12-30
- 状态：M1 开发中
- 背景：顶视 200° USB 鱼眼（DECXIN-3081V1，/dev/video0）实测能看到天花板结构，
  静态抓帧约 440 个 GFTT 特征、清晰度约 320；激光 SLAM 主定位在长走廊/重复结构
  存在弱轴时，希望用顶视视觉提供独立方向和短时相对运动约束。
- 关联：`docs/superpowers/specs/2026-12-12-usb-fisheye-camera-design.md`（相机采集节点与 MEI 标定）

## 1. 目标

1. 利用顶视鱼眼 + 已知/标定的天花板平面约束，输出**平面 3DoF 相对 VO**（x/y/yaw），
   作为激光 SLAM 的辅助定位输入；不依赖旧地图，不直接写图。
2. 通过既有通用接口 `/slam/vo_odom`（`geometry_msgs/PoseWithCovarianceStamped`）
   对接现有 `SlamAlgorithm::onRelative` / `LocalizationPipeline` / 定位 EKF；
   通过质量分、协方差和 reanchor 大协方差实现可拒绝/降权。
3. 保持默认关闭；标定和现场数据验证通过后才启用。

## 2. 非目标（M1）

- 不做视觉地图构建、视觉回环/重定位（M2 再单独设计，视觉地图不写全局地图）。
- 不改 debug_bridge/导航/激光核心算法；不改变现有主定位路径。
- 不假设相机默认安装外参正确：外参和天花板高度作为显式配置，现场标定后填写。

## 3. 方案

### 3.1 核心投影（ROS 无关，Python 2.7/3 兼容）

在 `planar_vo.py` 增加 MEI 鱼眼投影/反投影：
- 给定像素和 `K`、`xi`、`D=[k1,k2,p1,p2]`，用径向-切向 Newton 反畸变，
  再用 MEI 闭式反投影得到单位射线。
- 由相机外参 `base_footprint <- camera_optical` 将射线变到 base 系，与水平天花板平面
  `z = ceiling_z`（base_footprint 系，米）求交，得到天花板上的 2D 点 (x, y)。
- 只保留相机前方且在有效距离范围内的点；距离/外参无效时返回 None。

### 3.2 VO 节点 `vo_fisheye_node.py`

- 订阅 `/camera_fisheye/image_raw` 与 `/camera_fisheye/camera_info`（`distortion_model=omnidir_mei`）。
- 灰度降采样到可配置宽度（默认 640），按比例缩放 `K`；只在前景有效圆区和非过曝区域
  检测 GFTT 特征，LK 前后向校验；将同一物理特征分别投影到前后两帧 base 系天花板平面，
  用 2D RANSAC 拟合 `P_prev = R(theta) Q_cur + t`。
- 用最大速度/最大角速度、内点数和重投影 RMS 做质量门控；帧间断档/失败后重新锚定，
  发布大协方差使融合层拒绝跳变。
- 累积平面位姿并按既有约定发布到 `/slam/vo_odom`：
  - `header.frame_id = vo_fisheye`
  - 平移/旋转协方差布局沿用现有 `vo_ground_node.py` / `vo_rgbd_node.cpp` 的核心约定
    （`c[0],c[7],c[14]=rot_var`，`c[21],c[28],c[35]=trans_var`）。
- 提供 `vo_fisheye.launch` 与参数：相机话题、外参、`ceiling_z`、距离/特征/门限/过曝阈值、输出话题。

### 3.3 与现有定位链路的接入

- 启动采集 `usb_fisheye_camera.launch` 和 `vo_fisheye.launch`，在核心配置里打开独立开关
  `global.input.use_fisheye_vo: true`（默认 false，话题
  `global.input.fisheye_vo_topic: /slam/fisheye_vo_odom`），不影响原有
  `use_vo_odom`；若走 ground_vo 打滑观测，则同时按现有开关配置
  `motion_quality.ground_vo`（默认 off）。
- 现有融合层已有 `EkfPoseFusion::onRelative` 的 chi2 门控、最大修正和滑移质量逻辑，
  M1 不新增写图/回环逻辑。

## 4. 约束与风险

- 相机外参和天花板高度标定错误会直接导致平面投影和尺度错误；现场必须确认
  `base_footprint <- camera_fisheye_link` 与 `ceiling_z`，相机暴露/脏污/灯光过曝时质量分下降。
- 单目平面约束永远有尺度/平面退化风险，只作为辅助，不替代激光主定位。
- Python 节点需兼容设备 Python 2.7 + OpenCV 3.2；计算耗时目标 10Hz 下不抢跟踪线程。
- RK3588 负载高时默认不启用；后续用真实行驶数据调整特征数/降采样/频率。

## 5. 验证

- `test_planar_vo.py` 增加 MEI 中心/边缘投影往返、平面距离和无效射线用例。
- 语法/单测通过后，在现场标定外参/天花板高度并录制行驶 bag，比较鱼眼 VO 与激光/轮速轨迹。
- 通过条件（现场）：连续帧特征存活率、RANSAC 内点率、航向/位移误差、CPU 耗时满足门限后，
  再打开 `use_vo_odom` 做融合回放。
