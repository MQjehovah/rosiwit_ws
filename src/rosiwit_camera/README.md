# rosiwit_camera

ROS 无关的 200° 鱼眼相机模型核心。

- `include/rosiwit_camera/mei_camera_model.h`：MEI / unified camera 模型
  （`K`、`xi`、`k1,k2,p1,p2`），提供 `project` / `unproject`。
- 标定文件为 OpenCV FileStorage YAML（`camera_matrix`、`xi`、
  `distortion_coefficients`、`image_width`、`image_height`）。
- 只依赖 Eigen + OpenCV（仅 `cv::FileStorage` 读 YAML）；投影/反投影数学
  自己实现，不依赖 OpenCV contrib。

## 构建与单测

```bash
cd src/rosiwit_camera
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
ctest --test-dir build --output-on-failure
```

## 示例

```cpp
rosiwit_camera::MeiCameraModel model;
std::string err;
if (!model.loadFromYaml("camera_calib_mei.yaml", &err)) { /* ... */ }

Eigen::Vector2d uv;
model.project(Eigen::Vector3d(0, 0, 1), &uv);

Eigen::Vector3d ray;
model.unproject(uv, &ray);
```

ROS1 薄节点在 `ros1_ws/src/rosiwit_camera_ros1`，通过 `add_subdirectory`
复用本库。
