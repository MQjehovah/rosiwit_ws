# rosiwit_recorder（核心）

ROS 无关的 MCAP 数据读写核心，供 ROS1/ROS2 薄接口层复用。

当前为 **P1 核心骨架**：从 `mcap_recorder` 迁移 MCAP writer、schema/消息定义和 zstd/lz4 分包/压缩；后续阶段加：

- MCAP reader
- H.264 视频（`foxglove.CompressedVideo`）
- ROS1 `rosiwit_recorder_ros1` / ROS2 `rosiwit_recorder_ros2` 薄接口

## 构建与测试

```bash
cd src/rosiwit_recorder
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DROSIWIT_RECORDER_USE_VENDORED_LIBS=ON
cmake --build build -j4
(cd build && ctest --output-on-failure)
```

`vendor/{mcap,zstd,lz4}` 在仓库根目录；若系统 zstd/lz4 足够新，可去掉
`ROSIWIT_RECORDER_USE_VENDORED_LIBS=ON`。GCC 7.5（ROS1 Melodic）下核心已处理
`<experimental/filesystem>` 和 `stdc++fs`。

## 许可

核心代码沿用 `mcap_recorder` 的 Apache-2.0；`vendor/mcap`、
`vendor/zstd`、`vendor/lz4` 的许可证分别在各目录的 `LICENSE`。
