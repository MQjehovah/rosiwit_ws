# rosiwit_recorder（核心）

ROS 无关的 MCAP 数据读写核心，供 ROS1/ROS2 薄接口层复用。

当前为 **P2 核心**：MCAP writer/reader、schema/消息定义、zstd/lz4 分包/压缩，
以及标准 `foxglove.CompressedVideo` H.264 视频通道（预编码 Annex-B 帧）。
后续阶段加 ROS1/ROS2 薄接口和 raw image → H.264 编码后端。

## 构建与测试

```bash
cd src/rosiwit_recorder
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
(cd build && ctest --output-on-failure)
```

依赖系统 `libzstd`/`liblz4`（zstd 必须有 decompress，reader 需要）。
Ubuntu 18.04 的 lz4 太旧时：

```bash
cmake -S . -B build -DROSIWIT_RECORDER_USE_VENDORED_LZ4=ON
```

`vendor/mcap`（Apache-2.0）和 `vendor/lz4`（BSD）随仓库提供；zstd 用系统库，
不再使用只能压缩、不能解压的裁剪版 vendor zstd。

## 视频

`Session::writeVideo(topic, frame_id, "h264", annex_b, size, stamp_ns)` 写标准
`foxglove.CompressedVideo` protobuf message：

- `format="h264"`，Annex-B，关键帧包含 SPS/PPS
- 每帧一条 message；时间戳用图像 header
- MCAP 的 zstd/lz4 设置对所有 chunk 一致，不对视频单独处理

## 许可

核心代码沿用 `mcap_recorder` 的 Apache-2.0；`vendor/mcap`、`vendor/lz4`
的许可证在各目录的 `LICENSE`。系统 zstd/lz4 按其自身许可证。
