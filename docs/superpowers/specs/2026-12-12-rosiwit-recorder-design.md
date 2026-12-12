# rosiwit_recorder 设计（通用 MCAP 数据读写 + H.264）

- 日期：2026-12-12
- 状态：方向已批准；直接在 master 上实现，不建分支
- 目标：把现有 `mcap_recorder` 扩展成通用数据格式读写库，ROS1/ROS2 只做薄接口层

## 1. 目标

1. **ROS 无关核心**：MCAP 读写、schema/channel、zstd/lz4、H.264 视频、可选环形保留。
2. **标准优先**：
   - ROS1 消息：`ros1msg` schema + `ros1` message encoding + `ros1` profile
   - ROS2 消息：`ros2msg` schema + `cdr` encoding + `ros2` profile
   - H.264：标准 `foxglove.CompressedVideo`（protobuf，`format="h264"`）
   - MCAP：官方 mcap C++ 写 header/schema/channel/message/chunk/index/summary
3. **压缩一致**：`zstd`/`lz4` 对所有 chunk 统一生效，不对视频 channel 做特殊处理。
4. **只做读写**：核心提供 reader + H.264 decoder API；不实现 ROS 回放层，回放由用户自己解决。
5. **ROS1/ROS2 薄层**：录制任意消息 + raw image 编码 H.264；不做回放节点。

## 2. 非目标

- 不做 ROS1 `rosbag`（`.bag`）格式；MCAP 不是 ROS1 原生 bag。
- 不做回放 UI/节点；只提供 C++ reader/decoder API。
- 不做相机驱动、感知、SLAM。
- 不改变现有 `rosiwit_camera` 的采集接口。

## 3. 包结构

```
src/rosiwit_recorder/                 # ROS 无关核心
  include/rosiwit_recorder/
    mcap_writer.h / mcap_reader.h
    schema_registry.h
    video_encoder.h / video_decoder.h
    retention.h
  src/...
  test/...
  CMakeLists.txt

ros1_ws/src/rosiwit_recorder_ros1/    # ROS1 薄接口
  src/recorder_node_ros1.cpp
  launch/
  CMakeLists.txt / package.xml

ros2_ws/src/rosiwit_recorder_ros2/    # ROS2 薄接口
  src/recorder_node_ros2.cpp
  launch/
  CMakeLists.txt / package.xml
```

核心通过 `add_subdirectory` 被 ROS1/ROS2 包复用；核心不依赖 ROS。

## 4. 核心 API 草案

```cpp
namespace rosiwit_recorder {

struct Options {
  std::string output_dir{"~/bags"};
  std::string bag_prefix{"scan"};
  std::vector<std::string> topics;
  std::vector<std::string> exclude_topics;
  std::string compression{"zstd"};      // none | lz4 | zstd
  int compression_level{-1};
  std::uint64_t chunk_size{1 << 20};
  std::int64_t max_bag_size{1LL << 30};
  double max_bag_duration{0.0};
  std::string profile{"ros2"};          // ros1 | ros2
};

class Writer {
 public:
  bool open(const Options&, std::string* error);
  ChannelId add_channel(const Schema&, const std::string& topic);
  bool write(ChannelId, std::uint64_t log_time_ns, const void* data, size_t size);
  bool write_video(ChannelId, const VideoFrame&, std::uint64_t stamp_ns);
  void close();
};

class Reader {
 public:
  bool open(const std::string& path, std::string* error);
  bool next(Message& out);              // schema + channel + bytes + log_time
  bool read_video_frame(std::uint64_t stamp_ns, VideoFrame& out);
};
}
```

视频通道统一使用 `foxglove.CompressedVideo` schema；`data` 为 H.264 Annex-B，包含 SPS/PPS，关键帧间隔 1–2 s。

## 5. H.264

两条输入路径：

1. **预编码包**（优先、无外部依赖）：订阅 `sensor_msgs/CompressedImage`（`format="h264"`）或自定义 H.264 packet，直接写 `foxglove.CompressedVideo`。
2. **raw image 编码**（可选后端）：`sensor_msgs/Image` → H.264 encoder：
   - 实现：GStreamer `VideoEncoder`，编码 element 可配：
     `mpph264enc`（RK MPP）、`v4l2h264enc`、`nvv4l2h264enc`、`x264enc`（开发机）；
   - 统一用 `h264parse config-interval=-1` 输出 Annex-B access unit；
   - 构建期无 GStreamer dev 时编译为 stub，只支持预编码包。

不做视频 chunk 特殊压缩；zstd/lz4 与 ROS 消息一致。

## 6. ROS1/ROS2 薄层

- ROS1：`topic_tools::ShapeShifter` 订阅任意消息；`sensor_msgs/Image` 走 H.264 编码；`std_srvs/Trigger` start/stop/status。
- ROS2：`create_generic_subscription` 订阅任意消息；`sensor_msgs/Image` 走 H.264 编码；服务同名。
- 参数与现有 `mcap_recorder` 保持：`output_dir`、`bag_prefix`、`topics`、`exclude_topics`、`compression`、`max_bag_size`、`max_bag_duration`、`autostart`。
- ROS1 的 XML-RPC 32 位限制：`max_bag_size` 默认 ≤2,147,483,647，不能直接使用 2 GiB。

## 7. 从 mcap_recorder 迁移

- 复用 `Session`/`msg_definition`/`mcap_impl`，重命名为 `rosiwit_recorder`。
- 补 `Reader`、`VideoEncoder/Decoder`、`foxglove.CompressedVideo` schema、retention。
- 把 `recorder_node_ros1.cpp`/`recorder_node_ros2.cpp` 拆到独立 ROS 包。
- ROS1 Melodic 兼容（已实测）：
  - GCC 7.5 用 `<experimental/filesystem>` + `stdc++fs`；
  - Ubuntu 18.04 系统 lz4 太旧，用 vendored lz4（`-DMCAP_RECORDER_USE_VENDORED_LIBS=ON`）或要求 lz4 ≥ 1.8.3；
  - ROS1 `NodeHandle::param` 不支持 int64；`max_bag_size` 用 int/XmlRpcValue；
  - Melodic 的 `SubscribeOptions::create` 没有 `TransportHints` 重载，传 `nullptr`。

## 8. 测试/验收

1. **核心 standalone**：MCAP 写→读 round-trip；schema/channel；zstd/lz4/none；分包/索引。
2. **视频**：预编码 H.264 → `foxglove.CompressedVideo` → `mcap info`/Foxglove；raw image 编码（若后端可用）→ 解码 round-trip。
3. **ROS1**：ShapeShifter 录 `/test`；raw image 录 H.264；服务 start/stop/status；MCAP magic/`mcap info`。
4. **ROS2**：generic subscription + image；`ros2 bag info`（MCAP storage）识别；`ros2 bag play` 只验证 ROS 消息，不承诺视频 replay。
5. **压缩一致**：同一文件内 ROS 消息与视频 channel 使用同一 `compression` 配置。

## 9. 阶段性

1. **P1 核心**：从 `mcap_recorder` 拆出 `src/rosiwit_recorder`；MCAP writer/reader；schema；zstd/lz4；standalone 测试。
2. **P2 视频**：`foxglove.CompressedVideo`；预编码 H.264；可选 FFmpeg 编码；解码接口。
3. **P3 ROS1/ROS2 薄层**：拆包、构建、服务、raw image 编码、smoke。
   - 已完成：ROS1/ROS2 服务与 `video_topics`；GStreamer 硬件编码
     `image_topics`；ROS2 `x264enc` 端到端 smoke（40 帧 MCAP → 解码 40 帧）。
4. **P4 保留/运维**：环形保留、磁盘水位、README（待做）。

## 10. 许可

- `mcap` Apache-2.0；系统 zstd（BSD）与 vendor lz4（BSD）；FFmpeg LGPL/GPL 视构建；libx264 GPL；硬件编码器看厂商。
- zstd 使用系统库（reader 需要 decompress），不再使用只能压缩的裁剪版 vendor zstd。
- 现有 `mcap_recorder` 为 Apache-2.0，迁移保留 NOTICE/许可。
- Ultralytics 的 AGPL 不进入本包。
