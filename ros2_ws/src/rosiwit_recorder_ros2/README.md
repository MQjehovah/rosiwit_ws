# rosiwit_recorder_ros2

ROS2 thin recorder built on `src/rosiwit_recorder`.

- Records arbitrary topics via `create_generic_subscription` as `ros2msg` MCAP
  channels with QoS metadata.
- Maps pre-encoded H.264/H.265 `sensor_msgs/msg/CompressedImage` topics
  (`video_topics`) to the standard `foxglove.CompressedVideo` MCAP channel.
- Encodes raw `sensor_msgs/msg/Image` topics (`image_topics`) with a hardware
  GStreamer encoder (`mpph264enc` on Rockchip, `v4l2h264enc`, `nvv4l2h264enc`;
  `x264enc` on a dev machine).
- Services: `~/start`, `~/stop`, `~/status` (`std_srvs/srv/Trigger`).

## Build

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select rosiwit_recorder_ros2
source install/setup.bash
```

## Run

```bash
ros2 launch rosiwit_recorder_ros2 rosiwit_recorder_ros2.launch.py
# edit the launch parameters:
#   'video_topics': ['/camera_fisheye/video_h264']
#   'image_topics': ['/camera_fisheye/image_raw']
#   'image_encoder': 'mpph264enc'
```

- `video_topics`: pre-encoded `sensor_msgs/msg/CompressedImage` with
  `format: h264/h265`, Annex-B (keyframes include SPS/PPS).
- `image_topics`: raw `sensor_msgs/msg/Image`; encoded by GStreamer hardware
  encoder. Needs `libgstreamer1.0-dev`, `libgstreamer-plugins-base1.0-dev`,
  `gstreamer1.0-plugins-bad` (`h264parse`), and the target's hardware plugin
  (`mpph264enc` on Rockchip). Without GStreamer dev the node builds but logs
  `built without GStreamer support` if used.
- `image_encoder`: `mpph264enc` | `v4l2h264enc` | `nvv4l2h264enc` | `x264enc`
  (`x264enc` needs `gstreamer1.0-plugins-ugly`, useful on a dev machine).

## Output

MCAP directory with `data_0.mcap`, `metadata.yaml`, `session.yaml`;
`ros2 bag info` recognizes the MCAP storage. Video playback is handled by the
consumer (Foxglove or a custom decoder); this package does not implement a
replay node.
