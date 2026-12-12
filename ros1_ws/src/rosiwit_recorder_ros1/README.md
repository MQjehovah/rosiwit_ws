# rosiwit_recorder_ros1

ROS1 thin recorder built on `src/rosiwit_recorder`.

- Records arbitrary `topic_tools::ShapeShifter` topics as `ros1msg` MCAP channels.
- Maps pre-encoded H.264/H.265 `sensor_msgs/CompressedImage` topics
  (`video_topics`) to the standard `foxglove.CompressedVideo` MCAP channel.
- Encodes raw `sensor_msgs/Image` topics (`image_topics`) with a hardware
  GStreamer encoder (`mpph264enc` on Rockchip, `v4l2h264enc`, `nvv4l2h264enc`;
  `x264enc` on a dev machine).
- Services: `/rosiwit_recorder/start`, `/stop`, `/status` (`std_srvs/Trigger`).

## Build

```bash
cd ros1_ws
source /opt/ros/melodic/setup.bash
catkin_make --only-pkg-with-deps rosiwit_recorder_ros1
source devel/setup.bash
```

Ubuntu 18.04 / Melodic defaults to **lz4** because the system zstd 1.3.3 is
too old for mcap (`ZSTD_compress2`). On a target with zstd >= 1.4:

```bash
catkin_make --only-pkg-with-deps rosiwit_recorder_ros1 \
  -DROSIWIT_RECORDER_ENABLE_ZSTD=ON
```

The compression setting is uniform for all MCAP chunks (ROS messages and
video), with no per-channel special handling.

## Run

```bash
roslaunch rosiwit_recorder_ros1 rosiwit_recorder_ros1.launch \
  output_dir:=/data/mcap compression:=lz4 \
  image_topics:="[/camera_fisheye/image_raw]" \
  image_encoder:=mpph264enc image_bitrate_kbps:=4000 image_gop:=30
```

- `video_topics`: pre-encoded `sensor_msgs/CompressedImage` with
  `format: h264/h265`, Annex-B (keyframes include SPS/PPS).
- `image_topics`: raw `sensor_msgs/Image`; encoded by GStreamer hardware
  encoder. Needs `libgstreamer1.0-dev`, `libgstreamer-plugins-base1.0-dev`,
  `gstreamer1.0-plugins-bad` (`h264parse`), and the target's hardware plugin
  (`mpph264enc` on Rockchip). Without GStreamer dev the node builds but logs
  `built without GStreamer support` if used.
- `image_encoder`: `mpph264enc` | `v4l2h264enc` | `nvv4l2h264enc` | `x264enc`
  (`x264enc` needs `gstreamer1.0-plugins-ugly`, useful on a dev machine).

## Output

MCAP directory with `data_0.mcap`, `session.yaml`; Foxglove/mcap tools can
read it. ROS1 `rosbag play` cannot read MCAP.
