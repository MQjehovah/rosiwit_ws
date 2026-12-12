# rosiwit_recorder_ros1

ROS1 thin recorder built on `src/rosiwit_recorder`.

- Records arbitrary `topic_tools::ShapeShifter` topics as `ros1msg` MCAP channels.
- Maps pre-encoded H.264/H.265 `sensor_msgs/CompressedImage` topics
  (`video_topics`) to the standard `foxglove.CompressedVideo` MCAP channel.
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
  video_topics:="[/camera_fisheye/video_h264]"
```

`video_topics` entries must publish `sensor_msgs/CompressedImage` with
`format: h264` or `h265`, Annex-B (keyframes include SPS/PPS). The recorder
does not encode raw `sensor_msgs/Image` yet.

## Output

MCAP directory with `data_0.mcap`, `session.yaml`; Foxglove/mcap tools can
read it. ROS1 `rosbag play` cannot read MCAP.
