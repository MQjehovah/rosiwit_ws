# rosiwit_recorder_ros2

ROS2 thin recorder built on `src/rosiwit_recorder`.

- Records arbitrary topics via `create_generic_subscription` as `ros2msg` MCAP
  channels with QoS metadata.
- Maps pre-encoded H.264/H.265 `sensor_msgs/msg/CompressedImage` topics
  (`video_topics`) to the standard `foxglove.CompressedVideo` MCAP channel.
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
# or set video_topics in the launch parameters:
#   'video_topics': ['/camera_fisheye/video_h264']
```

`video_topics` entries must publish `sensor_msgs/msg/CompressedImage` with
`format: h264` or `h265`, Annex-B (keyframes include SPS/PPS). Raw
`sensor_msgs/msg/Image` encoding is a later optional backend.

## Output

MCAP directory with `data_0.mcap`, `metadata.yaml`, `session.yaml`;
`ros2 bag info` recognizes the MCAP storage. Video playback is handled by the
consumer (Foxglove or a custom decoder); this package does not implement a
replay node.
