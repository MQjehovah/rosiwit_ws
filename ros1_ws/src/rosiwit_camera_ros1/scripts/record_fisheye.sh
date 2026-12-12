#!/usr/bin/env bash
# Record the fisheye camera plus the robot's lidar/IMU/TF/odom topics.
# Usage: record_fisheye.sh [OUT_DIR] [SECONDS] [--raw]
set -uo pipefail

OUT_DIR="${1:-$HOME/fisheye_bags}"
DURATION="${2:-120}"
RAW=0
if [ "${3:-}" = "--raw" ]; then
  RAW=1
fi

mkdir -p "$OUT_DIR"
STAMP="$(date +%Y%m%d_%H%M%S)"
BAG="$OUT_DIR/fisheye_${STAMP}.bag"

TOPICS="/camera_fisheye/image_compressed \
/camera_fisheye/camera_info \
/vanjee_points722 \
/vanjee_lidar_imu_packets \
/tf /tf_static /odom"

if [ "$RAW" = "1" ]; then
  TOPICS="/camera_fisheye/image_raw $TOPICS"
fi

echo "recording ${DURATION}s -> ${BAG}"
echo "topics: ${TOPICS}"
timeout "$DURATION" rosbag record -O "$BAG" $TOPICS || true
echo "done: ${BAG}"
