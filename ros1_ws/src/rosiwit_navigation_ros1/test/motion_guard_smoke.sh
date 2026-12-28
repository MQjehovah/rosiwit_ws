#!/usr/bin/env bash
# Run after sourcing the ROS1 workspace. Never use the caller's ROS master.
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
logs=$(mktemp -d)
export ROS_IP=127.0.0.1
unset ROS_HOSTNAME
port=$(python -c 'import socket;s=socket.socket();s.bind(("127.0.0.1",0));print(s.getsockname()[1])')
export ROS_MASTER_URI="http://127.0.0.1:$port"
export NAV_SMOKE_MASTER="$ROS_MASTER_URI"
echo "Private ROS master $ROS_MASTER_URI, logs $logs"
roscore -p "$port" > "$logs/master.log" 2>&1 & master=$!
cleanup() {
  if [[ -n "${node:-}" ]]; then kill "$node" 2>/dev/null || true; fi
  kill "$master" 2>/dev/null || true
  wait || true
}
trap cleanup EXIT
for i in {1..20}; do
  kill -0 "$master"
  if rosparam get /rosdistro 2>/dev/null; then break; fi
  sleep .5
done
rosparam load "$here/../config/default.yaml" /nav_test
if [[ "${1:-}" == "--straight" ]]; then
  rosparam set /nav_test/replan_max_interval 2.3
  # --straight [mppi|rpp] runs the same periodic-replan case with either controller.
  rosparam set /nav_test/controller_name "${2:-mppi}"
fi
rosrun rosiwit_navigation_ros1 rosiwit_navigation_ros1_node __name:=nav_test \
  _require_localization_source:=false /cmd_vel:=/test_vel /movebase_cmd_vel:=/test_compat \
  /goal_pose:=/test_goal /map:=/test_map /scan:=/test_scan /odom:=/test_odom \
  > "$logs/node.log" 2>&1 & node=$!
sleep 1
python -u "$here/motion_guard_smoke.py" "$@" || { tail -20 "$logs/node.log"; exit 1; }
