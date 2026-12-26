#!/bin/bash
# ============================================================================
# robot_movebase 兼容层隔离冒烟 (不会碰实车)
#
# 起一个私有 roscore (127.0.0.1:$PORT) 和 /navtest 命名空间下的本节点,
# 由 movebase_smoke_driver.py 造 /map + /odom + TF, 验证:
#   action 可用 / 不支持命令失败码 / 旋转 / 倒车 / 两点规划 / 路径跟踪 /
#   cancel -> PREEMPTED / 取消后不自行恢复
#
# 前置: source /opt/ros/melodic/setup.bash + 本工作空间 devel/setup.bash
# 用法: smoke_movebase.sh [port]
# 退出: 0 = 全 PASS; 1 = 有 FAIL; 2 = 环境不可用
# ============================================================================
set -u

here="$(cd "$(dirname "$0")" && pwd)"
port="${1:-${PORT:-11420}}"

if ! command -v rosparam >/dev/null 2>&1; then
    echo "找不到 ROS 命令, 请先 source /opt/ros/melodic/setup.bash" >&2
    exit 2
fi
if ! rospack find rosiwit_navigation_ros1 >/dev/null 2>&1; then
    echo "找不到 rosiwit_navigation_ros1, 请先 source 工作空间 devel/setup.bash" >&2
    exit 2
fi

export ROS_MASTER_URI="http://127.0.0.1:${port}"
export ROS_IP=127.0.0.1
if ! [[ "$port" =~ ^[0-9]+$ ]] || [ "$port" -lt 1024 ] || [ "$port" -gt 65535 ] ||
   [ "$port" -eq 11311 ] || rosparam list >/dev/null 2>&1; then
    echo "Need an unused private ROS port"
    exit 2
fi
ROS_HOME="$(mktemp -d /tmp/rosiwit_movebase_smoke.XXXXXXXX)" || exit 2
export ROS_HOME

cleanup() {
    [ -n "${NODE_PID:-}" ] && kill "$NODE_PID" 2>/dev/null
    [ -n "${CORE_PID:-}" ] && kill "$CORE_PID" 2>/dev/null
    wait 2>/dev/null
}
trap cleanup EXIT

roscore -p "$port" >"$ROS_HOME"/movebase_smoke_core.log 2>&1 &
CORE_PID=$!
for _ in $(seq 1 40); do
    rosparam list >/dev/null 2>&1 && break
    sleep 0.5
done
kill -0 "$CORE_PID" 2>/dev/null && rosparam list >/dev/null 2>&1 || exit 2
if [ "${NAV_TEST_CLOCK:-0}" = 1 ]; then
    rosparam set /use_sim_time true || exit 2
fi

# 用真实部署配置 (default.yaml) 跑, 只把两个输出话题改到 /navtest,
# 避免碰到实车 (私有 master 本身也不会影响实车).
CONFIG="$(rospack find rosiwit_navigation_ros1)/config/default.yaml"
rosparam load "$CONFIG" /navtest/navtest || exit 2
if [ -n "${NAV_TEST_CONFIG:-}" ]; then
    rosparam load "$NAV_TEST_CONFIG" /navtest/navtest || exit 2
fi
rosparam set /navtest/navtest/cmd_vel_topic /navtest/cmd_vel
rosparam set /navtest/navtest/movebase_cmd_vel_topic /navtest/movebase_cmd_vel

rosrun rosiwit_navigation_ros1 rosiwit_navigation_ros1_node \
    __name:=navtest __ns:=/navtest \
    _rviz_goal_topic:=/navtest/move_base_simple/goal \
    >"$ROS_HOME"/movebase_smoke_node.log 2>&1 &
NODE_PID=$!

for _ in $(seq 1 120); do
    rostopic list 2>/dev/null | grep -q '^/navtest/RobotNaviCmdAction/goal$' && break
    sleep 0.5
done

timeout 120s python "$here/movebase_smoke_driver.py"
rc=$?
if ! kill -0 "$NODE_PID" 2>/dev/null; then rc=1; fi
if [ "$rc" -ne 0 ]; then tail -30 "$ROS_HOME/movebase_smoke_node.log"; fi
echo "节点日志: $ROS_HOME/movebase_smoke_node.log"
exit $rc
