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
if ! [[ "${NAV_TEST_SENSOR_HZ:-20}" =~ ^([1-9][0-9]?|100)$ ]] ||
   ! [[ "${NAV_TEST_ROUNDS:-0}" =~ ^[0-9]+$ ]] ||
   ! [[ "${NAV_TEST_ACTION_THREADS:-0}" =~ ^[012]$ ]]; then
    echo "Expected sensor rate 1..100 Hz, nonnegative rounds, action threads 0..2" >&2
    exit 2
fi
# Persistent per-run artifacts also survive a WSL shutdown.
log_root="${NAV_TEST_LOG_DIR:-${XDG_CACHE_HOME:-$HOME/.cache}/rosiwit-nav-smoke}"
mkdir -p "$log_root" || exit 2
ROS_HOME="$(mktemp -d "$log_root/run.XXXXXXXX")" || exit 2
export ROS_HOME ROS_LOG_DIR="$ROS_HOME/log"
echo "导航测试日志 $ROS_HOME"
printf 'port=%s clock=%s config=%s rounds=%s\n' "$port" "${NAV_TEST_CLOCK:-0}" \
    "${NAV_TEST_CONFIG:-default}" "${NAV_TEST_ROUNDS:-0}" >"$ROS_HOME/status"
printf 'stalls=%s disk=%s\n' "${NAV_TEST_STALLS:-0}" "${NAV_TEST_DISK:-0}" >>"$ROS_HOME/status"
echo "sensor_hz=${NAV_TEST_SENSOR_HZ:-20}" >>"$ROS_HOME/status"
stop_node() {
    # Exercise the ROS shutdown path. Keep the master alive until join completes.
    local expected=0
    if kill -INT "$NODE_PID" 2>/dev/null; then expected=1; fi
    for _ in $(seq 1 100); do
        kill -0 "$NODE_PID" 2>/dev/null || break
        sleep .1
    done
    kill -KILL "$NODE_PID" 2>/dev/null || true
    wait "$NODE_PID"
    local code=$?
    NODE_PID=""
    echo "node_exit=$code requested_shutdown=$expected" | tee -a "$ROS_HOME/status"
    [ "$expected" = 1 ] && [ "$code" = 0 ]
}

cleanup() {
    if [ -n "${NODE_PID:-}" ]; then stop_node; fi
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
rosparam set /navtest/navtest/cmd_vel_topic /navtest/cmd_vel || exit 2
rosparam set /navtest/navtest/chassis_info_topic /navtest/chassis_info || exit 2
rosparam set /navtest/navtest/movebase_cmd_vel_topic /navtest/movebase_cmd_vel || exit 2
if [ -n "${NAV_TEST_ACTION_THREADS:-}" ]; then
    rosparam set /navtest/navtest/movebase_action_threads "$NAV_TEST_ACTION_THREADS" || exit 2
fi
if [ -n "${NAV_TEST_PICKUP:-}" ]; then
    rosparam set /navtest/navtest/cleaning_kinematic_plugin cleaning/WaterPickup || exit 2
    rosparam set /navtest/navtest/coverage_complete_rate 0.045 || exit 2
    rosparam set /navtest/navtest/coverage_headland_width 0.0 || exit 2
    rosparam set /navtest/navtest/cleaning_runout_timeout 14.0 || exit 2
    case "$NAV_TEST_PICKUP" in
        fixed|follow|blocked|obstacle|stale)
            rosparam set /navtest/navtest/water_pickup/mount fixed || exit 2 ;;
        hinged|rows)
            if [ "$NAV_TEST_PICKUP" = rows ]; then
                rosparam set /navtest/navtest/coverage_complete_rate 0.23 || exit 2
            fi
            # Synthetic calibration only, never loaded by a deployment.
            rosparam set /navtest/navtest/water_pickup/arm 0.25 || exit 2
            rosparam set /navtest/navtest/water_pickup/swing_limit 0.52 || exit 2 ;;
        invalid) ;;
        *) echo "NAV_TEST_PICKUP expects fixed, hinged, rows, follow, blocked, obstacle, stale or invalid"; exit 2 ;;
    esac
fi
case "${NAV_TEST_CONFINED:-}" in
    turn|blocked)
        # Shorten the private simulation's watchdog deadlines only.
        rosparam set /navtest/navtest/nav_no_progress_timeout 1.5 || exit 2
        rosparam set /navtest/navtest/nav_safety_stop_timeout 1.5 || exit 2
        if [ "$NAV_TEST_CONFINED" = blocked ]; then
            rosparam set /navtest/navtest/recovery_max_attempts 0 || exit 2
            rosparam set /navtest/navtest/recovery_blocked_timeout 2.0 || exit 2
        fi ;;
    aisle|"") ;;
    *) echo "NAV_TEST_CONFINED expects turn, blocked or aisle"; exit 2 ;;
esac
node=rosiwit_navigation_ros1_node
if [ "${NAV_TEST_STALLS:-0}" = 1 ]; then node=rosiwit_navigation_stall_test_node; fi
if [ "${NAV_TEST_DISK:-0}" = 1 ]; then
    rosparam set /navtest/navtest/motion_metrics_enabled true || exit 2
    rosparam set /navtest/navtest/motion_metrics_csv "$ROS_HOME/metrics.csv" || exit 2
    mkfifo "$ROS_HOME/metrics.csv" || exit 2
fi
rosparam dump "$ROS_HOME/config.yaml" /navtest/navtest || exit 2

rosrun rosiwit_navigation_ros1 "$node" \
    __name:=navtest __ns:=/navtest \
    _rviz_goal_topic:=/navtest/move_base_simple/goal \
    >"$ROS_HOME"/movebase_smoke_node.log 2>&1 &
NODE_PID=$!

for _ in $(seq 1 120); do
    kill -0 "$NODE_PID" 2>/dev/null || break
    rostopic list 2>/dev/null | grep -q '^/navtest/RobotNaviCmdAction/goal$' && break
    sleep 0.5
done

rc=1
if kill -0 "$NODE_PID" 2>/dev/null; then
    timeout -k 5s "${NAV_TEST_TIMEOUT:-120}s" python -u "$here/movebase_smoke_driver.py" \
        2>&1 | tee "$ROS_HOME/driver.log"
    rc=${PIPESTATUS[0]}
fi
if [ "$rc" = 0 ] && [ "${NAV_TEST_REAR:-0}" = 1 ]; then
    # Driver has stopped publishing /clock. Use wall time for the isolated TF test.
    rosparam set /use_sim_time false || exit 2
    timeout -k 3s 20s python -u "$here/../test/rear_labels_smoke.py" \
        2>&1 | tee "$ROS_HOME/rear.log"
    rc=${PIPESTATUS[0]}
fi
echo "driver_exit=$rc" >>"$ROS_HOME/status"
stop_node || rc=1
if [ "$rc" -ne 0 ]; then tail -60 "$ROS_HOME/movebase_smoke_node.log"; fi
exit "$rc"
