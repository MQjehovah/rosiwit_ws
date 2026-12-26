#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Isolated end-to-end check for the robot_movebase compat layer.

Runs against a PRIVATE roscore (ROS_MASTER_URI=127.0.0.1:11312) so the real
robot (master on 11311) is never touched: we publish a fake /map, fake /odom,
fake map->base_footprint TF and only observe /navtest/movebase_cmd_vel.
"""
from __future__ import print_function

import math
import sys
import threading
import time

import actionlib
import rospy
import tf2_ros

from geometry_msgs.msg import Pose2D, PoseStamped, TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from actionlib_msgs.msg import GoalID
from std_srvs.srv import Trigger
from xzrobot_ros_dependency.msg import NaviCmdActionAction, NaviCmdActionGoal, SlamInfo
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from rosgraph_msgs.msg import Clock

ACTION = "/navtest/RobotNaviCmdAction"
CMD_TOPIC = "/navtest/movebase_cmd_vel"

failures = []
feedback_seen = {"percent": 0.0, "navi_state": 0, "count": 0}
last_cmd = {"linear": 0.0, "angular": 0.0}
scan_enabled = threading.Event()
scan_enabled.set()
native_cmd = [None]
edge_wall = threading.Event()
base_position = [(0.,0.)]

def on_native(msg):
    native_cmd[0] = (msg.linear.x, msg.angular.z)



def check(name, ok, detail=""):
    print(("[PASS] " if ok else "[FAIL] ") + name + (" " + detail if detail else ""))
    if not ok:
        failures.append(name)


def on_feedback(msg):
    feedback_seen["percent"] = msg.execution_percent
    feedback_seen["navi_state"] = msg.navi_state
    feedback_seen["count"] += 1


def on_cmd(msg):
    last_cmd["linear"] = msg.linear.x
    last_cmd["angular"] = msg.angular.z


def start_odom():
    broadcaster = tf2_ros.TransformBroadcaster()
    transform = TransformStamped()
    transform.header.stamp = rospy.Time.now()
    transform.header.frame_id = "map"
    transform.child_frame_id = "base_footprint"
    transform.transform.rotation.w = 1.0
    publisher = rospy.Publisher("/odom", Odometry, queue_size=1)
    laser = rospy.Publisher("/scan", LaserScan, queue_size=1)
    slam = rospy.Publisher("/slam/info", SlamInfo, queue_size=1)
    scan = LaserScan()
    scan.header.frame_id = "base_footprint"
    scan.angle_min, scan.angle_max = -math.pi, math.pi
    scan.angle_increment = math.pi/180
    scan.range_min, scan.range_max = .05, 10.
    scan.ranges = [4.] * 361
    free_ranges = scan.ranges
    wall_ranges = list(free_ranges)
    for i in range(361):
        angle = scan.angle_min + i*scan.angle_increment
        if math.sin(angle) > .45:
            wall_ranges[i] = .68/math.sin(angle)
    info = SlamInfo()
    info.slam_state, info.location_status, info.matching_degree = SlamInfo.LOCALIZATION, SlamInfo.SUCCESS, 1.


    def loop():
        rate = rospy.Rate(20)
        x = y = yaw = 0.
        previous = rospy.Time.now()
        while not rospy.is_shutdown():
            msg = Odometry()
            msg.header.stamp = rospy.Time.now()
            msg.header.frame_id = "map"
            msg.child_frame_id = "base_footprint"
            dt = max(0., min(.1, (msg.header.stamp-previous).to_sec()))
            previous = msg.header.stamp
            yaw += dt*last_cmd["angular"]
            x += dt*last_cmd["linear"]*math.cos(yaw)
            y += dt*last_cmd["linear"]*math.sin(yaw)
            base_position[0] = (x,y)
            transform.header.stamp = msg.header.stamp
            transform.transform.translation.x = msg.pose.pose.position.x = x
            transform.transform.translation.y = msg.pose.pose.position.y = y
            transform.transform.rotation.z = msg.pose.pose.orientation.z = math.sin(.5*yaw)
            transform.transform.rotation.w = msg.pose.pose.orientation.w = math.cos(.5*yaw)
            msg.twist.twist.linear.x = last_cmd["linear"]
            msg.twist.twist.angular.z = last_cmd["angular"]
            try:
                broadcaster.sendTransform(transform)
                publisher.publish(msg)
                slam.publish(info)
                if scan_enabled.is_set():
                    scan.ranges = wall_ranges if edge_wall.is_set() else free_ranges
                    scan.header.stamp = msg.header.stamp
                    laser.publish(scan)
            except rospy.ROSException:
                break  # 退出时 publisher 已关闭, 不是测试失败
            try:
                rate.sleep()
            except rospy.ROSInterruptException:
                break

    thread = threading.Thread(target=loop)
    thread.setDaemon(True)
    thread.start()


def publish_map(barrier=None):
    publisher = rospy.Publisher("/map", OccupancyGrid, queue_size=1, latch=True)
    grid = OccupancyGrid()
    grid.header.stamp = rospy.Time.now()
    grid.header.frame_id = "map"
    grid.info.resolution = 0.05
    grid.info.width = 200
    grid.info.height = 200
    grid.info.origin.position.x = -5.0
    grid.info.origin.position.y = -5.0
    grid.info.origin.orientation.w = 1.0
    grid.data = [0] * (200 * 200)
    if barrier is not None:
        column = int((barrier+5.)/.05)
        for j in range(200):
            grid.data[200*j+column] = 100
    deadline = time.time() + 10.0
    while publisher.get_num_connections() == 0 and time.time() < deadline:
        rospy.sleep(0.1)
    publisher.publish(grid)
    return publisher


def make_goal(cmd, points=None, backing=0.0):
    goal = NaviCmdActionGoal()
    goal.navi_cmd = cmd
    goal.backing_dist = backing
    for (x, y, theta) in (points or []):
        pose = Pose2D()
        pose.x, pose.y, pose.theta = x, y, theta
        goal.tracking_path.append(pose)
    return goal


def wait_result(client, timeout=8.0):
    if not client.wait_for_result(rospy.Duration(timeout)):
        return None
    return client.get_result()


def wait_until(predicate, timeout=4.0):
    deadline = time.time() + timeout
    while time.time() < deadline:
        if predicate():
            return True
        rospy.sleep(0.05)
    return False


def start_private_clock():
    clock = rospy.Publisher("/clock", Clock, queue_size=1)
    running = threading.Event()
    running.set()

    def loop():
        t = 1000.
        prev = time.time()
        while not rospy.is_shutdown():
            current = time.time()
            if running.is_set():
                t += max(0., current-prev)
                try:
                    clock.publish(Clock(rospy.Time.from_sec(t)))
                except rospy.ROSException:
                    return
            prev = current
            time.sleep(.005)

    thread = threading.Thread(target=loop)
    thread.setDaemon(True)
    thread.start()
    return running


def main():
    rospy.init_node("navtest_driver")
    clock = start_private_clock() if rospy.get_param("/use_sim_time", False) else None
    if clock:
        time.sleep(.5)
    map_pub = publish_map()
    cancel_pub = rospy.Publisher(ACTION + "/cancel", GoalID, queue_size=1)
    start_odom()
    rospy.Subscriber(CMD_TOPIC, Twist, on_cmd)
    rospy.Subscriber("/navtest/cmd_vel", Twist, on_native)
    rospy.sleep(0.5)

    client = actionlib.SimpleActionClient(ACTION, NaviCmdActionAction)
    if not client.wait_for_server(rospy.Duration(20.0)):
        print("[FAIL] action server 未出现: " + ACTION)
        return 2
    check("action server 可用", True, ACTION)

    # 1) 不支持的命令必须立即失败
    feedback_seen["count"] = 0
    client.send_goal(make_goal(4), feedback_cb=on_feedback)
    result = wait_result(client)
    check("navi_cmd=4 -> -4",
          result is not None and result.tracking_path_result == -4,
          "result=%s" % (None if result is None else result.tracking_path_result))
    check("navi_cmd=4 无运动指令",
          abs(last_cmd["linear"]) < 1e-6 and abs(last_cmd["angular"]) < 1e-6,
          "v=%.3f w=%.3f" % (last_cmd["linear"], last_cmd["angular"]))

    # 2) 单点命令缺 tracking_path -> -1
    client.send_goal(make_goal(1), feedback_cb=on_feedback)
    result = wait_result(client)
    check("navi_cmd=1 无点位 -> -1",
          result is not None and result.tracking_path_result == -1,
          "result=%s" % (None if result is None else result.tracking_path_result))

    # 3) 原地旋转: 应出现正角速度; 然后取消
    last_cmd["angular"] = 0.0
    feedback_seen["count"] = 0
    client.send_goal(make_goal(6), feedback_cb=on_feedback)
    rotated = wait_until(lambda: last_cmd["angular"] > 0.05)
    feedback_ok = wait_until(lambda: feedback_seen["count"] > 0)
    check("navi_cmd=6 输出正角速度", rotated, "w=%.3f" % last_cmd["angular"])
    check("navi_cmd=6 有 feedback", feedback_ok, "count=%d" % feedback_seen["count"])
    client.cancel_goal()
    finished = client.wait_for_result(rospy.Duration(8.0))
    check("旋转取消 -> PREEMPTED",
          finished and client.get_state() == actionlib.GoalStatus.PREEMPTED,
          "finished=%s state=%s" % (finished, client.get_state()))

    # 4) 倒车: 应出现负线速度; 然后取消
    rospy.sleep(0.5)
    last_cmd["linear"] = 0.0
    client.send_goal(make_goal(7, backing=0.3), feedback_cb=on_feedback)
    backed = wait_until(lambda: last_cmd["linear"] < -0.01)
    check("navi_cmd=7 输出负线速度", backed, "v=%.3f" % last_cmd["linear"])
    client.cancel_goal()
    finished = client.wait_for_result(rospy.Duration(8.0))
    check("倒车取消 -> PREEMPTED",
          finished and client.get_state() == actionlib.GoalStatus.PREEMPTED,
          "finished=%s state=%s" % (finished, client.get_state()))

    # 5) 两点导航: 在有地图/odom/TF 的前提下应进入规划->控制, 出现正线速度
    rospy.sleep(0.5)
    last_cmd["linear"] = 0.0
    feedback_seen["percent"] = 0.0
    client.send_goal(make_goal(2, [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)]),
                     feedback_cb=on_feedback)
    moved = wait_until(lambda: last_cmd["linear"] > 0.05, timeout=6.0)
    check("navi_cmd=2 规划后输出正线速度", moved, "v=%.3f" % last_cmd["linear"])
    client.cancel_goal()
    finished = client.wait_for_result(rospy.Duration(8.0))
    check("两点导航取消 -> PREEMPTED",
          finished and client.get_state() == actionlib.GoalStatus.PREEMPTED,
          "finished=%s state=%s" % (finished, client.get_state()))

    # 6) 取消后不得自己恢复导航 (回归: 在途规划结果被丢弃)
    rospy.sleep(1.0)
    last_cmd["linear"] = 0.0
    rospy.sleep(1.0)
    check("取消后保持停止",
          abs(last_cmd["linear"]) < 1e-6 and abs(last_cmd["angular"]) < 1e-6,
          "v=%.3f w=%.3f" % (last_cmd["linear"], last_cmd["angular"]))

    # 7) 稠密路径跟踪
    rospy.sleep(0.5)
    last_cmd["linear"] = 0.0
    client.send_goal(make_goal(3, [(0.0, 0.0, 0.0), (0.5, 0.0, 0.0), (1.0, 0.0, 0.0)]),
                     feedback_cb=on_feedback)
    followed = wait_until(lambda: last_cmd["linear"] > 0.05, timeout=6.0)
    check("navi_cmd=3 跟踪路径输出正线速度", followed, "v=%.3f" % last_cmd["linear"])
    client.cancel_goal()
    finished = client.wait_for_result(rospy.Duration(8.0))
    check("路径跟踪取消 -> PREEMPTED",
          finished and client.get_state() == actionlib.GoalStatus.PREEMPTED,
          "finished=%s state=%s" % (finished, client.get_state()))


    # 8) RViz 2D Nav Goal: /move_base_simple/goal (原生目标, 走 ActionTask)
    rospy.sleep(0.5)
    last_cmd["linear"] = 0.0
    goal_pub = rospy.Publisher("/navtest/move_base_simple/goal", PoseStamped,
                               queue_size=1)
    # Transport negotiation is independent of simulated time. A fixed
    # delay can drop the only goal before TCPROS has a subscriber.
    check("RViz goal subscriber ready",wait_until(lambda: goal_pub.get_num_connections()>0))
    rviz_goal = PoseStamped()
    rviz_goal.header.frame_id = "map"
    rviz_goal.header.stamp = rospy.Time.now()
    rviz_goal.pose.position.x = 1.0
    rviz_goal.pose.orientation.w = 1.0
    goal_pub.publish(rviz_goal)
    moved = wait_until(lambda: last_cmd["linear"] > 0.05, timeout=6.0)
    check("RViz goal 触发导航", moved, "v=%.3f" % last_cmd["linear"])
    try:
        stop_nav = rospy.ServiceProxy("/nav_stop", Trigger)
        stop_nav()
        rospy.sleep(0.8)
        check("RViz goal 可被 /nav_stop 停止",
              abs(last_cmd["linear"]) < 1e-6 and abs(last_cmd["angular"]) < 1e-6,
              "v=%.3f w=%.3f" % (last_cmd["linear"], last_cmd["angular"]))
    except rospy.ServiceException as exc:
        check("RViz goal 可被 /nav_stop 停止", False, str(exc))

    # Replace A by B then send a late cancel for A. The fresh command
    # must remain owned by B. Finally starve scan on both velocity topics.
    second = actionlib.SimpleActionClient(ACTION, NaviCmdActionAction)
    second.wait_for_server(rospy.Duration(5.))
    client.send_goal(make_goal(6))
    check("A rotation active", wait_until(lambda: last_cmd["angular"] > .05))
    old_goal_id = client.gh.comm_state_machine.action_goal.goal_id
    second.send_goal(make_goal(3, [(0.,0.,0.),(.5,0.,0.),(1.,0.,0.)]))
    check("A preempted", client.wait_for_result(rospy.Duration(3.)) and
          client.get_state() == actionlib.GoalStatus.PREEMPTED)
    cancel_pub.publish(old_goal_id)
    check("late cancel leaves B active", wait_until(lambda: last_cmd["linear"] > .05)
          and second.get_state() == actionlib.GoalStatus.ACTIVE)
    # Invalid requests must be rejected before disturbing B.
    client.send_goal(make_goal(3, [(0.,0.,0.)]*20001))
    check("oversize rejected without preempting B", client.wait_for_result(rospy.Duration(3.))
          and client.get_state() == actionlib.GoalStatus.REJECTED
          and second.get_state() == actionlib.GoalStatus.ACTIVE)
    scan_enabled.clear()
    rospy.sleep(1.1)
    check("scan timeout stops both topics", native_cmd[0] == (0.,0.) and
          last_cmd["linear"] == 0 and last_cmd["angular"] == 0)
    check("stale scan terminates B", second.wait_for_result(rospy.Duration(2.)) and
          second.get_result().tracking_path_result == -6)
    scan_enabled.set()
    rospy.sleep(.5)
    client.send_goal(make_goal(20,[(-1.,-1.,0.),(2.,-1.,0.),(2.,1.,0.),(-1.,1.,0.)]))
    check("coverage starts",wait_until(lambda: abs(last_cmd["linear"])+abs(last_cmd["angular"])>.05))
    client.cancel_goal()
    check("coverage preempted",client.wait_for_result(rospy.Duration(3.)) and
          client.get_state() == actionlib.GoalStatus.PREEMPTED)
    if clock:
        client.send_goal(make_goal(6))
        check("moving before clock pause", wait_until(lambda: last_cmd["angular"]>.05)
              and client.get_state() == actionlib.GoalStatus.ACTIVE)
        clock.clear()
        try:
            # ROS timers and synthetic sensors stop. The independent watchdog
            # must still send a fresh zero to both publishers on wall time.
            time.sleep(.85)
            check("watchdog stops with frozen ROS time", native_cmd[0] == (0.,0.) and
                  last_cmd["linear"] == 0 and last_cmd["angular"] == 0)
            client.cancel_goal()
            time.sleep(.15)
        finally:
            clock.set()
        rospy.sleep(.3)
        check("no resurrection on clock resume", native_cmd[0] == (0.,0.) and
              last_cmd["linear"] == 0 and last_cmd["angular"] == 0)

    if rospy.get_param("/navtest/navtest/edge_cleaning_enabled", False):
        edge = rospy.Publisher("/edge_cleaning_cmd",String,queue_size=1)
        wait_until(lambda: edge.get_num_connections()>0)
        edge_wall.set()
        rospy.sleep(.3)
        edge.publish("left")
        check("left wall acquired",wait_until(lambda: last_cmd["linear"] > .05))
        edge_wall.clear()
        rospy.sleep(.8)
        check("lost wall stops both outputs",native_cmd[0] == (0.,0.) and
              last_cmd["linear"] == 0 and last_cmd["angular"] == 0)
        edge.publish("stop")
        rospy.sleep(.15)

    if rospy.get_param("/navtest/navtest/test_partial_coverage",False):
        # A barrier through the front overhang. The axle cell is free, but
        # moving or turning across the wall must not be permitted.
        x,y = base_position[0]
        map_pub = publish_map(x+.39)
        rospy.sleep(.6)
        client.send_goal(make_goal(20,[(x-1.,y-1.,0.),(x+2.,y-1.,0.),
                                      (x+2.,y+1.,0.),(x-1.,y+1.,0.)]))
        result = wait_result(client,5.)
        check("partial coverage reports -16 and actual area",result is not None and
              result.tracking_path_result == -16 and 0 < result.execution_percent < 1 and
              result.clean_area > 0, "code=%d progress=%.4f area=%.3f" %
              (result.tracking_path_result,result.execution_percent,result.clean_area) if result else "timeout")
        check("partial coverage stopped",native_cmd[0] == (0.,0.) and
              last_cmd["linear"] == 0 and last_cmd["angular"] == 0)

    print("")
    if failures:
        print("FAILED: %d 项 -> %s" % (len(failures), ", ".join(failures)))
        return 1
    print("ALL PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
