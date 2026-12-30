#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Isolated end-to-end check for the robot_movebase compat layer.

Runs against the private loopback master started by smoke_movebase.sh.
Publishes synthetic sensor data and observes both /navtest velocity topics.
"""
from __future__ import print_function

from collections import deque
import os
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
from xzrobot_ros_dependency.msg import (NaviCmdActionAction, NaviCmdActionGoal,
                                       NaviCmdActionActionResult, SlamInfo, ChassisInfo)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64, String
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
dock_panel = threading.Event()
base_position = [(0.,0.)]
base_heading = [0.]
confined = os.environ.get("NAV_TEST_CONFINED", "")
freeze_pose = threading.Event()
rear_obstacle = threading.Event()
pickup_obstacle = threading.Event()
map_name = ["floor_A"]
slam_recovering = threading.Event()
slam_paused = threading.Event()
# Melodic uses Python 2. Linux os.times()[4] measures elapsed real time in
# clock ticks (10 ms here), independent of /clock and wall clock corrections.
elapsed = getattr(time, "monotonic", lambda: os.times()[4])
trace_lock = threading.Lock()
traces = {"native": deque(maxlen=512), "compat": deque(maxlen=512)}


def record_command(topic, msg):
    axes = (msg.linear.x, msg.linear.y, msg.linear.z,
            msg.angular.x, msg.angular.y, msg.angular.z)
    with trace_lock:
        traces[topic].append((elapsed(), any(axes)))


def both_moving():
    with trace_lock:
        return all(q and q[-1][1] for q in traces.values())


def check_stop(label, start, timeout):
    with trace_lock:
        samples = {k: list(q) for k, q in traces.items()}
    for topic, events in samples.items():
        stops = [i for i, (t, moving) in enumerate(events) if t >= start and not moving]
        i = stops[0] if stops else 0
        dt = events[i][0]-events[i-1][0] if i else -1.
        # Allow one watchdog period and 30 ms for clock resolution + TCPROS.
        check(label + " " + topic, i > 0 and events[i-1][1] and
              0 <= dt <= timeout+.020+.030 and not any(m for t, m in events[i:]),
              "last_nonzero_to_zero_ms=%.1f" % (dt*1000))




def on_native(msg):
    record_command("native", msg)
    native_cmd[0] = (msg.linear.x, msg.angular.z)



def check(name, ok, detail=""):
    print(("[PASS] " if ok else "[FAIL] ") + name + (" " + detail if detail else "") +
          " [steady=%.3f ros=%.3f]" % (elapsed(), rospy.Time.now().to_sec()))
    if not ok:
        failures.append(name)


def on_feedback(msg):
    feedback_seen["percent"] = msg.execution_percent
    feedback_seen["navi_state"] = msg.navi_state
    feedback_seen["count"] += 1


def on_cmd(msg):
    record_command("compat", msg)
    last_cmd["linear"] = msg.linear.x
    last_cmd["angular"] = msg.angular.z


def confined_scan(x, y, yaw):
    # Axis-aligned walls in map, with a turning bay behind the entrance.
    ranges = []
    for i in range(361):
        angle = yaw + (i-180)*math.pi/180.
        c, s = math.cos(angle), math.sin(angle)
        r = 4.
        if abs(s) > 1.e-5:
            half = .46 if confined == "aisle" else .49
            d = (math.copysign(half, s)-y)/s
            if d > 0 and (confined == "aisle" or -.10 <= x+d*c <= .98):
                r = min(r, d)
        if confined == "turn" and c > .001:
            d = (.98-x)/c
            if d > 0 and abs(y+d*s) <= .49:
                r = min(r, d)
        if rear_obstacle.is_set() and (i < 9 or i > 351):
            r = min(r, .58)
        ranges.append(r)
    return ranges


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
    # Synthetic 0.25 degree laser and stationary reflective panel in map frame.
    panel = LaserScan()
    panel.header.frame_id = "base_footprint"
    panel.angle_min, panel.angle_max = -math.pi, math.pi
    panel.angle_increment = math.pi/720.
    panel.range_min, panel.range_max = .05, 10.
    panel.ranges = [4.] * 1441
    panel.intensities = [0.] * 1441
    free_ranges = scan.ranges
    wall_ranges = list(free_ranges)
    for i in range(361):
        angle = scan.angle_min + i*scan.angle_increment
        if math.sin(angle) > .45:
            wall_ranges[i] = .68/math.sin(angle)
    info = SlamInfo()
    info.slam_state, info.location_status, info.matching_degree = SlamInfo.LOCALIZATION, SlamInfo.SUCCESS, 1.


    def loop():
        rate = rospy.Rate(int(os.environ.get("NAV_TEST_SENSOR_HZ", "20")))
        x = y = yaw = 0.
        previous = rospy.Time.now()
        while not rospy.is_shutdown():
            msg = Odometry()
            msg.header.stamp = rospy.Time.now()
            msg.header.frame_id = "map"
            msg.child_frame_id = "base_footprint"
            dt = max(0., min(.1, (msg.header.stamp-previous).to_sec()))
            previous = msg.header.stamp
            # Simulate encoder motion on a slipping floor without pose progress.
            if freeze_pose.is_set():
                dt = 0.
            yaw += dt*last_cmd["angular"]
            x += dt*last_cmd["linear"]*math.cos(yaw)
            y += dt*last_cmd["linear"]*math.sin(yaw)
            base_position[0] = (x,y)
            base_heading[0] = yaw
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
                info.map_name = map_name[0]
                info.location_status = SlamInfo.RECOVERING if slam_recovering.is_set() else SlamInfo.SUCCESS
                info.matching_degree = 0. if slam_recovering.is_set() else 1.
                if not slam_paused.is_set():
                    slam.publish(info)
                if scan_enabled.is_set():
                    scan.ranges = wall_ranges if edge_wall.is_set() else free_ranges
                    if pickup_obstacle.is_set():
                        scan.ranges = [.84/math.cos((i-180)*math.pi/180.) if abs(i-180)<40 else 4.
                                       for i in range(361)]
                    if confined in ("turn", "aisle"):
                        scan.ranges = confined_scan(x, y, yaw)
                    if dock_panel.is_set():
                        for i in range(700, 741):
                            panel.ranges[i] = (1.40-x)/math.cos((i-720)*panel.angle_increment+yaw)
                            panel.intensities[i] = 800.
                        panel.header.stamp = msg.header.stamp
                        laser.publish(panel)
                    else:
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


def publish_map(barrier=None, width=200, publisher=None):
    if publisher is None:
        publisher = rospy.Publisher("/map", OccupancyGrid, queue_size=1, latch=True)
    grid = OccupancyGrid()
    grid.header.stamp = rospy.Time.now()
    grid.header.frame_id = "map"
    grid.info.resolution = 0.05
    grid.info.width = width
    grid.info.height = 200
    grid.info.origin.position.x = -5.0
    grid.info.origin.position.y = -5.0
    grid.info.origin.orientation.w = 1.0
    grid.data = [0] * (width * grid.info.height)
    if barrier is not None:
        column = int((barrier+5.)/.05)
        for j in range(grid.info.height):
            grid.data[width*j+column] = 100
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


def disk_stall(client):
    # The first stop opens the isolated metrics FIFO. Withhold its reader
    # for one second, then confirm a real write and a single cancellation.
    import select
    fifo = os.path.join(os.environ["ROS_HOME"], "metrics.csv")
    client.send_goal(make_goal(6))
    check("moving before blocked CSV", wait_until(both_moving))
    start = elapsed()
    client.cancel_goal()
    time.sleep(1.)
    check_stop("zero before CSV open completes", start, .1)
    check("cancel still writing CSV", client.get_state() == actionlib.GoalStatus.ACTIVE)
    fd = os.open(fifo, os.O_RDONLY | os.O_NONBLOCK)
    try:
        readable = select.select([fd], [], [], 3.)[0]
        check("metrics bytes received", bool(readable and os.read(fd, 65536)))
        check("cancel after CSV release", client.wait_for_result(rospy.Duration(3.)) and
              client.get_state() == actionlib.GoalStatus.PREEMPTED)
    finally:
        os.close(fd)
        os.rename(fifo, fifo + ".fifo")


def inject_stalls(client, second):
    events = []
    observer = rospy.Subscriber("/navtest/stall_event", String, lambda m: events.append(m.data))
    requests = rospy.Publisher("/navtest/stall", String, queue_size=1)
    timeout = rospy.get_param("/navtest/navtest/velocity_timeout")
    if not wait_until(lambda: observer.get_num_connections() and requests.get_num_connections()):
        check("stall test node connected", False)
        return
    for point in ("queue", "output"):
        client.send_goal(make_goal(6))
        check("moving before " + point, wait_until(both_moving))
        start = elapsed()
        requests.publish(point)
        check(point + " entered", wait_until(lambda: point + "_begin" in events))
        # Withdraw scan data so a new control iteration cannot authorize motion
        # after the stall. Do not cancel until after the watchdog deadline.
        scan_enabled.clear()
        try:
            time.sleep(timeout+.15)
            check(point + " still blocked", point + "_end" not in events)
            check_stop(point + " watchdog", start, timeout)
            client.cancel_goal()
            check(point + " returned", wait_until(lambda: point + "_end" in events))
            finished = client.wait_for_result(rospy.Duration(3.))
            check(point + " cancelled", finished and
                  client.get_state() == actionlib.GoalStatus.PREEMPTED,
                  "state=%d" % client.get_state())
            time.sleep(.15)
            check_stop(point + " late command discarded", start, timeout)
        finally:
            scan_enabled.set()
        rospy.sleep(.3)
    requests.publish("planner")
    check("planner armed", wait_until(lambda: "planner_armed" in events))
    x, y = base_position[0]
    client.send_goal(make_goal(1, [(x+1., y, 0.)]))
    check("planner entered", wait_until(lambda: "planner_begin" in events))
    second.send_goal(make_goal(6))
    check("planner preempted", client.wait_for_result(rospy.Duration(3.)) and
          client.get_state() == actionlib.GoalStatus.PREEMPTED)
    check("new goal moves during planning", wait_until(both_moving) and
          "planner_end" not in events and last_cmd["angular"] > 0.)
    check("planner returned", wait_until(lambda: "planner_end" in events))
    rospy.sleep(.25)
    check("late plan cannot replace rotation", second.get_state() == actionlib.GoalStatus.ACTIVE
          and last_cmd["linear"] == 0 and last_cmd["angular"] > 0.)
    second.cancel_goal()
    check("rotation cancelled", second.wait_for_result(rospy.Duration(3.)) and
          second.get_state() == actionlib.GoalStatus.PREEMPTED)



def stress(rounds, client, second, cancel_pub, map_pub):
    """Exercise map identity and goal ownership on the private master."""
    third = actionlib.SimpleActionClient(ACTION, NaviCmdActionAction)
    profile = rospy.Publisher("/set_motion_profile", String, queue_size=1)
    zones = rospy.Publisher("/speed_limit_zones", String, queue_size=1)
    results, areas, malformed = [], [], []
    widths = set()

    def on_map(msg):
        widths.add(msg.info.width)
        if len(msg.data) != msg.info.width*msg.info.height:
            malformed.append(msg.header.stamp)

    observers = [
        rospy.Subscriber(ACTION + "/result", NaviCmdActionActionResult,
                         lambda msg: results.append(msg.status.goal_id.id)),
        rospy.Subscriber("/navtest/clean_area", Float64, lambda msg: areas.append(msg.data)),
        rospy.Subscriber("/navtest/clean_map", OccupancyGrid, on_map)]
    if not third.wait_for_server(rospy.Duration(5.)) or not wait_until(
            lambda: all(p.get_num_connections() for p in observers + [profile, zones, cancel_pub])):
        check("stress connections", False)
        return

    def coverage():
        x, y = base_position[0]
        return make_goal(20, [(x-1., y-1., 0.), (x+2., y-1., 0.),
                              (x+2., y+1., 0.), (x-1., y+1., 0.)])

    def active(c):
        return c.get_state() == actionlib.GoalStatus.ACTIVE

    def preempted(c):
        return c.wait_for_result(rospy.Duration(3.)) and c.get_state() == actionlib.GoalStatus.PREEMPTED

    def goal_id(c):
        return c.gh.comm_state_machine.action_goal.goal_id

    expected = []
    # Start each task on a fresh grid. The old task's area belongs only to
    # its result. The live topic must return to zero even on a same-size floor.
    for code in (-2, -1):
        areas[:] = []
        client.send_goal(coverage())
        expected.append(goal_id(client).id)
        check("fresh coverage grid", wait_until(lambda: areas and areas[-1] > 0 and
                                               both_moving()) and areas[0] == 0, str(areas[:3]))
        if code == -2:
            publish_map(width=208, publisher=map_pub)
        else:
            map_name[0] = "floor_B"
        result = wait_result(client, 4.)
        check("map replacement ends old coverage", result is not None and
              result.tracking_path_result == code and result.clean_area > 0,
              str((result.tracking_path_result, result.clean_area)) if result else "timeout")
        check("current area reset", wait_until(lambda: areas and areas[-1] == 0))
        rospy.sleep(.2)
        check("valid map dimensions and stopped", not malformed and native_cmd[0] == (0., 0.)
              and last_cmd["linear"] == last_cmd["angular"] == 0)
        if failures:
            return

    for n in range(rounds):
        # Alternate immediate and moving coverage preemption. Let B enter
        # planning or sampling, then cancel A/B late while C owns rotation.
        client.send_goal(coverage())
        a = goal_id(client)
        if not wait_until(lambda: active(client) and (n % 2 or both_moving())):
            check("coverage active", False, str(n))
            return
        x, y = base_position[0]
        second.send_goal(make_goal(1, [(x+1.5, y, 0.)]))
        b = goal_id(second)
        if not preempted(client) or not wait_until(lambda: active(second)):
            check("A to B", False, str(n))
            return
        zones.publish("-2,-2,4,4,0.15" if n % 2 else "")
        profile.publish(",rpp" if n % 2 else ",mppi")
        rospy.sleep(.015 + .045*(n % 5))
        third.send_goal(make_goal(6))
        expected.extend([a.id, b.id, goal_id(third).id])
        if not preempted(second):
            check("B preempted", False, str(n))
            return
        cancel_pub.publish(a)
        publish_map(width=208, publisher=map_pub)
        cancel_pub.publish(b)
        check("C owns rotation after delayed cancels", wait_until(
            lambda: active(third) and both_moving() and last_cmd["angular"] > .05), str(n))
        third.cancel_goal()
        check("C preempted", preempted(third), str(n))
        rospy.sleep(.12)
        check("stopped after C", native_cmd[0] == (0., 0.) and
              last_cmd["linear"] == last_cmd["angular"] == 0, str(n))
        if failures:
            return
    rospy.sleep(.4)
    check("exactly one result per id", sorted(results) == sorted(expected),
          "received=%d expected=%d" % (len(results), len(expected)))
    check("no mixed coverage map", not malformed and widths == {200, 208},
          "widths=%s" % sorted(widths))



def pickup_test(client, mode):
    import json
    from rosiwit_navigation_ros1.msg import CoveragePermit, KinematicRequest
    request = [None]
    phases = []
    runout_start = [None]
    plans = []
    unsafe_work = []

    def on_status(msg):
        status = json.loads(msg.data)
        if status.get("route_candidates", 0) > 0:
            plans.append(status)
    permission = rospy.Publisher("/navtest/nav/coverage_permit", CoveragePermit, queue_size=1)

    def on_request(msg):
        if not phases or phases[-1] != msg.phase:
            phases.append(msg.phase)
            print("process", msg.phase, msg.pending, msg.reason)
            if msg.phase == "WORK" and abs(last_cmd["angular"]) > .1 and abs(last_cmd["linear"]) < .01:
                unsafe_work.append(last_cmd["angular"])
        if msg.phase == "DRAIN" and runout_start[0] is None:
            runout_start[0] = base_position[0]
            if mode == "obstacle":
                pickup_obstacle.set()
        request[0] = msg

    listener = rospy.Subscriber("/navtest/nav/kinematic_request", KinematicRequest, on_request)
    status_listener = rospy.Subscriber("/navtest/clean_part_status", String, on_status)
    rospy.sleep(.6)
    if mode == "follow":
        client.send_goal(make_goal(3, [(i*.1,0.,0.) for i in range(26)]))
    else:
        client.send_goal(make_goal(20, [(-1.,-.5,0.),(4.,-.5,0.),(4.,1.5,0.),(-1.,1.5,0.)]))
    deadline = time.time()+(85. if mode == "rows" else 55.)
    while time.time()<deadline and client.get_state() in (0,1):
        msg = request[0]
        if msg is not None:
            permit = CoveragePermit()
            permit.header.frame_id = "base_footprint"
            permit.header.stamp = rospy.Time.now()
            permit.valid = True
            permit.primary_pass = permit.wet_pass = msg.primary_requested
            permit.recovery_pass = msg.secondary_requested
            if msg.phase == "DRAIN" and mode == "stale":
                # Drop the business heartbeat during a real pending sweep.
                rospy.sleep(.05)
                continue
            if msg.phase == "DRAIN" and mode == "blocked":
                # Do not acknowledge a shutoff that has not occurred.
                permit.primary_pass = permit.wet_pass = True
            permission.publish(permit)
        rospy.sleep(.05)
    if client.get_state() not in (0,1):
        client.wait_for_result(rospy.Duration(1.))
    result = client.get_result()
    if result is None:
        client.cancel_goal()
        client.wait_for_result(rospy.Duration(2.))
    code = None if result is None else result.tracking_path_result
    if mode == "invalid":
        check("uncalibrated plugin rejects cleaning", code is not None and code < 0 and not phases, str(code))
    elif mode == "follow":
        wait_until(lambda: "IDLE" in phases, timeout=1.)
        check("fixed route shuts off before endpoint",
              "WORK" in phases and "TRANSIT" in phases[phases.index("WORK")+1:]
              and "DRAIN" not in phases, str(phases))
        check("respects endpoint and collects before success", code == 1
              and request[0] is not None and request[0].pending == 0
              and 2.30 < base_position[0][0] <= 2.55, str((code,base_position[0])))
    else:
        if rospy.get_param("/navtest/navtest/coverage_cleaning_routes", False):
            check("planner evaluates collectible work", bool(plans)
                  and plans[0]["planned_new_m2"] > 0 and plans[0]["planned_starts"] > 0,
                  str([(p["route_variant"],p["route_candidates"]) for p in plans[:1]]))
        if mode == "rows":
            check("resumes brushing on next row", phases.count("WORK") >= 2
                  and "TRANSIT" in phases[phases.index("WORK")+1:], str(phases))
        check("no early brush request during pivot", not unsafe_work, str(unsafe_work))
        check("automatically requested runout", "WORK" in phases and "DRAIN" in phases, str(phases))
        origin = runout_start[0] or base_position[0]
        distance = math.hypot(base_position[0][0]-origin[0],base_position[0][1]-origin[1])
        if mode in ("blocked", "obstacle", "stale"):
            check("no runout on missing shutoff or blocked path", distance < .09 and code == -16, str((distance,code)))
        else:
            check("runout covers trailing brush edge", .85 <= distance < 1.2, str(distance))
            check("coverage succeeds after collection", code == 1 and request[0] is not None
                  and request[0].pending == 0, str(code))
    rospy.sleep(.25)
    check("both output topics stopped", native_cmd[0] == (0.,0.) and
          last_cmd["linear"] == last_cmd["angular"] == 0.)
    # Keep the ROS connection alive until rospy shuts down its reader.
    return 1 if failures else 0


def confined_test(client):
    if confined != "aisle":
        freeze_pose.set()
    rospy.sleep(.6)
    target = (-2.4, 0., math.pi) if confined == "turn" else (2., 0., 0.)
    client.send_goal(make_goal(1, [target]))
    if confined == "blocked":
        result = wait_result(client, 12.)
        check("immobile task reports bounded failure", result is not None and
              result.tracking_path_result == -16)
    elif confined == "turn":
        rospy.sleep(2.5)
        freeze_pose.clear()
        check("begins checked retreat", wait_until(lambda: base_position[0][0] < -.22, 6.))
        rear_obstacle.set()
        rospy.sleep(.45)
        check("new rear obstacle stops both outputs", native_cmd[0] == (0.,0.) and
              last_cmd["linear"] == last_cmd["angular"] == 0.)
        rear_obstacle.clear()
        check("exits blind end in reverse", wait_until(lambda: base_position[0][0] < -.65, 12.),
              str(base_position[0]))
        check("rotates in turning bay", wait_until(lambda: abs(base_heading[0]) > 2.9, 13.),
              str(base_heading[0]))
        check("resumes original goal forward", wait_until(lambda: last_cmd["linear"] > .04
              and base_position[0][0] < -1.08, 8.), str(base_position[0]))
    else:
        check("crosses narrow aisle", wait_until(lambda: base_position[0][0] > 1.25, 16.),
              str(base_position[0]))
        check("keeps center and passage speed", abs(base_position[0][1]) < .04 and
              0. < last_cmd["linear"] <= .19, str(last_cmd))
    if client.get_state() in (actionlib.GoalStatus.ACTIVE, actionlib.GoalStatus.PENDING):
        client.cancel_goal()
        client.wait_for_result(rospy.Duration(3.))
    rospy.sleep(.3)
    check("both outputs stopped", native_cmd[0] == (0.,0.) and
          last_cmd["linear"] == last_cmd["angular"] == 0.)
    return 1 if failures else 0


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
    if os.environ.get("NAV_TEST_PICKUP"):
        return pickup_test(client, os.environ["NAV_TEST_PICKUP"])
    if confined:
        return confined_test(client)
    if os.environ.get("NAV_TEST_DISK") == "1":
        disk_stall(client)
        if failures:
            return 1
        rospy.sleep(.3)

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

    # Previous attempt's contact must not complete a new docking goal.
    chassis = rospy.Publisher("/navtest/chassis_info", ChassisInfo, queue_size=1)
    check("dock feedback connected", wait_until(lambda: chassis.get_num_connections() > 0))
    contact = ChassisInfo()
    contact.dock = True
    chassis.publish(contact)
    rospy.sleep(.25)
    client.send_goal(make_goal(10, [(1., 0., 0.)]))
    rospy.sleep(.45)
    check("pre-goal dock contact ignored", client.get_state() == actionlib.GoalStatus.ACTIVE
          and native_cmd[0] == (0., 0.) and last_cmd["linear"] == last_cmd["angular"] == 0.)
    chassis.publish(contact)
    result = wait_result(client, 2.)
    check("fresh dock contact completes goal", result is not None and result.tracking_path_result == 1)
    if os.environ.get("NAV_TEST_DOCK") == "1":
        dock_panel.set()
        client.send_goal(make_goal(10, [(1.40, 0., 0.)]))
        rospy.sleep(.5)
        check("panel alone cannot start approach", client.get_state() == actionlib.GoalStatus.ACTIVE
              and native_cmd[0] == (0., 0.) and last_cmd["linear"] == last_cmd["angular"] == 0.)
        contact.dock = False
        chassis.publish(contact)
        check("fresh off-dock feedback enables approach",
              wait_until(lambda: last_cmd["linear"] > .02, timeout=1.))
        rospy.sleep(rospy.get_param("/navtest/navtest/dock_contact_timeout") + .4)
        check("contact timeout stops both outputs despite visible panel",
              client.get_state() == actionlib.GoalStatus.ACTIVE and native_cmd[0] == (0., 0.)
              and last_cmd["linear"] == last_cmd["angular"] == 0.)
        contact.dock = True
        chassis.publish(contact)
        result = wait_result(client, 2.)
        check("contact after dropout completes goal", result is not None and result.tracking_path_result == 1)
        dock_panel.clear()
        rospy.sleep(.5)
    chassis.unregister()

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
        timeout = rospy.get_param("/navtest/navtest/velocity_timeout")
        client.send_goal(make_goal(6))
        check("moving before clock pause", wait_until(lambda: both_moving() and last_cmd["angular"]>.05)
              and client.get_state() == actionlib.GoalStatus.ACTIVE)
        pause = elapsed()
        clock.clear()
        try:
            # ROS timers and synthetic sensors stop. The independent watchdog
            # must still send a fresh zero to both publishers on wall time.
            time.sleep(timeout+.25)
            check_stop("watchdog stops with frozen ROS time", pause, timeout)
            client.cancel_goal()
            time.sleep(.15)
        finally:
            clock.set()
        rospy.sleep(.3)
        check("cancel while frozen", client.get_state() == actionlib.GoalStatus.PREEMPTED)
        check_stop("no resurrection on clock resume", pause, timeout)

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
        publish_map(x+.39, publisher=map_pub)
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
        publish_map(publisher=map_pub)
        rospy.sleep(.3)

    # Continue publishing odometry, scan and TF. Only the localization source
    # expires, with the last report eligible for the INIT/no-score exception.
    if (rospy.get_param("/navtest/navtest/require_localization_source", True)
            and rospy.get_param("/navtest/navtest/localization_init_policy", 1) == 1
            and rospy.get_param("/navtest/navtest/localization_no_score_policy", 1) == 1):
        slam_recovering.set()
        rospy.sleep(.3)
        client.send_goal(make_goal(6))
        check("turning with fresh recovering status", wait_until(both_moving))
        slam_paused.set()
        try:
            rospy.sleep(rospy.get_param("/navtest/navtest/slam_info_timeout", 2.) + .4)
            check("expired recovering status holds both outputs",
                  client.get_state() == actionlib.GoalStatus.ACTIVE and
                  native_cmd[0] == (0.,0.) and last_cmd["linear"] == last_cmd["angular"] == 0)
        finally:
            slam_recovering.clear()
            slam_paused.clear()
        check("fresh status resumes task", wait_until(both_moving))
        map_name[0] = "floor_after_turn"
        result = wait_result(client, 3.)
        check("map switch terminates old motion", result is not None and
              result.tracking_path_result == -1 and wait_until(lambda:
              native_cmd[0] == (0.,0.) and last_cmd["linear"] == last_cmd["angular"] == 0))
        rospy.sleep(.2)

    if os.environ.get("NAV_TEST_STALLS") == "1" and not failures:
        inject_stalls(client, second)
    rounds = int(os.environ.get("NAV_TEST_ROUNDS", "0"))
    if rounds > 0 and not failures:
        stress(rounds, client, second, cancel_pub, map_pub)

    print("")
    if failures:
        print("FAILED: %d 项 -> %s" % (len(failures), ", ".join(failures)))
        return 1
    print("ALL PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
