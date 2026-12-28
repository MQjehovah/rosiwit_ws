#!/usr/bin/env python
from __future__ import print_function
import math
import os
import sys
import time
import rospy, tf
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

if not __debug__ or os.environ.get('NAV_SMOKE_MASTER') != os.environ.get('ROS_MASTER_URI') or \
        not os.environ.get('ROS_MASTER_URI', '').startswith('http://127.0.0.1:') or \
        os.environ.get('ROS_IP') != '127.0.0.1':
    raise SystemExit('Run via motion_guard_smoke.sh on its private ROS master')
rospy.init_node('isolated_test')
scan = rospy.Publisher('/test_scan', LaserScan, queue_size=1)
odom = rospy.Publisher('/test_odom', Odometry, queue_size=1)
world = rospy.Publisher('/test_map', OccupancyGrid, queue_size=1, latch=True)
goal = rospy.Publisher('/test_goal', PoseStamped, queue_size=1)
events, cmds = [], []
rospy.Subscriber('/goal_status', String, lambda m: events.append(m.data))
rospy.Subscriber('/test_vel', Twist, lambda m: cmds.append((time.time(),m.linear.x,m.angular.z)))
tfb = tf.TransformBroadcaster()
g = OccupancyGrid()
g.header.frame_id = 'map'
g.info.resolution = .05
g.info.width = g.info.height = 400
g.info.origin.position.x = g.info.origin.position.y = -10
g.info.origin.orientation.w = 1.
g.data = [0]*160000
g.header.stamp = rospy.Time.now()
world.publish(g)
s = LaserScan()
s.header.frame_id = 'base_footprint'
s.angle_min, s.angle_max, s.angle_increment = -2., 2., .005
s.range_min, s.range_max = .03, 10.
s.ranges = [4.]*801
o = Odometry()
o.header.frame_id = 'odom'
o.child_frame_id = 'base_footprint'
x,y,a = -3.4249,-3.1628,-.626


def step(duration, move):
    global x,y,a
    t = time.time()
    until = t + duration
    while t < until:
        now = rospy.Time.now()
        dt = time.time()-t
        t = time.time()
        v,w = cmds[-1][1:] if move and cmds and t-cmds[-1][0]<.25 else (0.,0.)
        x += dt*v*math.cos(a+.5*dt*w)
        y += dt*v*math.sin(a+.5*dt*w)
        a += dt*w
        tfb.sendTransform((x,y,0.),tf.transformations.quaternion_from_euler(0.,0.,a),now,'base_footprint','map')
        o.header.stamp = s.header.stamp = now
        o.twist.twist.linear.x, o.twist.twist.angular.z = v,w
        o.pose.pose.orientation.w = math.cos(a*.5)
        o.pose.pose.orientation.z = math.sin(a*.5)
        odom.publish(o)
        scan.publish(s)
        time.sleep(.02)


def send(gx,gy,ga):
    del events[:]
    del cmds[:]
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = rospy.Time.now()
    p.pose.position.x,p.pose.position.y = gx,gy
    p.pose.orientation.w,p.pose.orientation.z = math.cos(.5*ga),math.sin(.5*ga)
    goal.publish(p)


if '--straight' in sys.argv:
    # Exercise real Hybrid A* start markers and periodic replans on a private ROS master.
    x, y, a = -4., 0., 0.
    s.ranges = [float('inf')]*801
    s.ranges[86] = s.ranges[714] = 3.5  # finite returns outside the driving corridor
    starts = []
    rospy.Subscriber('/global_path', Path,
                     lambda path: starts.append(path.poses[0].pose.position.x) if path.poses else None)
    step(2., False)
    assert goal.get_num_connections()
    send(4., 0., 0.)
    cruise = []
    for _ in range(250):
        step(.095, True)
        if -2.5 <= x <= 2.5 and cmds:
            cruise.append((cmds[-1][1], abs(cmds[-1][2]), abs(y)))
        if 'SUCCEEDED' in events:
            break
    print('straight', events[-4:], 'pose', x, y, a, 'plan starts', starts[-8:])
    assert len(cruise) >= 45 and len(set(round(p, 1) for p in starts)) >= 3
    low = min(c[0] for c in cruise)
    peak = max(c[1] for c in cruise)
    error = max(c[2] for c in cruise)
    print('cruise min v', low, 'peak abs w', peak, 'max lateral error', error)
    assert low > .72 and peak < .03 and error < .02
    assert 'SUCCEEDED' in events and math.hypot(x-4., y) < .1
    sys.exit(0)


# No odometry response to a nonzero command must terminate this task.
step(2.,False)
assert goal.get_num_connections()
send(x+1.2*math.cos(a),y+1.2*math.sin(a),a)
step(2.8,False)
print('stalled',events[-6:],len(cmds),cmds[-3:])
assert 'FAILED_MOTION_BLOCKED' in events
moving = [c for c in cmds if abs(c[1])>.001 or abs(c[2])>.001]
assert moving and moving[-1][0]-moving[0][0] < 1.25 and cmds[-1][1:] == (0.,0.)

# Original short path with a goal behind the forward-only base.
send(-3.4919,-3.0005,-1.486)
step(16.,True)
print('short',events[-6:],len(cmds),x,y,a,'distance',math.hypot(x+3.4919,y+3.0005))
assert 'SUCCEEDED' in events
assert math.hypot(x+3.4919,y+3.0005)<.1 and min(c[1] for c in cmds)>=-1e-6

assert abs(math.atan2(math.sin(a+1.486),math.cos(a+1.486))) < .06
send(x+1.2*math.cos(a),y+1.2*math.sin(a),a)
step(1.3,True)
assert cmds and max(c[1] for c in cmds)>.01
# A single isolated beam must reach the safety layer.  A safety stop timeout
# must run reverse recovery (linear.x < 0), not fail the task; after the
# obstacle clears the same task resumes and succeeds.
s.ranges[400] = .70
started = time.time()
step(6.0,True)
after = [c for c in cmds if c[0]>started+.3]
print('near obstacle',events[-6:],len(after),cmds[-2:])
assert 'FAILED_SAFETY_STOP' not in events
reverse_cmds = [c for c in cmds if c[0]>started+.3 and c[1] < -0.01]
print('reverse recovery cmds',len(reverse_cmds))
assert reverse_cmds
s.ranges[400] = 4.0
resumed = time.time()
step(12.,True)
resumed_cmds = [c for c in cmds if c[0]>resumed+.1 and (abs(c[1])>.01 or abs(c[2])>.01)]
print('resumed',events[-6:],len(resumed_cmds),cmds[-2:])
assert resumed_cmds
assert 'SUCCEEDED' in events
