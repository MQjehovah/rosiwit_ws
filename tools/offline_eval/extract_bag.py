#!/usr/bin/env python
# Extract /lio_odom to TUM, report global map size and path stats from a recorded bag.
# Usage: python extract_bag.py <recorded.bag> <out_prefix>
import sys
import math
import rosbag

bag_path, prefix = sys.argv[1], sys.argv[2]
tum = []
odom_topics = 0
map_pts = -1
map_msgs = 0
map_frame = ''
path_poses = -1
for topic, msg, t in rosbag.Bag(bag_path).read_messages():
    if topic == '/lio_odom':
        odom_topics += 1
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        st = msg.header.stamp.to_sec()
        if st <= 0:
            st = t.to_sec()
        tum.append((st, p.x, p.y, p.z, q.x, q.y, q.z, q.w))
    elif topic == '/global_map':
        map_msgs += 1
        map_pts = msg.width * msg.height
        map_frame = msg.header.frame_id
    elif topic == '/mapping_path':
        path_poses = len(msg.poses)

with open(prefix + '_tum.txt', 'w') as f:
    for row in tum:
        f.write(' '.join('%.9f' % v for v in row) + '\n')

def dist(a, b):
    return math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(3)))

path_len = 0.0
for i in range(1, len(tum)):
    path_len += dist(tum[i][1:4], tum[i - 1][1:4])
zs = [r[3] for r in tum]
xs = [r[1] for r in tum]
ys = [r[2] for r in tum]

print('odom_msgs=%d map_msgs=%d map_points=%d map_frame=%s path_poses=%d' %
      (odom_topics, map_msgs, map_pts, map_frame, path_poses))
if tum:
    print('t=[%.3f, %.3f] path_len=%.2fm x=[%.2f, %.2f] y=[%.2f, %.2f] z=[%.2f, %.2f]' %
          (tum[0][0], tum[-1][0], path_len, min(xs), max(xs), min(ys), max(ys),
           min(zs), max(zs)))
    print('first=(%.3f,%.3f,%.3f) last=(%.3f,%.3f,%.3f)' %
          (tum[0][1], tum[0][2], tum[0][3], tum[-1][1], tum[-1][2], tum[-1][3]))
