#!/usr/bin/env python
# Fit the dominant plane in the last /global_map message and report its normal vs +z.
import sys
import math
import numpy as np
import rosbag

path = sys.argv[1]
last = None
for topic, msg, t in rosbag.Bag(path).read_messages('/global_map'):
    last = msg
if last is None:
    print('no /global_map')
    sys.exit(1)

# PointCloud2 x,y,z fields; assume float32 packed (msg fields offsets respected).
fields = {f.name: f for f in last.fields}
step = last.point_step
data = last.data
n = last.width * last.height
pts = np.zeros((n, 3), dtype=np.float64)
ox = fields['x'].offset; oy = fields['y'].offset; oz = fields['z'].offset
for i in range(n):
    base = i * step
    pts[i, 0] = np.frombuffer(data, dtype=np.float32, count=1, offset=base + ox)[0]
    pts[i, 1] = np.frombuffer(data, dtype=np.float32, count=1, offset=base + oy)[0]
    pts[i, 2] = np.frombuffer(data, dtype=np.float32, count=1, offset=base + oz)[0]
pts = pts[np.isfinite(pts).all(axis=1)]
print('points=%d frame=%s' % (len(pts), last.header.frame_id))

rng = np.random.RandomState(0)
best = None
thr = 0.08
for it in range(800):
    idx = rng.choice(len(pts), 3, replace=False)
    p0, p1, p2 = pts[idx]
    nrm = np.cross(p1 - p0, p2 - p0)
    ln = np.linalg.norm(nrm)
    if ln < 1e-6:
        continue
    nrm = nrm / ln
    d = -nrm.dot(p0)
    dist = np.abs(pts.dot(nrm) + d)
    cnt = int((dist < thr).sum())
    if best is None or cnt > best[0]:
        best = (cnt, nrm if nrm[2] >= 0 else -nrm, d if nrm[2] >= 0 else -d)
cnt, nrm, d = best
print('dominant plane: inliers=%d (%.1f%%) normal=[%.4f %.4f %.4f] angle_to_z=%.2fdeg' %
      (cnt, 100.0 * cnt / len(pts), nrm[0], nrm[1], nrm[2],
       math.degrees(math.acos(max(-1.0, min(1.0, abs(nrm[2])))))))
