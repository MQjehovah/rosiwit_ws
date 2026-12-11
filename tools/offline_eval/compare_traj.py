#!/usr/bin/env python
# Frontend-to-frontend trajectory consistency (no ground truth available).
#
# Input A/B: TUM files (timestamp tx ty tz qx qy qz qw).
# The source /lio_odom topic is a high-rate publisher that repeats the same pose
# several times per lidar frame; rows with the same header stamp are identical.
# We de-duplicate by header stamp before pairing, so each lidar frame counts once.
#
# Usage: python compare_traj.py <a_tum> <b_tum>
import sys
import math
import numpy as np

def load(p):
    rows = np.array([map(float, l.split()) for l in open(p) if l.strip()])
    # one sample per header stamp (first occurrence; duplicates are bit-identical)
    _, idx = np.unique(rows[:, 0], return_index=True)
    uniq = rows[np.sort(idx)]
    print('%s: rows=%d unique_stamps=%d' % (p, len(rows), len(uniq)))
    return uniq

A = load(sys.argv[1])
B = load(sys.argv[2])

# Nearest-time association after de-duplication (same lidar frame stamps).
dt = np.abs(A[:, None, 0] - B[None, :, 0])
idx = dt.argmin(axis=1)
best = dt[np.arange(len(A)), idx]
keep = best < 0.02
A2 = A[keep]
B2 = B[idx[keep]]
print('paired unique stamps=%d/%d (%.1f%%), max_dt=%.6fs' %
      (len(A2), len(A), 100.0 * len(A2) / len(A), best[keep].max() if len(A2) else -1))

def umeyama(src, dst):
    # src,dst: Nx3; rigid R,t (no scale)
    mu_s = src.mean(0)
    mu_d = dst.mean(0)
    S = (src - mu_s).T.dot(dst - mu_d) / len(src)
    U, D, Vt = np.linalg.svd(S)
    R = Vt.T.dot(U.T)
    if np.linalg.det(R) < 0:
        Vt[-1] *= -1
        R = Vt.T.dot(U.T)
    t = mu_d - R.dot(mu_s)
    return R, t

src = A2[:, 1:4]
dst = B2[:, 1:4]
R, t = umeyama(src, dst)
aligned = (R.dot(src.T)).T + t
res = np.linalg.norm(aligned - dst, axis=1)

def quat_to_R(q):
    x, y, z, w = q
    n = math.sqrt(x*x + y*y + z*z + w*w)
    x, y, z, w = x/n, y/n, z/n, w/n
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w),   2*(x*z+y*w)],
        [2*(x*y+z*w),   1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w),   2*(y*z+x*w),   1-2*(x*x+y*y)]])

rot_res = []
for i in range(len(A2)):
    Ra = R.dot(quat_to_R(A2[i, 4:8]))   # apply the same world-frame alignment to A's attitude
    Rb = quat_to_R(B2[i, 4:8])
    Rr = Ra.T.dot(Rb)
    c = max(-1.0, min(1.0, (np.trace(Rr) - 1.0) / 2.0))
    rot_res.append(math.degrees(math.acos(c)))
rot_res = np.array(rot_res)
frame_angle = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))))

print('trans residual after SE(3) alignment: mean=%.3fm median=%.3fm p95=%.3fm max=%.3fm' %
      (res.mean(), np.median(res), np.percentile(res, 95), res.max()))
print('constant frame rotation R: %.2fdeg' % frame_angle)
print('rotation residual after alignment: mean=%.2fdeg p95=%.2fdeg max=%.2fdeg' %
      (rot_res.mean(), np.percentile(rot_res, 95), rot_res.max()))
print('alignment R=\n%s\nt=%s' % (np.array2string(R, precision=4), np.array2string(t, precision=4)))

def path_len(P):
    return float(np.linalg.norm(np.diff(P, axis=0), axis=1).sum())
print('path_len A=%.2fm B=%.2fm' % (path_len(src), path_len(dst)))
print('A span=%s B span=%s' % (np.array2string(src.max(0)-src.min(0), precision=2),
                               np.array2string(dst.max(0)-dst.min(0), precision=2)))
