# Top-view Fisheye Auxiliary VO (M1) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add a ROS-free MEI ceiling-plane projection core and a ROS1 fisheye planar VO node that publishes guarded relative odometry on `/slam/vo_odom` for existing localization fusion.

**Architecture:** Reuse the existing ground-plane planar VO pattern: `planar_vo.py` provides pure projection/RANSAC/compose helpers; `vo_fisheye_node.py` handles ROS topics, image tracking, quality gates, covariance and reanchor; existing localization fuses `/slam/vo_odom` through the unchanged `onRelative` path.

**Tech Stack:** Python 2.7-compatible ROS1 nodes, OpenCV 3.2 (device), pure Python stdlib tests, catkin install/launch.

**Spec:** `docs/superpowers/specs/2026-12-30-topview-fisheye-vo-aux-design.md`

## Global Constraints

- Must run on device Python 2.7 + OpenCV 3.2 (no f-strings, no dict unpacking, no Python 3-only syntax).
- Default behavior stays disabled (`use_fisheye_vo: false`, independent of `use_vo_odom`); fisheye VO is auxiliary, never writes maps.
- `vo_fisheye` output uses the existing core relative-observation covariance convention (`c[0],c[7],c[14]` rotation, `c[21],c[28],c[35]` translation).
- No backend/debug_bridge business logic changes in this plan.

## Review Focus

- Bad camera extrinsic/ceiling height must yield zero valid points and no bogus motion rather than accepted garbage.
- Glare/overexposed pixels and black border must not poison feature detection.
- Tracking gaps/reanchors must publish huge covariance so the fusion layer rejects the jump.
- Wrong `camera_info` distortion model/array length must be rejected loudly.
- Monocular ceiling plane cannot recover metric scale without calibrated plane height; no fallback to guessed scale.

---

### Task 1: MEI ceiling-plane projection helpers

**Files:**
- Modify: `ros1_ws/src/rosiwit_slam_ros1/scripts/planar_vo.py`
- Test: `ros1_ws/src/rosiwit_slam_ros1/test/test_planar_vo.py`

**Interfaces:**
- Produces:
  - `mei_unproject_ray(uv, K, xi, dist) -> [x,y,z] normalized ray or None`
  - `mei_project_ray(p_cam, K, xi, dist) -> (u,v) or None`
  - `backproject_mei_to_plane(uvs, K, xi, dist, R_bc, t_bc, plane_z, min_range=0.5, max_range=12.0) -> list of (x,y) or None`
  - `K` is `(fx, fy, cx, cy)`, `dist` is `[k1,k2,p1,p2]`, `R_bc` rows are base <- camera rotation.

- [ ] **Step 1: Write failing MEI projection tests**

Add to `test_planar_vo.py`: center ray recovers point directly above camera; off-center point projects then backprojects to same base xy within 1e-5; ray pointing away from ceiling returns None; out-of-range returns None; invalid distortion returns None.

- [ ] **Step 2: Run tests to verify failure**

Run: `cd ros1_ws/src/rosiwit_slam_ros1/test && python3 -m unittest test_planar_vo -v`
Expected: FAIL with missing `backproject_mei_to_plane` import.

- [ ] **Step 3: Implement MEI helpers**

Port `MeiCameraModel` radial-tangential Newton undistortion (max 50 iterations, residual < 1e-13, reject > 1e-7) and MEI closed-form z to pure Python; project/backproject using the existing `K`, extrinsic, plane-intersection conventions. Enforce finite outputs and `min_range <= distance <= max_range`.

- [ ] **Step 4: Run tests to verify pass**

Run: `cd ros1_ws/src/rosiwit_slam_ros1/test && python3 -m unittest test_planar_vo -v`
Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add ros1_ws/src/rosiwit_slam_ros1/scripts/planar_vo.py ros1_ws/src/rosiwit_slam_ros1/test/test_planar_vo.py
git commit -m "feat(slam): add MEI ceiling-plane projection helpers for fisheye VO"
```

### Task 2: ROS1 fisheye planar VO node and launch

**Files:**
- Create: `ros1_ws/src/rosiwit_slam_ros1/scripts/vo_fisheye_node.py`
- Create: `ros1_ws/src/rosiwit_slam_ros1/launch/vo_fisheye.launch`
- Modify: `ros1_ws/src/rosiwit_slam_ros1/CMakeLists.txt` (install both scripts)
- Modify: `ros1_ws/src/rosiwit_slam_ros1/config/default.yaml` (independent `global.input.use_fisheye_vo` / `fisheye_vo_topic`, default off)
- Modify: `ros1_ws/src/rosiwit_slam_ros1/src/engine/{slam_algorithm.h,config_bridge.cpp}`, `src/interface/{ros1_slam_interface.h,assembly.cpp}` (independent subscription)

**Interfaces:**
- Consumes: Task 1 helpers from `planar_vo.py`; existing `/camera_fisheye/image_raw`, `/camera_fisheye/camera_info`, `/slam/vo_odom`.
- Produces: `vo_fisheye_node.py` ROS node with params `image_topic`, `info_topic`, `out_topic`, `camera_xyz`, `camera_quat_xyzw`, `ceiling_z`, `process_width`, `max_features`, `min_inliers`, `inlier_thresh_m`, `min_range`, `max_range`, `max_speed`, `max_yaw_rate`, `glare_threshold`, `use_glare_mask`, `redetect_interval`.

- [ ] **Step 1: Implement node skeleton and MEI info/validation**

Subscribe to CameraInfo/Image, accept only `omnidir_mei` with `len(D) >= 5`, store `K`, `xi`, `[k1,k2,p1,p2]`, scale `K` to processing width, compute a static valid-circle mask via `backproject_mei_to_plane`, and log/reject invalid config.

- [ ] **Step 2: Implement tracking, RANSAC, quality gates, publish**

Mirror `vo_ground_node.py`: GFTT + glare mask + LK forward-backward check, ceiling-plane P/Q pairs, `fit_rigid_2d_ransac`, speed/yaw gating, cumulative `compose_planar_pose`, reanchor with `1e4` variance, publish `PoseWithCovarianceStamped` in `vo_fisheye` with existing covariance convention and throttled diagnostics.

- [ ] **Step 3: Add launch and install entries**

`vo_fisheye.launch` defaults to `/camera_fisheye/*` and `/slam/vo_odom`, documents required field extrinsic/ceiling height overrides; `CMakeLists.txt` installs `vo_fisheye_node.py` next to `vo_ground_node.py`; config comment documents optional enable path without changing defaults.

- [ ] **Step 4: Run verification**

Run: `python3 -m py_compile .../scripts/vo_fisheye_node.py`; run `python3 -m unittest test_planar_vo -v`; verify launch XML and `git diff --check`. If ROS1 catkin build available, build `rosiwit_slam_ros1_node` / `test_*` impacted targets.
Expected: all pass.

- [ ] **Step 5: Commit**

```bash
git add ros1_ws/src/rosiwit_slam_ros1/scripts/vo_fisheye_node.py ros1_ws/src/rosiwit_slam_ros1/launch/vo_fisheye.launch ros1_ws/src/rosiwit_slam_ros1/CMakeLists.txt ros1_ws/src/rosiwit_slam_ros1/config/default.yaml
git commit -m "feat(slam): add top-view fisheye planar VO auxiliary node"
```

### Task 3: Field calibration/evaluation follow-up

**Files:**
- Update: `docs/superpowers/specs/2026-12-30-topview-fisheye-vo-aux-design.md` (fill measured extrinsic/ceiling_z and results after field run)

- [ ] **Step 1:** Deploy/run camera node + `vo_fisheye_node.py` read-only during a controlled drive after confirming extrinsic/ceiling height; record bag with `/camera_fisheye/image_compressed`, `camera_info`, lidar, IMU, odom, TF.
- [ ] **Step 2:** Compare VO yaw/translation against laser/wheel on straight, turn, corridor and elevator scenes; record feature/inlier/RMS/CPU metrics.
- [ ] **Step 3:** Only if metrics pass, enable `use_fisheye_vo` (and optional `motion_quality.ground_vo`) on a replay/bench; otherwise tune thresholds or stop at observation-only.
