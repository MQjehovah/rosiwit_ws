# Top-view Fisheye VSLAM Sidecar (M2a) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add a ROS-free visual keyframe feature map, 3DoF visual pose graph, and ROS1 loop/relocalization candidate publisher to the existing top-view fisheye VO sidecar, in observation-only mode.

**Architecture:** Keep M1's frame-to-frame ceiling-plane VO intact. Add `fisheye_feature_map.py` for keyframe storage, injected descriptor matching, planar RANSAC verification, ambiguity filtering and candidate records; `fisheye_pose_graph.py` for internal 3DoF pose-graph optimization; extend `vo_fisheye_node.py` to extract ORB keyframes, search loop/relocalization candidates and publish them. No core consumption or map writing in this plan.

**Tech Stack:** Python 2.7-compatible ROS1 node (Python 3 for host tests), OpenCV 3.2 on device, pure Python ROS-free modules, catkin message generation for ROS1 msg.

**Spec:** `docs/superpowers/specs/2026-12-30-topview-fisheye-vslam-sidecar-design.md` (this plan covers only M2a; M2b/M2c get separate plans after field data)

## Global Constraints

- All device Python code must run on Python 2.7 + OpenCV 3.2 (no f-strings, no dict unpacking in calls, no type hints, no Python 3-only syntax).
- `fisheye_feature_map.py` and `fisheye_pose_graph.py` must be ROS-free and importable under Python 2.7 and Python 3.
- Visual sidecar never writes the core global map and never changes main localization code in M2a.
- Existing M1 topics `/slam/fisheye_vo_odom`, `global.input.use_fisheye_vo` and `/slam/vo_odom` semantics must not change.
- Loop candidates skip recent neighboring keyframes; relocalization may search all keyframes.
- Candidate relative pose convention: `T_from_to` maps `to` base coordinates into `from` base (`P_from = R(theta) Q_to + t`), same as `compose_planar_pose`.
- Commit only own paths; commit messages contain no double quotes.

## Review Focus

- Duplicate or collinear ceiling matches must not pass geometric verification even when inlier count is high; spatial spread and RMS gates must reject them.
- Two different historical keyframes matching equally well must be rejected as ambiguous rather than publishing the first/best one.
- A wrong camera extrinsic or ceiling height yielding empty ceiling-plane points must produce no keyframes/candidates, not NaN/zero motion.
- Tracking gaps/reanchors must not trigger a numeric jump disguised as a valid loop candidate; time/quality gates must prevent it.
- Sidecar memory must stay bounded by `max_keyframes`; old keyframes must be pruned without breaking id lookup of remaining keyframes.

---

### Task 1: Keyframe feature map and loop verification core

**Files:**
- Create: `ros1_ws/src/rosiwit_slam_ros1/scripts/fisheye_feature_map.py`
- Test: `ros1_ws/src/rosiwit_slam_ros1/test/test_fisheye_feature_map.py`

**Interfaces:**
- Consumes: `planar_vo.fit_rigid_2d_ransac`, `planar_vo.wrap_pi`.
- Produces:
  - `class Keyframe(object)`: constructor `Keyframe(kf_id, stamp, pose, points_xy, keypoints_uv, descriptors, quality=1.0)` with those attributes.
  - `verify_loop_candidate(kf_from, kf_to, matches, inlier_thresh_m=0.08, iterations=80, min_inliers=20, min_spread_m=0.30, max_rms_m=0.05, seed=0) -> dict`
    - success keys: `ok=True, theta, tx, ty, inliers, rms, spread_m, score, inlier_pairs`
    - failure keys: same keys with `ok=False, reason` in `('too_few_matches', 'ransac_failed', 'low_spread', 'high_rms')` and numeric zero values.
  - `select_unique_candidate(candidates, min_inlier_ratio=1.5) -> dict or None`
  - `class KeyframeMap(object)`: `KeyframeMap(max_keyframes=200)`, methods `add(kf)`, `get(kf_id)`, `__len__()`, `search(kf_to, matcher, search_all=False, neighbor_skip=3, min_score=0.5, **verify_kwargs) -> dict or None`.
    - `matcher(kf_from, kf_to)` returns list of `(i, j)` match index pairs or None/empty.
    - returned candidate: `kind ('loop'|'reloc'), from_id, to_id, from_time, to_time, theta, tx, ty, inliers, score, rms, spread_m`.

- [ ] **Step 1: Write failing tests** in `test_fisheye_feature_map.py` using `unittest` and `from fisheye_feature_map import Keyframe, KeyframeMap, select_unique_candidate, verify_loop_candidate`:
  - synthetic keyframe with ceiling points on a grid, `kf_to` points from exact planar transform `(theta=0.2, tx=0.5, ty=-0.2)` plus one outlier match: verify ok, `inliers == expected_count`, recovered theta/tx/ty within 1e-6, `rms < 1e-6`, `score > 0.5`.
  - < 3 valid matches -> `ok=False`, `reason == 'too_few_matches'`.
  - collinear inlier points along x-axis with `min_spread_m=0.5` -> `ok=False`, `reason == 'low_spread'`.
  - outlier-only geometry / `max_rms_m=0.0001` with noisy matches -> `ok=False`, `reason == 'high_rms'`.
  - `select_unique_candidate`: 40 vs 20 inliers returns best; 40 vs 35 returns None; single candidate returns it.
  - `KeyframeMap.search`: with `neighbor_skip=2`, recent matches are ignored and an older matching keyframe is returned with `kind='loop'`; `search_all=True` returns recent match with `kind='reloc'`.
  - `KeyframeMap(max_keyframes=2)` keeps only last 2 and `get`/`len` reflect pruning.

- [ ] **Step 2: Run tests** `cd ros1_ws/src/rosiwit_slam_ros1/test && python -m unittest test_fisheye_feature_map -v`; expected FAIL with import error.

- [ ] **Step 3: Implement `fisheye_feature_map.py`**
  - Verify indices in range, filter invalid matches, call `fit_rigid_2d_ransac(P, Q, threshold=inlier_thresh_m, iterations=iterations, min_inliers=min_inliers, seed=seed)`.
  - Recompute inliers at final transform; `spread_m` = maximum pairwise distance among inlier `P` points; reject if below `min_spread_m`; reject if `rms > max_rms_m`.
  - `score = (inliers / max(1, len(matches))) * max(0.0, 1.0 - rms / max(1e-9, max_rms_m))`.
  - `select_unique_candidate` sorts by `(inliers, score)` descending; ambiguous when second candidate has `inliers > 0` and `best['inliers'] < min_inlier_ratio * second['inliers']`.
  - `KeyframeMap` keeps insertion-ordered list, prunes oldest beyond `max_keyframes`; `search` considers keyframes before `kf_to` excluding the last `neighbor_skip` unless `search_all`, calls matcher, verifies, filters `score >= min_score`, returns unique candidate decorated with `kind/from_id/to_id/from_time/to_time`.

- [ ] **Step 4: Run host and Python 2 tests**: `python -m unittest test_fisheye_feature_map -v`; then WSL `python2 -m unittest test_fisheye_feature_map -v`; expected PASS both.

- [ ] **Step 5: Commit** `git add ros1_ws/src/rosiwit_slam_ros1/scripts/fisheye_feature_map.py ros1_ws/src/rosiwit_slam_ros1/test/test_fisheye_feature_map.py && git commit -m "feat(slam): add fisheye keyframe feature map and loop verification core"`

---

### Task 2: 3DoF visual pose graph core

**Files:**
- Create: `ros1_ws/src/rosiwit_slam_ros1/scripts/fisheye_pose_graph.py`
- Test: `ros1_ws/src/rosiwit_slam_ros1/test/test_fisheye_pose_graph.py`

**Interfaces:**
- Consumes: `planar_vo.compose_planar_pose`, `planar_vo.wrap_pi`.
- Produces:
  - `class PoseGraph(object)`:
    - `add_node(kf_id, pose)` — raises `ValueError` on duplicate.
    - `add_odom_edge(from_id, to_id, delta, info_xy=1.0, info_yaw=1.0)` — raises `ValueError` if either node missing.
    - `add_loop_edge(from_id, to_id, delta, info_xy=1.0, info_yaw=1.0)` — same validation; stored with `kind='loop'`.
    - `pose(kf_id) -> tuple`
    - `poses() -> dict` copy
    - `optimize(anchor_id=None, iterations=10) -> dict` — anchor defaults to first added node and stays fixed; Gauss-Newton with finite-difference Jacobian + dense linear solve (pure Python, no numpy required). Unknown anchor raises `ValueError`.
  - `delta` is dict with keys `theta, tx, ty`; edge equation `pose_to = compose_planar_pose(pose_from, delta)`.

- [ ] **Step 1: Write failing tests** in `test_fisheye_pose_graph.py`:
  - adding nodes/edges and `pose`, `poses` works; duplicate node and edge to unknown node raise `ValueError`.
  - 4-node chain with known odometry deltas plus one added loop edge with the true loop closure: before optimize loop residual > 0.02, after optimize loop closure position/yaw error < 0.02/0.02rad and anchor pose unchanged.
  - graph with only odom edges already exact stays unchanged within 1e-9 after optimize.
  - degenerate graph with single node optimizes to same pose.

- [ ] **Step 2: Run tests** `python -m unittest test_fisheye_pose_graph -v`; expected FAIL with import error.

- [ ] **Step 3: Implement `fisheye_pose_graph.py`**: store ordered nodes and edges; residual for edge = small transform difference between `compose_planar_pose(pose_from, delta)` and `pose_to` (translation in `to` frame and wrapped yaw), weighted by `info_xy`/`info_yaw`; finite-difference Jacobian over free node variables; solve normal equations with Gaussian elimination; update poses each iteration; return final poses dict.

- [ ] **Step 4: Run host and Python 2 tests**: `python -m unittest test_fisheye_pose_graph -v`; WSL `python2 -m unittest test_fisheye_pose_graph -v`; expected PASS both.

- [ ] **Step 5: Commit** `git add ros1_ws/src/rosiwit_slam_ros1/scripts/fisheye_pose_graph.py ros1_ws/src/rosiwit_slam_ros1/test/test_fisheye_pose_graph.py && git commit -m "feat(slam): add 3DoF visual keyframe pose graph core"`

---

### Task 3: Candidate message and sidecar node integration (observation only)

**Files:**
- Create: `ros1_ws/src/rosiwit_slam_ros1/msg/FisheyeVisualCandidate.msg`
- Modify: `ros1_ws/src/rosiwit_slam_ros1/package.xml`, `ros1_ws/src/rosiwit_slam_ros1/CMakeLists.txt`
- Modify: `ros1_ws/src/rosiwit_slam_ros1/scripts/vo_fisheye_node.py`
- Modify: `ros1_ws/src/rosiwit_slam_ros1/launch/vo_fisheye.launch`

**Interfaces:**
- Consumes: Task 1 `Keyframe`, `KeyframeMap`; Task 2 `PoseGraph`; existing M1 node flow.
- Produces:
  - Ros msg `rosiwit_slam_ros1/FisheyeVisualCandidate` fields as in spec §3.4.
  - Node params (all `~`): existing M1 params plus
    `candidate_topic=/slam/fisheye_candidate`,
    `status_topic=/slam/fisheye_vslam_status`,
    `keyframe_min_trans=0.25`, `keyframe_min_yaw_deg=6.0`, `keyframe_max_interval_s=2.0`,
    `loop_min_inliers=20`, `loop_inlier_thresh_m=0.08`, `loop_max_rms_m=0.05`, `loop_min_spread_m=0.30`,
    `loop_min_score=0.5`, `loop_neighbor_skip=3`, `loop_search_cooldown_s=0.5`,
    `reloc_confirm_count=2`, `max_keyframes=200`, `status_interval_s=1.0`.
  - Publishes on `candidate_topic`; publishes 1Hz JSON on `status_topic`.

- [ ] **Step 1: Add message and catkin build deps.** Create msg; add `<build_depend>message_generation</build_depend>`, `<exec_depend>message_runtime</exec_depend>` in package.xml; in CMake add `message_generation` to `find_package`, `add_message_files(FILES FisheyeVisualCandidate.msg)`, `generate_messages(DEPENDENCIES geometry_msgs std_msgs)`, `message_runtime` to `catkin_package(CATKIN_DEPENDS ...)`.
- [ ] **Step 2: Verify message generation.** Run WSL build for `rosiwit_slam_ros1_node` target and confirm generated header `FisheyeVisualCandidate.h` exists under devel include; expected build PASS.
- [ ] **Step 3: Implement node extensions.**
  - In `vo_fisheye_node.py` import `FisheyeVisualCandidate`, `std_msgs.msg.String`, new core modules.
  - Add `_extract_orb_keyframe(gray, stamp, pose)` using `cv2.ORB_create` with existing valid/glare mask, converting `keypoints` to `points_xy` via `backproject_mei_to_plane`; skip keyframe if valid points < `loop_min_inliers`.
  - Create keyframe when `pose` moved beyond `keyframe_min_trans` or yaw beyond `keyframe_min_yaw_deg` or interval beyond `keyframe_max_interval_s`; add to `KeyframeMap`; add VO edge to `PoseGraph`; prune map bounded by `max_keyframes`.
  - Matcher `_match_keyframes(kf_from, kf_to)` uses `cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)` on descriptors and returns index pairs.
  - Loop search on new keyframe, throttled by `loop_search_cooldown_s`; require same `from_id` on 2 consecutive hits before publishing `KIND_LOOP` (same pending-id logic as reloc).
  - On tracking failure/reanchor, extract a temporary current keyframe and call `search_all=True` for reloc; require `reloc_confirm_count` consecutive same `from_id` hits before publishing `KIND_RELOC`.
  - Fill msg: header.stamp from `to_time`, header.frame_id = `from_id`; pose = `(tx, ty, theta)`; covariance diag rotation/translation as spec; `inliers`, `score`, `rms_m`; `from_time`, `to_time`.
  - Publish status JSON with frame/keyframe/candidate counts, reject counters, elapsed ms; never modify core or VO state from candidate results.
- [ ] **Step 4: Update launch** with new defaults and document that candidates are observation-only in M2a.
- [ ] **Step 5: Verify.**
  - `python -m py_compile` and WSL `python2 -m py_compile` for `vo_fisheye_node.py`, `fisheye_feature_map.py`, `fisheye_pose_graph.py`.
  - `python -c "import xml.etree.ElementTree as ET; ET.parse('ros1_ws/src/rosiwit_slam_ros1/launch/vo_fisheye.launch')"`.
  - Host/WSL Python2 unittest `test_fisheye_feature_map`, `test_fisheye_pose_graph`, `test_planar_vo` all PASS.
  - WSL catkin build `rosiwit_slam_ros1_node` PASS.
- [ ] **Step 6: Commit** `git add` the six files and commit `feat(slam): publish top-view fisheye visual loop and reloc candidates`.

---

### Follow-up plans (not part of M2a)

- **M2b:** ROS-free `VisualCandidateValidator` (trajectory consistency + laser verifier callback + rejection reasons), unit tests, ROS1 subscription and observation-mode logging, config switches `use_fisheye_vslam` / `vision.fisheye_vslam`.
- **M2c:** validated loop injection into mapping backend, gated reloc into localization, core-to-sidecar validated loop feedback and pose-graph update, field/bag evaluation thresholds.
