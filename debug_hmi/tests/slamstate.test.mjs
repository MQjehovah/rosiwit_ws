// /slam/debug/state 解析 (src/ros/slamState.ts) 的单元测试。
// 话题是 std_msgs/String, 内容是带格式的 JSON; 结构见
// docs/superpowers/specs/2026-12-06-slam-debug-state-design.md
import { parseSlamState } from './slamState.mjs'

function assert(cond, msg) {
  if (!cond) {
    console.error('FAIL:', msg)
    process.exitCode = 1
  } else {
    console.log('ok  :', msg)
  }
}

function near(a, b, eps = 1e-9) {
  return a === b || Math.abs(a - b) <= eps
}

// ---------------------------------------------------------------- 完整样例

const full = `{
  "stamp": 1796487345.596,
  "mode": "localization",
  "map": "1122地图终版",
  "tracking": {
    "overloaded": false,
    "dropped_frames": 0,
    "backlog": 3,
    "backlog_capacity": 512,
    "backlog_peak": 7,
    "core_lock_wait_ms": 0.4,
    "core_lock_wait_ms_max": 0.2,
    "busy_ms": 18.3,
    "busy_ms_max": 9.1,
    "cpu_ms": 15.2,
    "imu_processed": 200,
    "lidar_processed": 10
  },
  "features": {
    "elevator_2d": "amcl",
    "absolute": true,
    "visual_odom": false
  },
  "config": {
    "factory_defaults": "/opt/ros/melodic/share/rosiwit_slam_ros1/config/default.yaml",
    "site_config_location": "/opt/xzrobot/config/rosiwit_slam",
    "site_state": "applied",
    "site_file": "/opt/xzrobot/config/rosiwit_slam/config.json",
    "overrides_applied": 15,
    "unknown_keys": [],
    "rejected_keys": [
      "localization.corridor.enabled: expected bool, got scalar '1' (factory value kept)"
    ],
    "ignored_files": [],
    "effective_config": "/dev/shm/rosiwit_slam/config.effective.5576.yaml"
  },
  "localization": {
    "status": "LOCALIZED",
    "pose": { "x_m": 1.234, "y_m": -5.678, "z_m": 0.012, "yaw_deg": 91.234 },
    "switches": {
      "session_submap": true,
      "submap_bridge_active": false,
      "self_update": true,
      "self_update_shadow": false,
      "map_maintainer": "overlay",
      "corridor_relock": false,
      "corridor_blocks_map_write": true,
      "corridor_base_only": true,
      "dynamic_removal": false,
      "pose_fusion": "eskf",
      "relocalizer": "fpfh_ransac",
      "absolute": true
    },
    "match": {
      "fitness": 0.934,
      "fitness_base": 0.912,
      "visible_points": 15234,
      "correspondences": 14000,
      "inliers": 13120,
      "static_support": 0.81,
      "degenerate": false,
      "trans_ratio": 0.42,
      "trans_weak_dir": [0.98, -0.2],
      "trans_sigma_axis_m": 0.35,
      "target_source": "joint",
      "target_points": 2598320,
      "session_map_points": 48210
    },
    "corridor": {
      "state": "Corridor",
      "in_long_corridor": true,
      "base_only_target": true,
      "axis_travel_m": 12.3,
      "since_anchor_m": 3.2
    },
    "anchor": { "reanchor_valid": true, "weak_streak": 0, "ok_streak": 34 },
    "fusion": { "accepted": 120, "relative_accepted": 118, "last_chi2": null, "dir_gain_weak": 0.02 },
    "map_update": {
      "events": { "save_requested": 12, "save_ok": 12, "save_failed": 0, "last_save_error": "", "flushed_keyframes": 12 },
      "map_version": { "geometry": 3, "weight": 5, "evidence": 7 }
    },
    "memory": {
      "model": { "points": 2598320, "meta_mb": 12.3, "points_mb": 124.7 },
      "store": { "points": 2598320, "points_mb": 124.7 },
      "maintainer": { "ledger": 1200, "ledger_mb": 3.4 },
      "local_map": {},
      "relocalizer": { "keys": 50000, "desc_mb": 20 }
    }
  },
  "mapping": { "keyframes": 0, "extend_session": false, "diverged": false }
}`

const s = parseSlamState(full)
assert(s !== null, '完整样例能解析')
if (s) {
  assert(near(s.stamp, 1796487345.596), 'stamp')
  assert(s.mode === 'localization', 'mode')
  assert(s.map === '1122地图终版', 'map (中文原样)')

  assert(!!s.tracking, 'tracking 段存在')
  assert(s.tracking && s.tracking.overloaded === false, 'tracking.overloaded')
  assert(s.tracking && s.tracking.droppedFrames === 0 && s.tracking.backlog === 3, 'tracking.droppedFrames/backlog')
  assert(s.tracking && s.tracking.backlogCapacity === 512 && s.tracking.backlogPeak === 7, 'tracking backlogCapacity/backlogPeak')
  assert(s.tracking && near(s.tracking.coreLockWaitMs, 0.4) && near(s.tracking.cpuMs, 15.2), 'tracking 时间字段')
  assert(s.tracking && s.tracking.imuProcessed === 200 && s.tracking.lidarProcessed === 10, 'tracking 处理帧数')

  assert(s.features && s.features.elevator2d === 'amcl' && s.features.absolute === true && s.features.visualOdom === false, 'features')

  assert(!!s.config, 'config 段存在')
  assert(s.config && s.config.siteState === 'applied' && s.config.overridesApplied === 15, 'config siteState/overridesApplied')
  assert(s.config && s.config.rejectedKeys.length === 1 && s.config.rejectedKeys[0].startsWith('localization.corridor.enabled'), 'config rejectedKeys')
  assert(s.config && s.config.unknownKeys.length === 0, 'config unknownKeys 空数组')
  assert(s.config && s.config.effectiveConfig.endsWith('config.effective.5576.yaml'), 'config effectiveConfig')

  const loc = s.localization
  assert(!!loc, 'localization 段存在')
  assert(loc && loc.status === 'LOCALIZED', 'localization.status 用单词')
  assert(loc && near(loc.pose.x, 1.234) && near(loc.pose.y, -5.678) && near(loc.pose.yawDeg, 91.234) && near(loc.pose.z, 0.012), 'pose')
  assert(loc && loc.switches.sessionSubmap === true && loc.switches.submapBridgeActive === false, 'switches 会话子图/桥接')
  assert(loc && loc.switches.selfUpdate === true && loc.switches.selfUpdateShadow === false, 'switches 自更新')
  assert(loc && loc.switches.mapMaintainer === 'overlay' && loc.switches.poseFusion === 'eskf', 'switches 名称')
  assert(loc && loc.switches.corridorRelock === false && loc.switches.dynamicRemoval === false, 'switches bool')
  assert(loc && near(loc.match.fitness, 0.934) && near(loc.match.fitnessBase, 0.912), 'match fitness')
  assert(loc && loc.match.visiblePoints === 15234 && loc.match.inliers === 13120, 'match 计数')
  assert(loc && loc.match.transWeakDir.length === 2 && near(loc.match.transWeakDir[1], -0.2), 'match transWeakDir')
  assert(loc && loc.match.targetSource === 'joint' && loc.match.sessionMapPoints === 48210, 'match target')
  assert(loc && loc.corridor.state === 'Corridor' && loc.corridor.inLongCorridor === true, 'corridor')
  assert(loc && near(loc.corridor.axisTravelM, 12.3), 'corridor axisTravelM')
  assert(loc && loc.anchor.okStreak === 34, 'anchor')
  assert(loc && loc.fusion && loc.fusion.accepted === 120 && loc.fusion.lastChi2 === null, 'fusion (null 保留为 null)')
  assert(loc && loc.mapUpdate.events.saveOk === 12 && loc.mapUpdate.events.saveFailed === 0, 'map_update events')
  assert(loc && loc.mapUpdate.mapVersion.weight === 5, 'map_version')
  assert(loc && near(loc.memory.model.pointsMb, 124.7), 'memory model')
  assert(loc && loc.memory.maintainer && near(loc.memory.maintainer.ledger, 1200), 'memory maintainer 原样键值')
  assert(loc && loc.memory.relocalizer && near(loc.memory.relocalizer.desc_mb, 20), 'memory relocalizer 子系统的键名不转换')
  assert(s.mapping && s.mapping.keyframes === 0 && s.mapping.diverged === false, 'mapping')
}

// ---------------------------------------------------------------- 容忍缺字段

const empty = parseSlamState('{}')
assert(empty !== null, '{} 也能解析 (顶层每个段都是可选的)')
if (empty) {
  assert(empty.tracking === undefined && empty.config === undefined, '没有的段是 undefined')
  assert(empty.localization === undefined, '没有 localization 段')
  assert(empty.mode === '' && empty.map === '' && empty.stamp === null, '缺的顶层标量: 字符串为空串, 数字为 null')
}

// 核心未初始化时: localization 是空对象
const bare = parseSlamState('{"mode":"idle","localization":{},"mapping":{}}')
assert(bare !== null && !!bare.localization && bare.localization.status === '', 'localization: {} -> 默认值')
assert(bare && bare.localization && bare.localization.match.fitness === null, '缺的数值是 null (不是 0, 界面显示为 —)')
assert(bare && bare.mapping && bare.mapping.keyframes === null && bare.mapping.extendSession === false, 'mapping 缺字段')

// 部分字段类型不对: 不能崩, 数值给 null
const broken = parseSlamState('{"localization":{"pose":{"x_m":"abc","y_m":3},"match":{"fitness":"high","trans_weak_dir":"x"}},"mapping":{"keyframes":"many"}}')
assert(broken !== null, '类型不对也不崩')
if (broken && broken.localization) {
  assert(broken.localization.pose.x === null && near(broken.localization.pose.y, 3), '非数值 -> null, 正常的保留')
  assert(broken.localization.match.fitness === null && broken.localization.match.transWeakDir.length === 0, 'match 容错')
  assert(broken.mapping && broken.mapping.keyframes === null, 'mapping.keyframes 非数值 -> null')
}

// 匹配透视扩展字段（协方差/残差/耗时）
{
  const matrix = new Array(36).fill(0)
  matrix[3 * 6 + 3] = 0.04
  matrix[4 * 6 + 4] = 0.09
  matrix[2 * 6 + 2] = 0.0004
  const cov = parseSlamState(
    JSON.stringify({
      localization: {
        match: {
          residual: 0.012,
          rmse: 0.034,
          iterations: 5,
          solver_ms: 18.5,
          eval_ms: 2.5,
          time_limited: true,
          smallest_eig_ratio: 0.02,
          covariance: { matrix, diag: matrix.filter((_, i) => i % 7 === 0), sigma: [0, 0, 0.02, 0.2, 0.3, 0] },
        },
      },
    }),
  )
  const m = cov && cov.localization && cov.localization.match
  assert(m && m.residual === 0.012 && m.iterations === 5 && m.timeLimited === true, 'match 扩展字段')
  assert(m && m.covariance && m.covariance.matrix.length === 36 && m.covariance.sigma[4] === 0.3, 'match 协方差解析')
  const noCov = parseSlamState('{"localization":{"match":{"covariance":{"matrix":[1,2,3]}}}}')
  assert(noCov && noCov.localization && noCov.localization.match.covariance === null, '非法协方差矩阵 -> null')
}

// 多出来的字段忽略
const extra = parseSlamState('{"mode":"mapping","brand_new_field":123,"localization":{"status":"INIT","future":true}}')
assert(extra && extra.mode === 'mapping' && extra.localization.status === 'INIT', '未知字段忽略')

// ---------------------------------------------------------------- 必须拒绝的输入

assert(parseSlamState('not json') === null, '不是 JSON -> null')
assert(parseSlamState('') === null, '空串 -> null')
assert(parseSlamState('[1, 2]') === null, '根不是对象 -> null')
assert(parseSlamState('"localization"') === null, '根是字符串 -> null')
assert(parseSlamState(null) === null && parseSlamState(undefined) === null, 'null/undefined -> null')
assert(parseSlamState(12345) === null, '数字 -> null')

// JSON 里的 NaN 不合法, 但 "fitness": null 合法
assert(parseSlamState('{"localization":{"match":{"fitness":NaN}}}') === null, 'NaN 不是合法 JSON -> null')
