// /nav/debug/state 解析 (src/ros/navDebug.ts) 的单元测试。
import { parseNavDebug } from './navDebug.mjs'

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

const full = JSON.stringify({
  version: 1,
  stamp: 1798280000.123,
  frame: 'map',
  state: 'NAVIGATING',
  goal_status: 'EXECUTING',
  navigating: true,
  planning: false,
  paused: false,
  task_active: true,
  recovery: { stage: 0, attempts: 1, replan_count: 3, replan_fail: 1 },
  pose: { valid: true, x: 61.5, y: 46.5, yaw: -1.57 },
  goal: { valid: true, x: 50.5, y: 31.5, yaw: 0.25 },
  velocity: { cmd_v: 0.6, cmd_w: -0.1, input_zero: false, v: 0.58, w: -0.09 },
  planner: {
    name: 'hybrid_astar',
    profile: 'clean',
    controller: 'mppi',
    path_controller: 'rpp',
    coverage_controller: 'pure_pursuit',
    plan_ms: 12.5,
    path_points: 240,
    path_turn_deg: 42.5,
    fallback: false,
    plan_truncated: false,
    goal_tolerance: 0.5,
    robot_radius: 0.262,
    inflation_radius: 0.32,
    footprint_aware: true,
  },
  localization: {
    health: 'READY',
    health_id: 0,
    scale: 1.0,
    matching: 0.93,
    degrade_matching: 0.65,
    loc_status: 0,
    slam_mode: 1,
    source_age: 0.12,
  },
  path: [
    [61.5, 46.5, -1.57],
    [60.0, 44.0, -1.2],
    [50.5, 31.5, 0.25],
  ],
  footprint: [
    [-0.262, -0.338],
    [0.644, -0.338],
    [0.644, 0.338],
    [-0.262, 0.338],
  ],
  safety: {
    enabled: true,
    state: 'STOP',
    scale: 0,
    hard_stop: true,
    stop_count: 33,
    slow_count: 47,
    point_count: 674,
    threshold: 4,
    slowdown_enabled: true,
    dynamic: true,
    geometry_kind: 'dynamic_polygon',
    stop_polygon: [
      [55.6, 46.9],
      [56.3, 46.9],
      [56.3, 48.3],
      [55.6, 48.3],
    ],
    slow_polygon: [
      [55.5, 46.4],
      [56.4, 46.4],
      [56.4, 48.3],
      [55.5, 48.3],
    ],
  },
  coverage: {
    active: true,
    state: 'COVERING',
    partial: false,
    completion_reason: '',
    ready: true,
    rate: 0.42,
    total: 1000,
    covered: 420,
    uncovered: 500,
    blocked: 50,
    obstacle: 30,
    unknown: 0,
    dynamic_cells: 2,
    sweep_width: 0.5,
    tool_offset_x: 0.1,
    tool_offset_y: -0.05,
    tool_width: 0.5,
  },
  edge: {
    enabled: true,
    active: true,
    side: -1,
    tracking: true,
    lost: false,
    gap: 0.052,
    confidence: 0.88,
    reason: 'ok',
  },
})

const p = parseNavDebug(full)
assert(!!p, '完整 JSON 能解析')
assert(p.state === 'NAVIGATING', 'state')
assert(p.goalStatus === 'EXECUTING', 'goal_status snake -> camel')
assert(p.pose.valid && near(p.pose.x, 61.5) && near(p.pose.yaw, -1.57), 'pose')
assert(p.goal.valid && near(p.goal.x, 50.5), 'goal')
assert(p.velocity.cmdV === 0.6 && p.velocity.v === 0.58 && p.velocity.inputZero === false, 'velocity')
assert(p.planner.name === 'hybrid_astar' && p.planner.pathController === 'rpp', 'planner names')
assert(p.planner.footprintAware && p.planner.planMs === 12.5, 'planner flags')
assert(p.localization.health === 'READY' && near(p.localization.matching, 0.93), 'localization')
assert(p.path.length === 3 && p.path[1].yaw === -1.2, 'path poses')
assert(p.footprint.length === 4 && near(p.footprint[1].x, 0.644), 'footprint polygon')
assert(p.safety.state === 'STOP' && p.safety.hardStop, 'safety state')
assert(p.safety.stopCount === 33 && p.safety.slowCount === 47 && p.safety.threshold === 4, 'safety counts')
assert(p.safety.stopPolygon.length === 4 && p.safety.slowPolygon.length === 4, 'safety polygons')
assert(p.coverage.active && p.coverage.rate === 0.42 && p.coverage.toolOffsetX === 0.1, 'coverage')
assert(p.edge.enabled && p.edge.side === -1 && near(p.edge.gap, 0.052), 'edge')

// 缺失字段 / 类型错误：安全默认值，不把缺的数值当 0
const minimal = parseNavDebug(JSON.stringify({ state: 'IDLE' }))
assert(!!minimal, '最小 state JSON 能解析')
assert(minimal.pose.x === null && minimal.goal.x === null, '缺失坐标 -> null')
assert(minimal.path.length === 0 && minimal.footprint.length === 0, '缺失几何 -> 空数组')
assert(minimal.safety.state === 'PASS' && minimal.safety.scale === null, '缺失 safety -> 默认')
assert(minimal.planner.pathPoints === null, '缺失数值 -> null')
assert(minimal.localization.health === 'UNKNOWN', '缺失定位 -> UNKNOWN')

// 非有限 / 非对象 / 非导航 JSON
assert(parseNavDebug('') === null, '空字符串 -> null')
assert(parseNavDebug('not json') === null, '坏 JSON -> null')
assert(parseNavDebug('[1,2,3]') === null, '数组 -> null')
assert(parseNavDebug(JSON.stringify({ hello: 'world' })) === null, '无导航字段 -> null')

const malformed = parseNavDebug(
  JSON.stringify({
    state: 'IDLE',
    pose: { valid: true, x: 'NaN', y: 1e999 },
    path: [[1, 2], [3, 'x'], { x: 4, y: 5, yaw: '0.5' }],
    safety: { state: 'PASS', stop_polygon: [[1, 2], ['bad', 3], [4, 5]] },
    planner: { fallback: 1 },
  }),
)
assert(malformed.pose.x === null && malformed.pose.y === null, '非有限数值 -> null')
assert(malformed.path.length === 2 && malformed.path[1].yaw === 0.5, '坏路径点被丢弃')
assert(malformed.safety.stopPolygon.length === 2, '坏多边点被丢弃')
assert(malformed.planner.fallback === true, '数字布尔兼容')
