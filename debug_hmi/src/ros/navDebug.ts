// /nav/debug/state 解析 (std_msgs/String, JSON)
//
// 导航节点 2Hz 发布的状态 + 几何快照。HMI 用它做：
//   * 导航状态插件 (Planner/Controller/定位健康/安全监控/覆盖/贴边)
//   * 画布叠加层 (路径、路径 footprint、当前 footprint、STOP/SLOWDOWN 安全区、目标点)
//
// 与 slamState.ts 一样是纯函数、不依赖浏览器，可单测。
// 缺字段 => null / 安全默认值；非有限数值 => null；绝不把缺失当成 0。

export type Num = number | null
export type Raw = Record<string, unknown>

export interface NavPoint {
  x: number
  y: number
}

export interface NavPathPose {
  x: number
  y: number
  yaw: number
}

export interface NavPose {
  valid: boolean
  x: Num
  y: Num
  yaw: Num
}

export interface NavRecovery {
  stage: Num
  attempts: Num
  replanCount: Num
  replanFail: Num
}

export interface NavVelocity {
  cmdV: Num
  cmdW: Num
  inputZero: boolean
  v: Num
  w: Num
}

export interface NavPlanner {
  name: string
  profile: string
  controller: string
  pathController: string
  coverageController: string
  planMs: Num
  pathPoints: Num
  pathTurnDeg: Num
  fallback: boolean
  planTruncated: boolean
  goalTolerance: Num
  robotRadius: Num
  inflationRadius: Num
  footprintAware: boolean
}

export interface NavLocalization {
  health: string
  healthId: Num
  scale: Num
  matching: Num
  degradeMatching: Num
  locStatus: Num
  slamMode: Num
  sourceAge: Num
}

export interface NavSafety {
  enabled: boolean
  state: string
  scale: Num
  hardStop: boolean
  stopCount: Num
  slowCount: Num
  pointCount: Num
  threshold: Num
  slowdownEnabled: boolean
  dynamic: boolean
  geometryKind: string
  stopPolygon: NavPoint[]
  slowPolygon: NavPoint[]
}

export interface NavCoverage {
  active: boolean
  state: string
  partial: boolean
  completionReason: string
  ready: boolean
  rate: Num
  total: Num
  covered: Num
  uncovered: Num
  blocked: Num
  obstacle: Num
  unknown: Num
  dynamicCells: Num
  sweepWidth: Num
  toolOffsetX: Num
  toolOffsetY: Num
  toolWidth: Num
  polygon: NavPoint[]
}

export interface NavEdge {
  enabled: boolean
  active: boolean
  side: Num
  tracking: boolean
  lost: boolean
  gap: Num
  confidence: Num
  reason: string
}

export interface NavDebugState {
  version: Num
  stamp: Num
  frame: string
  state: string
  goalStatus: string
  navigating: boolean
  planning: boolean
  paused: boolean
  taskActive: boolean
  recovery: NavRecovery
  pose: NavPose
  goal: NavPose
  velocity: NavVelocity
  planner: NavPlanner
  localization: NavLocalization
  path: NavPathPose[]
  footprint: NavPoint[]
  safety: NavSafety
  coverage: NavCoverage
  edge: NavEdge
}

function isObj(v: unknown): v is Raw {
  return !!v && typeof v === 'object' && !Array.isArray(v)
}

function num(v: unknown): Num {
  if (typeof v === 'number') return Number.isFinite(v) ? v : null
  if (typeof v === 'string' && v.trim() !== '') {
    const n = Number(v)
    return Number.isFinite(n) ? n : null
  }
  return null
}

function bool(v: unknown, fallback = false): boolean {
  if (typeof v === 'boolean') return v
  if (typeof v === 'number') return v !== 0
  return fallback
}

function str(v: unknown): string {
  return typeof v === 'string' ? v : ''
}

function obj(v: unknown): Raw {
  return isObj(v) ? v : {}
}

function parsePose(v: unknown): NavPose {
  const o = obj(v)
  return {
    valid: bool(o.valid),
    x: num(o.x),
    y: num(o.y),
    yaw: num(o.yaw),
  }
}

function parsePolygon(v: unknown): NavPoint[] {
  if (!Array.isArray(v)) return []
  const out: NavPoint[] = []
  for (const item of v) {
    if (Array.isArray(item) && item.length >= 2) {
      const x = num(item[0])
      const y = num(item[1])
      if (x !== null && y !== null) out.push({ x, y })
    } else if (isObj(item)) {
      const x = num(item.x)
      const y = num(item.y)
      if (x !== null && y !== null) out.push({ x, y })
    }
  }
  return out
}

function parsePath(v: unknown): NavPathPose[] {
  if (!Array.isArray(v)) return []
  const out: NavPathPose[] = []
  for (const item of v) {
    let x: Num = null
    let y: Num = null
    let yaw: Num = null
    if (Array.isArray(item) && item.length >= 2) {
      x = num(item[0])
      y = num(item[1])
      yaw = item.length >= 3 ? num(item[2]) : 0
    } else if (isObj(item)) {
      x = num(item.x)
      y = num(item.y)
      yaw = num(item.yaw)
    }
    if (x !== null && y !== null) out.push({ x, y, yaw: yaw ?? 0 })
    if (out.length >= 600) break
  }
  return out
}

export function parseNavDebug(raw: string): NavDebugState | null {
  if (!raw || !raw.trim()) return null
  let root: unknown
  try {
    root = JSON.parse(raw)
  } catch {
    return null
  }
  if (!isObj(root)) return null
  // 至少带一个导航节点特征字段，避免把别的 std_msgs/String 误认成导航状态
  if (!('state' in root) && !('planner' in root) && !('safety' in root) && !('pose' in root)) {
    return null
  }

  const recovery = obj(root.recovery)
  const velocity = obj(root.velocity)
  const planner = obj(root.planner)
  const loc = obj(root.localization)
  const safety = obj(root.safety)
  const cov = obj(root.coverage)
  const edge = obj(root.edge)

  return {
    version: num(root.version),
    stamp: num(root.stamp),
    frame: str(root.frame) || 'map',
    state: str(root.state) || 'IDLE',
    goalStatus: str(root.goal_status),
    navigating: bool(root.navigating),
    planning: bool(root.planning),
    paused: bool(root.paused),
    taskActive: bool(root.task_active),
    recovery: {
      stage: num(recovery.stage),
      attempts: num(recovery.attempts),
      replanCount: num(recovery.replan_count),
      replanFail: num(recovery.replan_fail),
    },
    pose: parsePose(root.pose),
    goal: parsePose(root.goal),
    velocity: {
      cmdV: num(velocity.cmd_v),
      cmdW: num(velocity.cmd_w),
      inputZero: bool(velocity.input_zero, true),
      v: num(velocity.v),
      w: num(velocity.w),
    },
    planner: {
      name: str(planner.name),
      profile: str(planner.profile),
      controller: str(planner.controller),
      pathController: str(planner.path_controller),
      coverageController: str(planner.coverage_controller),
      planMs: num(planner.plan_ms),
      pathPoints: num(planner.path_points),
      pathTurnDeg: num(planner.path_turn_deg),
      fallback: bool(planner.fallback),
      planTruncated: bool(planner.plan_truncated),
      goalTolerance: num(planner.goal_tolerance),
      robotRadius: num(planner.robot_radius),
      inflationRadius: num(planner.inflation_radius),
      footprintAware: bool(planner.footprint_aware),
    },
    localization: {
      health: str(loc.health) || 'UNKNOWN',
      healthId: num(loc.health_id),
      scale: num(loc.scale),
      matching: num(loc.matching),
      degradeMatching: num(loc.degrade_matching),
      locStatus: num(loc.loc_status),
      slamMode: num(loc.slam_mode),
      sourceAge: num(loc.source_age),
    },
    path: parsePath(root.path),
    footprint: parsePolygon(root.footprint),
    safety: {
      enabled: bool(safety.enabled, true),
      state: str(safety.state) || 'PASS',
      scale: num(safety.scale),
      hardStop: bool(safety.hard_stop),
      stopCount: num(safety.stop_count),
      slowCount: num(safety.slow_count),
      pointCount: num(safety.point_count),
      threshold: num(safety.threshold),
      slowdownEnabled: bool(safety.slowdown_enabled, true),
      dynamic: bool(safety.dynamic),
      geometryKind: str(safety.geometry_kind),
      stopPolygon: parsePolygon(safety.stop_polygon),
      slowPolygon: parsePolygon(safety.slow_polygon),
    },
    coverage: {
      active: bool(cov.active),
      state: str(cov.state),
      partial: bool(cov.partial),
      completionReason: str(cov.completion_reason),
      ready: bool(cov.ready),
      rate: num(cov.rate),
      total: num(cov.total),
      covered: num(cov.covered),
      uncovered: num(cov.uncovered),
      blocked: num(cov.blocked),
      obstacle: num(cov.obstacle),
      unknown: num(cov.unknown),
      dynamicCells: num(cov.dynamic_cells),
      sweepWidth: num(cov.sweep_width),
      toolOffsetX: num(cov.tool_offset_x),
      toolOffsetY: num(cov.tool_offset_y),
      toolWidth: num(cov.tool_width),
      polygon: parsePolygon(cov.polygon),
    },
    edge: {
      enabled: bool(edge.enabled),
      active: bool(edge.active),
      side: num(edge.side),
      tracking: bool(edge.tracking),
      lost: bool(edge.lost),
      gap: num(edge.gap),
      confidence: num(edge.confidence),
      reason: str(edge.reason),
    },
  }
}
