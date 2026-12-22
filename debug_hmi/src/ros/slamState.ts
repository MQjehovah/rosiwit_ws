// /slam/debug/state 的解析。
//
// 话题是 std_msgs/String, 内容是 SLAM 节点 1Hz 发的带格式 JSON (人可读调试状态), 结构见
// docs/superpowers/specs/2026-12-06-slam-debug-state-design.md。这里把它转成前端的 camelCase 类型:
//   * 缺的段 (tracking / config / localization ...) 是 undefined, 界面按"没有"处理;
//   * 缺的或非有限数值是 null (不是 0 —— 0 是有意义的值), 界面显示成 "—";
//   * 内存归因里各子系统自己的键 (memory.maintainer / local_map / relocalizer) 原样保留。
// 纯函数, 不依赖浏览器, 可单测 (tests/slamstate.test.mjs)。

export type Num = number | null
export type Raw = Record<string, unknown>

export interface SlamStatePose {
  x: Num
  y: Num
  z: Num
  yawDeg: Num
}

export interface SlamStateSwitches {
  sessionSubmap: boolean
  submapBridgeActive: boolean
  selfUpdate: boolean
  selfUpdateShadow: boolean
  mapMaintainer: string
  corridorRelock: boolean
  corridorBlocksMapWrite: boolean
  corridorBaseOnly: boolean
  dynamicRemoval: boolean
  poseFusion: string
  relocalizer: string
  absolute: boolean
}

export interface SlamStateCovariance {
  /** 6x6 row-major, order [roll, pitch, yaw, x, y, z] */
  matrix: number[]
  diag: number[]
  sigma: number[]
}

export interface SlamStateMatch {
  fitness: Num
  fitnessBase: Num
  visiblePoints: Num
  correspondences: Num
  inliers: Num
  staticSupport: Num
  degenerate: boolean
  transRatio: Num
  transWeakDir: number[]
  transSigmaAxisM: Num
  targetSource: string
  targetPoints: Num
  sessionMapPoints: Num
  residual: Num
  rmse: Num
  iterations: Num
  solverMs: Num
  evalMs: Num
  timeLimited: boolean
  smallestEigRatio: Num
  covariance: SlamStateCovariance | null
}

export interface SlamStateCorridor {
  state: string
  inLongCorridor: boolean
  baseOnlyTarget: boolean
  axisTravelM: Num
  sinceAnchorM: Num
}

export interface SlamStateAnchor {
  reanchorValid: boolean
  weakStreak: Num
  okStreak: Num
}

export interface SlamStateFusion {
  accepted: Num
  rejectedChi2: Num
  rejectedInPlace: Num
  relativeAccepted: Num
  relativeReanchored: Num
  relativeRejected: Num
  absoluteUpdates: Num
  axisUpdates: Num
  biasClamped: Num
  lastChi2: Num
  lastRelChi2: Num
  lastAbsGain: Num
  gainTrans: Num
  gainRot: Num
  gainYaw: Num
  appliedTransM: Num
  appliedRotDeg: Num
  lastRelResidualM: Num
  odomWeight: Num
  yawBiasDegPerS: Num
  dirGainWeak: Num
  dirGainStrong: Num
  dirChi2Trans: Num
  shadowTransDiffM: Num
  lastAxisOffsetM: Num
  lastAxisAppliedM: Num
  lastAbsAppliedM: Num
}

export interface SlamStateMapUpdate {
  events: {
    saveRequested: Num
    saveOk: Num
    saveFailed: Num
    lastSaveError: string
    flushedKeyframes: Num
    settledOnLeaving: Num
    settledOnAnchor: Num
    settledOnSessionEnd: Num
    settledOnMapSwitch: Num
    gridOk: Num
    gridFailed: Num
    staleJobs: Num
    mapGenerations: Num
  }
  mapVersion: { geometry: Num; weight: Num; evidence: Num }
}

export interface SlamStateMemory {
  model: { points: Num; metaMb: Num; pointsMb: Num }
  store: { points: Num; pointsMb: Num }
  /** 各子系统自己给的统计, 键名原样 */
  maintainer: Raw
  localMap: Raw
  relocalizer: Raw
}

export interface SlamStateLocalization {
  status: string
  pose: SlamStatePose
  switches: SlamStateSwitches
  match: SlamStateMatch
  corridor: SlamStateCorridor
  anchor: SlamStateAnchor
  fusion: SlamStateFusion
  mapUpdate: SlamStateMapUpdate
  memory: SlamStateMemory
}

export interface SlamStateTracking {
  overloaded: boolean
  droppedFrames: Num
  backlog: Num
  backlogCapacity: Num
  backlogPeak: Num
  coreLockWaitMs: Num
  coreLockWaitMsMax: Num
  busyMs: Num
  busyMsMax: Num
  cpuMs: Num
  imuProcessed: Num
  lidarProcessed: Num
}

export interface SlamStateFeatures {
  elevator2d: string
  absolute: boolean
  visualOdom: boolean
}

export interface SlamStateConfig {
  factoryDefaults: string
  siteConfigLocation: string
  siteState: string
  siteFile: string
  overridesApplied: Num
  unknownKeys: string[]
  rejectedKeys: string[]
  ignoredFiles: string[]
  error: string
  effectiveConfig: string
}

export interface SlamStateMapping {
  keyframes: Num
  extendSession: boolean
  diverged: boolean
}

export interface SlamState {
  stamp: Num
  mode: string
  map: string
  /** 核心给的状态块解析不了时, 节点给的说明 */
  coreError?: string
  tracking?: SlamStateTracking
  features?: SlamStateFeatures
  config?: SlamStateConfig
  localization?: SlamStateLocalization
  mapping?: SlamStateMapping
}

const isObj = (v: unknown): v is Raw => typeof v === 'object' && v !== null && !Array.isArray(v)

/** 有限数值; 其它 (缺失 / null / NaN / 类型不对) 一律 null */
export function num(v: unknown): Num {
  return typeof v === 'number' && Number.isFinite(v) ? v : null
}
export function str(v: unknown): string {
  return typeof v === 'string' ? v : ''
}
export function bool(v: unknown): boolean {
  return v === true
}
function numList(v: unknown): number[] {
  return Array.isArray(v) ? v.filter((x): x is number => typeof x === 'number' && Number.isFinite(x)) : []
}
function strList(v: unknown): string[] {
  return Array.isArray(v) ? v.filter((x): x is string => typeof x === 'string') : []
}
function sub(src: Raw | undefined, key: string): Raw | undefined {
  const v = src?.[key]
  return isObj(v) ? v : undefined
}

function parsePose(s: Raw | undefined): SlamStatePose {
  return { x: num(s?.x_m), y: num(s?.y_m), z: num(s?.z_m), yawDeg: num(s?.yaw_deg) }
}

function parseSwitches(s: Raw | undefined): SlamStateSwitches {
  return {
    sessionSubmap: bool(s?.session_submap),
    submapBridgeActive: bool(s?.submap_bridge_active),
    selfUpdate: bool(s?.self_update),
    selfUpdateShadow: bool(s?.self_update_shadow),
    mapMaintainer: str(s?.map_maintainer),
    corridorRelock: bool(s?.corridor_relock),
    corridorBlocksMapWrite: bool(s?.corridor_blocks_map_write),
    corridorBaseOnly: bool(s?.corridor_base_only),
    dynamicRemoval: bool(s?.dynamic_removal),
    poseFusion: str(s?.pose_fusion),
    relocalizer: str(s?.relocalizer),
    absolute: bool(s?.absolute),
  }
}

function parseCovariance(s: unknown): SlamStateCovariance | null {
  if (!isObj(s)) return null
  const matrix = numList(s.matrix)
  if (matrix.length < 36) return null
  return { matrix, diag: numList(s.diag), sigma: numList(s.sigma) }
}

function parseMatch(s: Raw | undefined): SlamStateMatch {
  return {
    fitness: num(s?.fitness),
    fitnessBase: num(s?.fitness_base),
    visiblePoints: num(s?.visible_points),
    correspondences: num(s?.correspondences),
    inliers: num(s?.inliers),
    staticSupport: num(s?.static_support),
    degenerate: bool(s?.degenerate),
    transRatio: num(s?.trans_ratio),
    transWeakDir: numList(s?.trans_weak_dir),
    transSigmaAxisM: num(s?.trans_sigma_axis_m),
    targetSource: str(s?.target_source),
    targetPoints: num(s?.target_points),
    sessionMapPoints: num(s?.session_map_points),
    residual: num(s?.residual),
    rmse: num(s?.rmse),
    iterations: num(s?.iterations),
    solverMs: num(s?.solver_ms),
    evalMs: num(s?.eval_ms),
    timeLimited: bool(s?.time_limited),
    smallestEigRatio: num(s?.smallest_eig_ratio),
    covariance: parseCovariance(s?.covariance),
  }
}

function parseCorridor(s: Raw | undefined): SlamStateCorridor {
  return {
    state: str(s?.state),
    inLongCorridor: bool(s?.in_long_corridor),
    baseOnlyTarget: bool(s?.base_only_target),
    axisTravelM: num(s?.axis_travel_m),
    sinceAnchorM: num(s?.since_anchor_m),
  }
}

function parseAnchor(s: Raw | undefined): SlamStateAnchor {
  return { reanchorValid: bool(s?.reanchor_valid), weakStreak: num(s?.weak_streak), okStreak: num(s?.ok_streak) }
}

function parseFusion(s: Raw | undefined): SlamStateFusion {
  return {
    accepted: num(s?.accepted),
    rejectedChi2: num(s?.rejected_chi2),
    rejectedInPlace: num(s?.rejected_in_place),
    relativeAccepted: num(s?.relative_accepted),
    relativeReanchored: num(s?.relative_reanchored),
    relativeRejected: num(s?.relative_rejected),
    absoluteUpdates: num(s?.absolute_updates),
    axisUpdates: num(s?.axis_updates),
    biasClamped: num(s?.bias_clamped),
    lastChi2: num(s?.last_chi2),
    lastRelChi2: num(s?.last_rel_chi2),
    lastAbsGain: num(s?.last_abs_gain),
    gainTrans: num(s?.gain_trans),
    gainRot: num(s?.gain_rot),
    gainYaw: num(s?.gain_yaw),
    appliedTransM: num(s?.applied_trans_m),
    appliedRotDeg: num(s?.applied_rot_deg),
    lastRelResidualM: num(s?.last_rel_residual_m),
    odomWeight: num(s?.odom_weight),
    yawBiasDegPerS: num(s?.yaw_bias_deg_per_s),
    dirGainWeak: num(s?.dir_gain_weak),
    dirGainStrong: num(s?.dir_gain_strong),
    dirChi2Trans: num(s?.dir_chi2_trans),
    shadowTransDiffM: num(s?.shadow_trans_diff_m),
    lastAxisOffsetM: num(s?.last_axis_offset_m),
    lastAxisAppliedM: num(s?.last_axis_applied_m),
    lastAbsAppliedM: num(s?.last_abs_applied_m),
  }
}

function parseMapUpdate(s: Raw | undefined): SlamStateMapUpdate {
  const e = sub(s, 'events')
  const v = sub(s, 'map_version')
  return {
    events: {
      saveRequested: num(e?.save_requested),
      saveOk: num(e?.save_ok),
      saveFailed: num(e?.save_failed),
      lastSaveError: str(e?.last_save_error),
      flushedKeyframes: num(e?.flushed_keyframes),
      settledOnLeaving: num(e?.settled_on_leaving),
      settledOnAnchor: num(e?.settled_on_anchor),
      settledOnSessionEnd: num(e?.settled_on_session_end),
      settledOnMapSwitch: num(e?.settled_on_map_switch),
      gridOk: num(e?.grid_ok),
      gridFailed: num(e?.grid_failed),
      staleJobs: num(e?.stale_jobs),
      mapGenerations: num(e?.map_generations),
    },
    mapVersion: { geometry: num(v?.geometry), weight: num(v?.weight), evidence: num(v?.evidence) },
  }
}

function parseMemory(s: Raw | undefined): SlamStateMemory {
  const m = sub(s, 'model')
  const st = sub(s, 'store')
  const raw = (key: string): Raw => sub(s, key) ?? {}
  return {
    model: { points: num(m?.points), metaMb: num(m?.meta_mb), pointsMb: num(m?.points_mb) },
    store: { points: num(st?.points), pointsMb: num(st?.points_mb) },
    maintainer: raw('maintainer'),
    localMap: raw('local_map'),
    relocalizer: raw('relocalizer'),
  }
}

function parseLocalization(s: Raw | undefined): SlamStateLocalization {
  return {
    status: str(s?.status),
    pose: parsePose(sub(s, 'pose')),
    switches: parseSwitches(sub(s, 'switches')),
    match: parseMatch(sub(s, 'match')),
    corridor: parseCorridor(sub(s, 'corridor')),
    anchor: parseAnchor(sub(s, 'anchor')),
    fusion: parseFusion(sub(s, 'fusion')),
    mapUpdate: parseMapUpdate(sub(s, 'map_update')),
    memory: parseMemory(sub(s, 'memory')),
  }
}

function parseTracking(s: Raw): SlamStateTracking {
  return {
    overloaded: bool(s.overloaded),
    droppedFrames: num(s.dropped_frames),
    backlog: num(s.backlog),
    backlogCapacity: num(s.backlog_capacity),
    backlogPeak: num(s.backlog_peak),
    coreLockWaitMs: num(s.core_lock_wait_ms),
    coreLockWaitMsMax: num(s.core_lock_wait_ms_max),
    busyMs: num(s.busy_ms),
    busyMsMax: num(s.busy_ms_max),
    cpuMs: num(s.cpu_ms),
    imuProcessed: num(s.imu_processed),
    lidarProcessed: num(s.lidar_processed),
  }
}

function parseConfig(s: Raw): SlamStateConfig {
  return {
    factoryDefaults: str(s.factory_defaults),
    siteConfigLocation: str(s.site_config_location),
    siteState: str(s.site_state),
    siteFile: str(s.site_file),
    overridesApplied: num(s.overrides_applied),
    unknownKeys: strList(s.unknown_keys),
    rejectedKeys: strList(s.rejected_keys),
    ignoredFiles: strList(s.ignored_files),
    error: str(s.error),
    effectiveConfig: str(s.effective_config),
  }
}

/**
 * 解析一条 /slam/debug/state。不是 JSON、或根不是对象时返回 null;
 * 任何缺字段 / 类型不对都不会抛异常 (见文件头的约定)。
 */
export function parseSlamState(text: unknown): SlamState | null {
  if (typeof text !== 'string') return null
  let root: unknown
  try {
    root = JSON.parse(text)
  } catch {
    return null
  }
  if (!isObj(root)) return null
  const out: SlamState = { stamp: num(root.stamp), mode: str(root.mode), map: str(root.map) }
  if (typeof root.core_error === 'string' && root.core_error) out.coreError = root.core_error
  const tracking = sub(root, 'tracking')
  if (tracking) out.tracking = parseTracking(tracking)
  const features = sub(root, 'features')
  if (features) {
    out.features = {
      elevator2d: str(features.elevator_2d),
      absolute: bool(features.absolute),
      visualOdom: bool(features.visual_odom),
    }
  }
  const config = sub(root, 'config')
  if (config) out.config = parseConfig(config)
  const localization = sub(root, 'localization')
  if (localization) out.localization = parseLocalization(localization)
  const mapping = sub(root, 'mapping')
  if (mapping) {
    out.mapping = {
      keyframes: num(mapping.keyframes),
      extendSession: bool(mapping.extend_session),
      diverged: bool(mapping.diverged),
    }
  }
  return out
}
