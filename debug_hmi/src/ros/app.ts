/**
 * HMI 全局状态与数据流。
 *
 * 唯一数据通道是 debug_bridge（WebSocket + protobuf，默认 9100）：
 * TF、定位状态、日志、路径、LaserScan、足迹、点云、栅格、服务都在这里。
 * rosbridge 已不再使用。
 */

import { reactive } from 'vue'
import {
  DebugRosClient,
  type RosLogEvent,
  type RosStatus,
  type SubscribeOptions,
} from './debugRos'
import type { CloudData, GridData } from './decode'
import { startTunnelTokenRefresh } from './tunnelAuth'
import { floatIntensityColors } from './decode'
import type { LoadedMap } from './mapFile'
import { limitCloud, parseMapFile } from './mapFile'
import { deleteDisplayMapCache, loadDisplayMapCache, saveDisplayMapCache } from './mapCache'
import { parseSlamState, type SlamState } from './slamState'
import { parseNavDebug, type NavDebugState } from './navDebug'
import { quatToRpy, TfTree } from './tf'
import { TopicRateTracker, computeTopicTtl, isTopicActive } from './topicStats'
import { mergeRobotShadow } from './robotShadow'
import { polygonAreaPerimeter } from './coords'
import { deleteDisplayFrameCache } from './topicCache'
import {
  formatPoseToolConfirm,
  isToolPluginKind,
  movePluginOrder as reorderPluginInList,
  poseToolBanner,
  type PoseTool,
  type ToolPluginKind,
} from './poseTool'

const LAN_URL = 'ws://192.168.1.100:9100'
/** 远程隧道地址（来自 .env.local，通常带 token，不写进源码） */
export const TUNNEL_URL = import.meta.env.VITE_TUNNEL_URL || import.meta.env.VITE_BRIDGE_URL || ''

export interface MapInfoData {
  id: number
  name: string
  uuid: string
  origin_x: number
  origin_y: number
  resolution: number
  map_yaml: string
  current: boolean
}

export interface UrlPreset {
  label: string
  url: string
}

export const urlPresets: UrlPreset[] = [
  { label: '局域网 9100', url: LAN_URL },
  ...(TUNNEL_URL ? [{ label: '远程隧道', url: TUNNEL_URL }] : []),
]

export const ros = new DebugRosClient(
  localStorage.getItem('debug_hmi.url') || import.meta.env.VITE_BRIDGE_URL || LAN_URL,
)
export const bridge = ros.bridge
export const tfTree = new TfTree()

export type LayerKey = 'tf' | 'logs' | 'trail'

export type RendererKind = 'points' | 'grid' | 'laser' | 'path' | 'polygon' | 'json' | 'status' | 'image'

/** 插件卡片展开/收起（不改变插件启停与订阅）。 */
export function togglePluginCollapsed(id: string): void {
  const p = state.plugins.find((x) => x.id === id)
  if (!p) return
  p.collapsed = !p.collapsed
  savePlugins()
}

/** 插件 = 绑定话题的可视化卡片或工具卡片；系统本身不自动订阅数据插件。 */
export type PluginKind = 'status' | 'device' | 'slamstate' | 'match' | 'resources' | 'slam' | 'nav' | ToolPluginKind
export type PluginDock = 'left' | 'canvas'

export interface PluginItem {
  id: string
  kind: PluginKind
  title: string
  topic: string
  enabled: boolean
  /** 左栏/画布插件卡片是否收起 */
  collapsed?: boolean
  dock: PluginDock
  /** 投到画布后的位置与尺寸（相对视口左上角，px） */
  x: number
  y: number
  w: number
  h: number
}

export interface DisplayStats {
  hz: number
  bytes: number
  total: number
  age: number
}

/** 最近一帧点云由桥端实际生效的压缩/裁剪参数 */
export interface CloudMeta {
  count: number
  total: number
  voxel: number
  maxPoints: number
  sourceCount: number
  rangeRadius: number
  center: { x: number; y: number } | null
}

export interface DisplayItem {
  id: string
  topic: string
  type: string
  /** topic = 订阅 ROS 话题；pcd = 本地 PCD / xzmap 文件 */
  source: 'topic' | 'pcd'
  pcdName: string
  renderer: RendererKind
  /** 启用 = 向桥端订阅/保持数据 */
  enabled: boolean
  /** 显示 = 在三维画布里渲染（可独立于订阅开关，隐藏时仍可保持订阅） */
  visible: boolean
  /** 面板卡片是否收起（仅影响左栏展开/折叠） */
  collapsed: boolean
  rate: number
  voxel: number
  max: number
  /** >0: 以机器人当前位置为圆心的点云裁剪半径 (m), 0=返回全部 */
  rangeRadius: number
  pointSize: number
  color: string
  colorMode: 'flat' | 'height' | 'intensity'
  /** 保留最后一次消息（无客端订阅时桥端仍保留缓存） */
  cacheLast: boolean
  stats: DisplayStats
}

export interface TfEdgeRow {
  parent: string
  child: string
  t: [number, number, number]
  rpy: [number, number, number]
  stamp: number
  is_static: boolean
}

export interface SlamInfo {
  slam_state: number
  location_status: number
  matching_degree: number
  update_request: number
  map_name: string
  map_area: number
  robot_pose: { x: number; y: number; theta: number }
}

export interface UiTopicStat {
  hz: number
  count: number
  size: number
  age: number
  /** 无消息超时判定窗口（≈3 个周期，2~10s） */
  ttl: number
  active: boolean
  dropped?: number
  encodeMs?: number
  queueBytes?: number
}

export interface LogLine {
  id: number
  time: number
  level: 'info' | 'warn' | 'error'
  text: string
  source?: string
  /** 连续重复消息合并后的条数 */
  count: number
}

export interface Point2 {
  x: number
  y: number
}

export interface MeasurePoint extends Point2 {
  z: number
}

export type MeasureMode = 'distance' | 'area'

export interface MeasureState {
  active: boolean
  mode: MeasureMode
  a: MeasurePoint | null
  b: MeasurePoint | null
  points: MeasurePoint[]
}

export interface PendingPose {
  x: number
  y: number
  theta: number
}

const initialSlam: SlamInfo = {
  slam_state: -1,
  location_status: -1,
  matching_degree: 0,
  update_request: 0,
  map_name: '',
  map_area: 0,
  robot_pose: { x: 0, y: 0, theta: 0 },
}

export const state = reactive({
  url: ros.url,
  status: 'idle' as RosStatus,
  /** 最新一条核心消息距今多久（ms），-1 = 还没收到 */
  dataAge: -1,
  error: '',
  connectedAt: 0,
  bridgeVersion: '',
  link: {
    latencyMs: -1,
    jitterMs: 0,
    connectMs: 0,
    reconnectCount: 0,
    droppedFrames: 0,
    frames: 0,
  },

  slam: { ...initialSlam } as SlamInfo,
  slamTime: 0,
  /** 前端“定位状态”插件根据 /slam/info 推导出的展示文本 */
  statusText: '',
  /** /device/robot_shadow 解析后的设备状态 */
  robotShadow: null as Record<string, any> | null,
  shadowTime: 0,
  /** /slam/debug/state 解析后的调试状态 (SLAM 状态插件); 每秒一条 */
  slamState: null as SlamState | null,
  slamStateTime: 0,
  slamStateRaw: '',
  /** /nav/debug/state 解析后的导航调试状态 (2Hz) */
  navDebug: null as NavDebugState | null,
  navDebugTime: 0,
  navDebugRaw: '',
  /** 调试状态里的匹配度, 1Hz 一点, 保留最近 180 点 (~3 分钟); null = 那一秒没有值 */
  slamFitnessHistory: [] as Array<number | null>,

  displays: [] as DisplayItem[],
  /** 插件实例：默认存在但未订阅，需要手动开启 */
  plugins: [] as PluginItem[],
  topics: [] as Array<{ name: string; type: string }>,
  topicQuery: '',
  displayError: '',
  /** 本地地图显示项的点数 / 版本（用于触发重绘） */
  pcdCounts: {} as Record<string, number>,
  pcdVersion: 0,
  /** 各话题最近一帧点云实际生效的体素/范围元数据 */
  cloudMeta: {} as Record<string, CloudMeta>,
  /** 图像话题最新帧（Blob URL） */
  images: {} as Record<string, { url: string; width: number; height: number; stamp: number; encoding: string }>,
  previewImage: '',
  /** 全局流量：所有已发送话题的累计字节与当前速率 */
  topicTraffic: {} as Record<string, { rate: number; total: number }>,
  totalBytes: 0,
  totalRate: 0,

  robot: {
    x: 0,
    y: 0,
    z: 0,
    roll: 0,
    pitch: 0,
    yaw: 0,
    source: '-' as string,
    stamp: 0,
  },

  layers: {
    // 系统只自动订阅 TF，用于坐标转换；日志也要手动开
    tf: true,
    logs: false,
    trail: true,
  } as Record<LayerKey, boolean>,

  stats: {} as Record<string, UiTopicStat>,
  topicNames: [] as string[],
  topicTypes: {} as Record<string, string>,
  topicScanning: false,
  frames: [] as string[],
  tfEdges: [] as TfEdgeRow[],
  tfVersion: 0,

  maps: [] as MapInfoData[],
  mapsLoading: false,
  mapsError: '',

  logs: [] as LogLine[],
  logFilter: 'all' as 'all' | 'info' | 'warn' | 'error',
  pausedLogs: false,
  /** 被静音的 rosout 节点名（点击日志来源切换） */
  mutedSources: [] as string[],

  estimating: false,
  poseTool: null as PoseTool | null,
  pendingPose: null as PendingPose | null,

  measure: { active: false, mode: 'distance', a: null, b: null, points: [] } as MeasureState,
  measureDistance: 0,
  measureHorizontal: 0,
  measureDz: 0,
  measureArea: 0,
  measurePerimeter: 0,

  /** /slam/info 的 matching_degree 采样（约 2.5Hz，最多 120 点） */
  matchHistory: [] as number[],

  servicePending: false,
  lastService: '',

  rawTopic: '',
  rawText: '',
  rawTime: 0,
  rawPaused: false,

  snapshotPending: false,
  snapshotTime: 0,
  snapshotPoints: 0,

  gridPending: false,
  gridStartedAt: 0,
  gridCells: 0,
  gridTime: 0,
  gridBytes: 0,
  gridFromCache: false,

  view: { fit: 0, top: 0, shot: 0, follow: false },

  fps: 0,
  /** 最近一帧渲染统计（资源监控插件用） */
  rendererStats: {
    calls: 0,
    points: 0,
    triangles: 0,
    geometries: 0,
    textures: 0,
  },
  pointCounts: {} as Record<string, number>,
})

// ------------------------------------------------------------------ logging

let logId = 1
export function pushLog(level: LogLine['level'], text: string, source?: string): void {
  // 连续相同的消息合并计数：rosout 里 “Waiting for laser_scans...” 这种会刷屏
  const last = state.logs[0]
  if (
    last &&
    last.level === level &&
    last.text === text &&
    last.source === source &&
    Date.now() - last.time < 5000
  ) {
    last.count++
    last.time = Date.now()
    return
  }
  state.logs.unshift({ id: logId++, time: Date.now(), level, text, source, count: 1 })
  if (state.logs.length > 400) state.logs.length = 400
}

export function muteSource(source: string): void {
  if (!state.mutedSources.includes(source)) {
    state.mutedSources.push(source)
    saveMutedSources()
  }
}

export function unmuteSource(source: string): void {
  state.mutedSources = state.mutedSources.filter((s) => s !== source)
  saveMutedSources()
}

export function clearMutedSources(): void {
  state.mutedSources = []
  saveMutedSources()
}

function saveMutedSources(): void {
  try {
    localStorage.setItem('hmi.mutedSources', JSON.stringify(state.mutedSources))
  } catch {
    /* ignore */
  }
}

function loadMutedSources(): string[] {
  try {
    const raw = localStorage.getItem('hmi.mutedSources')
    const parsed = raw ? JSON.parse(raw) : []
    return Array.isArray(parsed) ? parsed.filter((s) => typeof s === 'string') : []
  } catch {
    return []
  }
}

const ROSOUT_LEVEL: Record<number, LogLine['level']> = {
  1: 'info',
  2: 'info',
  4: 'warn',
  8: 'error',
  16: 'error',
}

// -------------------------------------------------------------- subscriptions

const LAYER_SUBS: Record<LayerKey, Array<[string, SubscribeOptions]>> = {
  // TF 常驻订阅（只默认订阅它）；layers.tf 只控制坐标轴显示
  tf: [
    ['/tf', { throttle: 100, queue: 100 }],
    ['/tf_static', { queue: 1 }],
  ],
  logs: [['/rosout_agg', { throttle: 500, queue: 5 }]],
  trail: [],
}

function desiredSubscriptions(): Map<string, SubscribeOptions> {
  const wanted = new Map<string, SubscribeOptions>()
  for (const [topic, opts] of LAYER_SUBS.tf) wanted.set(topic, opts)
  for (const key of Object.keys(state.layers) as LayerKey[]) {
    if (key === 'tf' || !state.layers[key]) continue
    for (const [topic, opts] of LAYER_SUBS[key]) {
      wanted.set(topic, opts)
    }
  }
  return wanted
}

export function syncSubscriptions(): void {
  const wanted = desiredSubscriptions()
  for (const [topic, opts] of wanted) {
    if (!ros.isSubscribed(topic)) ros.subscribe(topic, opts)
  }
  const managed = new Set<string>()
  for (const list of Object.values(LAYER_SUBS)) {
    for (const [topic] of list) managed.add(topic)
  }
  for (const topic of managed) {
    if (!wanted.has(topic) && ros.isSubscribed(topic)) ros.unsubscribe(topic)
  }
  // 动态显示项：断线重连 / 面板切换后重新对齐订阅
  for (const d of state.displays) {
    if (d.enabled) subscribeDisplay(d)
    else unsubscribeDisplay(d)
    applyTopicCache(d)
  }
}

// -------------------------------------------------------------- dynamic displays

const DISPLAYS_KEY = 'hmi.displays.v3'
const PALETTE = ['#38bdf8', '#fbbf24', '#34d399', '#f472b6', '#a78bfa', '#fb923c', '#22d3ee', '#f87171']
const PCD_CLOUDS = new Map<string, CloudData>()

export function getPcdCloud(id: string): CloudData | undefined {
  return PCD_CLOUDS.get(id)
}

/** 本地地图（PCD / xzmap）→ CloudData：有 intensity 就先算好固定色标顶点色，切到「强度/持久度」立即生效。 */
function cloudFromLoadedMap(loaded: LoadedMap): CloudData {
  return {
    positions: loaded.positions,
    colors: floatIntensityColors(loaded.intensity, loaded.count),
    intensity: loaded.intensity ?? null,
    count: loaded.count,
    total: loaded.count,
    frame: loaded.frame || 'map',
    bbox: null,
  }
}

export function rendererForType(type: string): RendererKind {
  if (type === 'sensor_msgs/PointCloud2' || type === 'sensor_msgs/PointCloud') return 'points'
  if (type === 'nav_msgs/OccupancyGrid') return 'grid'
  if (type === 'sensor_msgs/LaserScan') return 'laser'
  if (type === 'nav_msgs/Path') return 'path'
  if (type === 'geometry_msgs/PolygonStamped') return 'polygon'
  if (type === 'sensor_msgs/Image' || type === 'sensor_msgs/CompressedImage') return 'image'
  if (type === 'xzrobot_ros_dependency/SlamInfo') return 'status'
  return 'json'
}

function displayDefaults(topic: string, type: string, index: number): DisplayItem {
  const renderer = rendererForType(type)
  return {
    id: `${topic}#${Date.now().toString(36)}`,
    topic,
    type,
    source: 'topic',
    pcdName: '',
    renderer,
    enabled: true,
    visible: true,
    collapsed: false,
    rate: renderer === 'points' ? 2 : renderer === 'laser' ? 5 : renderer === 'grid' ? 1 : renderer === 'image' ? 1 : 2,
    voxel: renderer === 'points' ? (topic === '/slam/debug/overlay_map' ? 0.3 : 0.05) : 0,
    max: renderer === 'points' ? 1000000 : 0,
    rangeRadius: 0,
    pointSize: renderer === 'laser' ? 0.12 : 0.07,
    color: PALETTE[index % PALETTE.length],
    colorMode:
      renderer === 'laser'
        ? 'intensity'
        : renderer === 'path' || renderer === 'polygon'
          ? 'flat'
          : topic.indexOf('/slam/debug/overlay') === 0
            ? 'intensity'
            : 'height',
    cacheLast: false,
    stats: { hz: 0, bytes: 0, total: 0, age: -1 },
  }
}

function applyTopicCache(d: DisplayItem): void {
  if (d.source !== 'topic' || !d.topic.startsWith('/') || d.renderer === 'status') return
  bridge.setTopicCache(d.topic, !!d.cacheLast)
}

function subscribeDisplay(d: DisplayItem): void {
  if (d.source !== 'topic') return
  if (!d.topic.startsWith('/') || d.renderer === 'status') return
  // 页面不可见时降到最多 1Hz，恢复可见后再还原；手动模式(0Hz)保持不变
  const hidden = typeof document !== 'undefined' && document.hidden
  const rate = hidden && d.rate > 0 ? Math.min(d.rate, 1) : d.rate
  bridge.setSubscription(d.topic, {
    rate,
    voxel: d.voxel,
    max: d.max,
    rangeRadius: d.rangeRadius,
  })
}

function unsubscribeDisplay(d: DisplayItem): void {
  if (!d.topic.startsWith('/') || d.renderer === 'status') return
  bridge.setSubscription(d.topic, null)
}

export function addDisplay(topic: string, type?: string): void {
  const clean = topic.trim()
  if (!clean) return
  const existing = state.displays.find((d) => d.topic === clean)
  if (existing) {
    state.displayError = `${clean} 已经在显示列表中`
    return
  }
  const known = state.topics.find((t) => t.name === clean)
  let typ = type || known?.type || state.topicTypes[clean] || ''
  if (!typ && /image/i.test(clean)) typ = 'sensor_msgs/Image'
  const item = displayDefaults(clean, typ, state.displays.length)
  state.displays.push(item)
  state.displayError = ''
  saveDisplays()
  if (item.enabled) subscribeDisplay(item)
}

/** 切换已有话题卡片的订阅话题：保留卡片顺序与样式，只替换数据源。 */
export function switchDisplayTopic(id: string, topic: string): void {
  const clean = topic.trim()
  const d = state.displays.find((x) => x.id === id)
  if (!d) return
  if (!clean || !clean.startsWith('/')) {
    state.displayError = '请输入以 / 开头的 ROS 话题名'
    return
  }
  if (d.source === 'topic' && d.topic === clean) {
    state.displayError = ''
    return
  }
  if (state.displays.some((x) => x.id !== id && x.topic === clean)) {
    state.displayError = `${clean} 已经在显示列表中`
    return
  }
  const oldTopic = d.topic
  unsubscribeDisplay(d)
  if (oldTopic.startsWith('/') && !state.displays.some((x) => x.id !== id && x.source === 'topic' && x.topic === oldTopic)) {
    bridge.setTopicCache(oldTopic, false)
    delete state.cloudMeta[oldTopic]
  }
  if (d.source === 'pcd') {
    PCD_CLOUDS.delete(id)
    delete state.pcdCounts[id]
    void deleteDisplayMapCache(id).catch(() => {
      /* ignore */
    })
  }
  void deleteDisplayFrameCache(id)
  const known = state.topics.find((t) => t.name === clean)
  let typ = known?.type || state.topicTypes[clean] || ''
  if (!typ && /image/i.test(clean)) typ = 'sensor_msgs/Image'
  const def = displayDefaults(clean, typ, state.displays.indexOf(d))
  d.topic = clean
  d.type = typ
  d.source = 'topic'
  d.pcdName = ''
  d.renderer = def.renderer
  d.rate = def.rate
  d.voxel = def.voxel
  d.max = def.max
  d.rangeRadius = 0
  d.colorMode = def.colorMode
  d.stats = { hz: 0, bytes: 0, total: 0, age: -1 }
  state.displayError = ''
  saveDisplays()
  if (d.enabled) subscribeDisplay(d)
  applyTopicCache(d)
  state.pcdVersion++
}

/** 本地排序：独立于订阅/显示开关。 */
export function moveDisplayOrder(id: string, delta: number): boolean {
  const i = state.displays.findIndex((d) => d.id === id)
  const j = i + delta
  if (i < 0 || j < 0 || j >= state.displays.length) return false
  const [item] = state.displays.splice(i, 1)
  state.displays.splice(j, 0, item)
  saveDisplays()
  return true
}

/** 拖拽排序：把 dragId 移到 targetId 的位置（向下拖放到目标之后，向上拖放到目标之前）。 */
export function reorderDisplay(dragId: string, targetId: string): boolean {
  if (dragId === targetId) return false
  const from = state.displays.findIndex((d) => d.id === dragId)
  const originalTo = state.displays.findIndex((d) => d.id === targetId)
  if (from < 0 || originalTo < 0) return false
  const [item] = state.displays.splice(from, 1)
  let to = state.displays.findIndex((d) => d.id === targetId)
  if (from < originalTo) to += 1
  state.displays.splice(to, 0, item)
  saveDisplays()
  return true
}

export function removeDisplay(id: string): void {
  const i = state.displays.findIndex((d) => d.id === id)
  if (i < 0) return
  const [item] = state.displays.splice(i, 1)
  unsubscribeDisplay(item)
  if (item.source === 'topic' && item.topic.startsWith('/')) bridge.setTopicCache(item.topic, false)
  void deleteDisplayFrameCache(id)
  PCD_CLOUDS.delete(id)
  delete state.pcdCounts[id]
  state.pcdVersion++
  void deleteDisplayMapCache(id).catch(() => {
    /* 缓存删除失败不影响移除 */
  })
  if (!state.displays.some((d) => d.topic === item.topic)) delete state.cloudMeta[item.topic]
  saveDisplays()
}

/** 新建一个“本地地图”显示项；随后在显示项里选择文件。 */
/** 把一个本地 PCD / xzmap 文件绑定到显示项。 */
export async function loadPcdIntoDisplay(id: string, file: File): Promise<void> {
  const d = state.displays.find((x) => x.id === id)
  if (!d) return
  state.displayError = ''
  try {
    await new Promise<void>((resolve) => requestAnimationFrame(() => resolve()))
    const parsed = await parseMapFile(file)
    const loaded = limitCloud(parsed, 1200000)
    PCD_CLOUDS.set(id, cloudFromLoadedMap(loaded))
    d.pcdName = loaded.name
    d.source = 'pcd'
    d.renderer = 'points'
    d.enabled = true
    d.visible = true
    state.pcdCounts[id] = loaded.count
    state.pcdVersion++
    unsubscribeDisplay(d)
    saveDisplays()
    void saveDisplayMapCache(id, loaded, loaded.positions).catch(() => {
      /* 缓存失败不影响显示 */
    })
    pushLog(
      'info',
      `本地地图已载入：${loaded.name}（${loaded.count.toLocaleString()} 点${
        loaded.intensity ? '，带 intensity' : ''
      }）`,
    )
  } catch (e) {
    state.displayError = (e as Error).message
    pushLog('error', `加载本地地图失败：${state.displayError}`)
  }
}

/** 刷新后从 IndexedDB 恢复所有本地地图显示项。 */
export async function restorePcdDisplays(): Promise<void> {
  const targets = state.displays.filter((d) => d.source === 'pcd')
  for (const d of targets) {
    try {
      const cached = await loadDisplayMapCache(d.id)
      if (!cached) continue
      const positions =
        cached.positions instanceof Float32Array
          ? cached.positions
          : new Float32Array(cached.positions as unknown as ArrayLike<number>)
      PCD_CLOUDS.set(
        d.id,
        cloudFromLoadedMap({
          positions,
          intensity:
            cached.intensity instanceof Float32Array && cached.intensity.length >= cached.count
              ? cached.intensity
              : null,
          count: cached.count,
          frame: cached.frame || 'map',
          name: cached.name,
        }),
      )
      state.pcdCounts[d.id] = cached.count
      if (!d.pcdName) d.pcdName = cached.name
      state.pcdVersion++
      pushLog('info', `已恢复本地地图：${d.pcdName}（${cached.count.toLocaleString()} 点）`)
    } catch {
      /* 单个缓存失败不影响其它显示项 */
    }
  }
}

/** 切换数据源：话题 / 本地地图。 */
export function changeDisplaySource(id: string, source: 'topic' | 'pcd'): void {
  const d = state.displays.find((x) => x.id === id)
  if (!d) return
  d.source = source
  if (source === 'topic') subscribeDisplay(d)
  else unsubscribeDisplay(d)
  saveDisplays()
  state.pcdVersion++
}

export function updateDisplay(id: string, patch: Partial<DisplayItem>): void {
  const d = state.displays.find((x) => x.id === id)
  if (!d) return
  const rendererChanged = patch.renderer !== undefined && patch.renderer !== d.renderer
  Object.assign(d, patch)
  if (rendererChanged) void deleteDisplayFrameCache(id)
  saveDisplays()
  if (d.enabled && d.source === 'topic') subscribeDisplay(d)
  else unsubscribeDisplay(d)
  applyTopicCache(d)
  state.pcdVersion++
}

/** 点大小拖动只改渲染，不重订阅。 */
export function setDisplayPointSize(id: string, size: number): void {
  const d = state.displays.find((x) => x.id === id)
  if (!d || !Number.isFinite(size)) return
  d.pointSize = Math.max(0.01, Math.min(0.5, size))
  saveDisplays()
  state.pcdVersion++
}

export function toggleDisplay(id: string): void {
  const d = state.displays.find((x) => x.id === id)
  if (!d) return
  d.enabled = !d.enabled
  if (d.enabled && d.source === 'topic') subscribeDisplay(d)
  else unsubscribeDisplay(d)
  applyTopicCache(d)
  saveDisplays()
}

/** 仅切换三维场景里的显示/隐藏，不改变订阅与统计。 */
export function toggleDisplayVisible(id: string): void {
  const d = state.displays.find((x) => x.id === id)
  if (!d) return
  d.visible = !d.visible
  saveDisplays()
  state.pcdVersion++
}

/** 展开/收起话题卡片（不改变订阅与场景显示）。 */
export function toggleDisplayCollapsed(id: string): void {
  const d = state.displays.find((x) => x.id === id)
  if (!d) return
  d.collapsed = !d.collapsed
  saveDisplays()
}

export function setDisplayCache(id: string, enabled: boolean): void {
  const d = state.displays.find((x) => x.id === id)
  if (!d) return
  d.cacheLast = enabled
  if (!enabled) void deleteDisplayFrameCache(id)
  applyTopicCache(d)
  saveDisplays()
  pushLog(
    'info',
    `${d.topic} 缓存${enabled ? '开启（前端保存最后一帧 + 桥端保留最后一条）' : '关闭'}`,
  )
}

// -------------------------------------------------------------- plugins

const PLUGINS_KEY = 'hmi.plugins.v1'
const LEGACY_COMMON_PLUGIN_IDS = [
  'plugin-relocate',
  'plugin-initialpose',
  'plugin-navgoal',
  'plugin-control',
  'plugin-maps',
]
const PLUGIN_DEFS: PluginItem[] = [
  {
    id: 'plugin-common',
    kind: 'common',
    title: '常用功能',
    topic: '',
    enabled: true,
    dock: 'left',
    x: 16,
    y: 16,
    w: 340,
    h: 420,
  },
  {
    id: 'plugin-service',
    kind: 'service',
    title: '通用服务调用',
    topic: '',
    enabled: true,
    dock: 'left',
    x: 24,
    y: 24,
    w: 320,
    h: 420,
  },
  {
    id: 'plugin-drive',
    kind: 'drive',
    title: '设备控制',
    topic: '',
    enabled: true,
    dock: 'left',
    x: 32,
    y: 32,
    w: 320,
    h: 360,
  },
  {
    id: 'plugin-cache',
    kind: 'cache',
    title: '缓存 / 诊断',
    topic: '',
    enabled: true,
    dock: 'left',
    x: 40,
    y: 40,
    w: 340,
    h: 260,
  },
  {
    id: 'plugin-device',
    kind: 'device',
    title: '设备信息',
    topic: '/device/robot_shadow',
    enabled: false,
    dock: 'left',
    x: 16,
    y: 16,
    w: 320,
    h: 320,
  },
  {
    id: 'plugin-slam',
    kind: 'slam',
    title: '定位信息',
    topic: '/slam/debug/state',
    enabled: false,
    dock: 'left',
    x: 24,
    y: 24,
    w: 360,
    h: 520,
  },
  {
    id: 'plugin-nav',
    kind: 'nav',
    title: '导航状态',
    topic: '/nav/debug/state',
    enabled: false,
    dock: 'left',
    x: 24,
    y: 360,
    w: 340,
    h: 520,
  },
  {
    id: 'plugin-resources',
    kind: 'resources',
    title: '资源监控',
    topic: '本机/桥接',
    enabled: true,
    dock: 'left',
    x: 32,
    y: 32,
    w: 320,
    h: 360,
  },
]

function loadPlugins(): PluginItem[] {
  const out = PLUGIN_DEFS.map((p) => ({ ...p }))
  try {
    const raw = localStorage.getItem(PLUGINS_KEY)
    if (!raw) return out
    const parsed = JSON.parse(raw)
    if (!Array.isArray(parsed)) return out
    for (const item of out) {
      let saved = parsed.find((x: any) => x && x.id === item.id)
      // 旧版 重定位 / 初始位姿 / 导航目标点 / 导航建图控制 / 地图管理 合并为 plugin-common,
      // 迁移已有布局与开关 (任一旧插件启用则新插件启用)。
      if (!saved && item.id === 'plugin-common') {
        const legacy = LEGACY_COMMON_PLUGIN_IDS
          .map((id) => parsed.find((x: any) => x && x.id === id))
          .filter(Boolean)
        if (legacy.length) {
          const layout = legacy.find((x: any) => x.dock === 'canvas') || legacy[0]
          saved = { ...layout, enabled: legacy.some((x: any) => x.enabled === true) }
        }
      }
      // 旧版“定位状态 / SLAM 状态 / 匹配透视”三个插件合并为 plugin-slam，迁移已有布局/开关
      if (!saved && item.id === 'plugin-slam') {
        const legacyIds = ['plugin-slamstate', 'plugin-match', 'plugin-status']
        saved = legacyIds.map((id) => parsed.find((x: any) => x && x.id === id)).find(Boolean)
        if (!saved) {
          const enabledLegacy = parsed.some(
            (x: any) => x && legacyIds.includes(x.id) && x.enabled === true,
          )
          if (enabledLegacy) item.enabled = true
        }
      }
      if (!saved) continue
      if (typeof saved.enabled === 'boolean') item.enabled = saved.enabled
      if (typeof saved.collapsed === 'boolean') item.collapsed = saved.collapsed
      if (saved.dock === 'canvas' || saved.dock === 'left') item.dock = saved.dock
      if (Number.isFinite(saved.x)) item.x = saved.x
      if (Number.isFinite(saved.y)) item.y = saved.y
      if (Number.isFinite(saved.w)) item.w = Math.max(260, Math.min(1200, saved.w))
      if (Number.isFinite(saved.h)) item.h = Math.max(180, Math.min(1400, saved.h))
    }
    // 保留用户调整过的顺序；首次升级时把新增的工具插件放在最前面（通用服务调用第一）
    const byId = new Map(out.map((p) => [p.id, p]))
    const savedIds = parsed
      .map((x: any) => (x && typeof x.id === 'string' ? x.id : ''))
      .filter(Boolean) as string[]
    const ordered: PluginItem[] = []
    for (const item of out) {
      if (isToolPluginKind(item.kind) && !savedIds.includes(item.id)) ordered.push(item)
    }
    for (const id of savedIds) {
      const item = byId.get(id)
      if (item && !ordered.includes(item)) ordered.push(item)
    }
    for (const item of out) {
      if (!ordered.includes(item)) ordered.push(item)
    }
    out.splice(0, out.length, ...ordered)
  } catch {
    /* ignore */
  }
  return out
}

function savePlugins(): void {
  try {
    localStorage.setItem(PLUGINS_KEY, JSON.stringify(state.plugins))
  } catch {
    /* ignore */
  }
}

/** 数据插件本身就是一个话题订阅；启停都走这里。工具插件不订阅话题。 */
function applyPluginSubscription(p: PluginItem): void {
  if (p.kind === 'resources' || isToolPluginKind(p.kind)) return
  if (p.kind === 'status') {
    // /slam/info 用桥的内置 status 流（有结构化解码，且不会和通用话题订阅抢同一个
    // RosSource self.subs 键）；同样是手动订阅/停订。
    if (p.enabled) ros.subscribe('/slam/info', { throttle: 500, queue: 1 })
    else ros.unsubscribe('/slam/info')
    return
  }
  if (p.enabled) {
    bridge.setSubscription(p.topic, { rate: p.kind === 'nav' ? 2 : 1, voxel: 0, max: 0 })
  } else {
    // 多个插件可能共享同一话题（如 /slam/debug/state），还有别的启用插件时不退订
    const shared = state.plugins.some(
      (q) => q.id !== p.id && q.enabled && q.topic === p.topic && q.kind !== 'resources',
    )
    if (!shared) bridge.setSubscription(p.topic, null)
  }
}

export function syncPluginSubscriptions(): void {
  for (const p of state.plugins) applyPluginSubscription(p)
}

export function setPluginEnabled(id: string, enabled: boolean): void {
  const p = state.plugins.find((x) => x.id === id)
  if (!p) return
  p.enabled = enabled
  if (!enabled && p.kind === 'common' && state.poseTool) {
    cancelPoseTool()
  }
  if (!isToolPluginKind(p.kind)) applyPluginSubscription(p)
  savePlugins()
}

/** 插件列表中同 dock 组内上移/下移（delta = -1 / +1） */
export function movePluginOrder(id: string, delta: number): boolean {
  const changed = reorderPluginInList(state.plugins, id, delta)
  if (changed) savePlugins()
  return changed
}

/** 拖拽排序插件卡片（只在同 dock 组内移动，保持其它插件相对顺序）。 */
export function reorderPlugin(dragId: string, targetId: string): boolean {
  if (dragId === targetId) return false
  const from = state.plugins.findIndex((p) => p.id === dragId)
  const originalTo = state.plugins.findIndex((p) => p.id === targetId)
  if (from < 0 || originalTo < 0) return false
  if (state.plugins[from].dock !== state.plugins[originalTo].dock) return false
  const [item] = state.plugins.splice(from, 1)
  let to = state.plugins.findIndex((p) => p.id === targetId)
  if (from < originalTo) to += 1
  state.plugins.splice(to, 0, item)
  savePlugins()
  return true
}

export function dockPluginToCanvas(id: string, x?: number, y?: number): void {
  const p = state.plugins.find((x) => x.id === id)
  if (!p) return
  p.dock = 'canvas'
  if (Number.isFinite(x)) p.x = Math.max(8, Math.round(x as number))
  if (Number.isFinite(y)) p.y = Math.max(8, Math.round(y as number))
  if (!p.enabled) {
    p.enabled = true
    if (!isToolPluginKind(p.kind)) applyPluginSubscription(p)
  }
  savePlugins()
}

export function undockPlugin(id: string): void {
  const p = state.plugins.find((x) => x.id === id)
  if (!p) return
  p.dock = 'left'
  savePlugins()
}

export function movePlugin(id: string, x: number, y: number): void {
  const p = state.plugins.find((x) => x.id === id)
  if (!p) return
  p.x = Math.max(4, Math.round(x))
  p.y = Math.max(4, Math.round(y))
}

export function resizePlugin(id: string, w: number, h: number): void {
  const p = state.plugins.find((x) => x.id === id)
  if (!p) return
  p.w = Math.max(260, Math.min(1200, Math.round(w)))
  p.h = Math.max(180, Math.min(1400, Math.round(h)))
}

export function commitPlugins(): void {
  savePlugins()
}

/** 单帧抓取：点云/栅格/激光/path/polygon 都能用。 */
export async function grabTopic(id: string): Promise<void> {
  const d = state.displays.find((x) => x.id === id)
  if (!d) return
  if (d.source === 'pcd') {
    state.displayError = '本地地图显示项请重新选择文件刷新'
    return
  }
  if (ros.status !== 'open') {
    state.displayError = 'debug_bridge 未连接'
    return
  }
  state.displayError = ''
  pushLog('info', `抓取 ${d.topic} 单帧…`)
  try {
    await bridge.requestAny(d.topic, 120000, false, {
      voxel: d.voxel,
      max: d.max,
      rangeRadius: d.rangeRadius,
    })
    pushLog('info', `${d.topic} 单帧已接收`)
  } catch (e) {
    state.displayError = (e as Error).message
    pushLog('warn', `${d.topic} 抓取失败：${(e as Error).message}`)
  }
}

export function openImagePreview(topic: string): void {
  state.previewImage = topic
}

export function closeImagePreview(): void {
  state.previewImage = ''
}

function saveDisplays(): void {
  try {
    const slim = state.displays.map(({ stats, id, ...rest }) => ({ ...rest, id }))
    localStorage.setItem(DISPLAYS_KEY, JSON.stringify(slim))
  } catch {
    /* ignore */
  }
}

function loadDisplays(): void {
  try {
    const raw = localStorage.getItem(DISPLAYS_KEY)
    if (!raw) return
    const parsed = JSON.parse(raw)
    if (!Array.isArray(parsed)) return
    state.displays = parsed
      .filter((d) => d && typeof d.topic === 'string')
      .map((d, i) => ({ ...displayDefaults(d.topic, String(d.type || ''), i), ...d, stats: { hz: 0, bytes: 0, total: 0, age: -1 } }))
  } catch {
    /* ignore */
  }
}

/** 拉取话题列表，供“添加显示项”下拉框使用。 */
export async function refreshTopics(): Promise<void> {
  if (state.topicScanning) return
  state.topicScanning = true
  try {
    const topics = await ros.getTopics()
    const map: Record<string, string> = { ...TOPIC_CATALOG }
    for (const item of topics) {
      if (item.type) map[item.name] = item.type
    }
    state.topicNames = topics.map((t) => t.name)
    state.topicTypes = map
    state.topics = topics
      .map((t) => ({ name: t.name, type: t.type || map[t.name] || '' }))
      .sort((a, b) => a.name.localeCompare(b.name))
    pushLog('info', `话题列表已更新：${topics.length} 个`)
  } catch (e) {
    pushLog('warn', `读取话题列表失败：${(e as Error).message}`)
  } finally {
    state.topicScanning = false
  }
}

const LAYERS_KEY = 'hmi.layers.v2'

function loadLayers(): Partial<Record<LayerKey, boolean>> {
  try {
    const raw = localStorage.getItem(LAYERS_KEY)
    if (!raw) return {}
    const parsed = JSON.parse(raw)
    if (!parsed || typeof parsed !== 'object') return {}
    const out: Partial<Record<LayerKey, boolean>> = {}
    for (const key of Object.keys(state.layers) as LayerKey[]) {
      if (typeof parsed[key] === 'boolean') out[key] = parsed[key]
    }
    return out
  } catch {
    return {}
  }
}

function saveLayers(): void {
  try {
    localStorage.setItem(LAYERS_KEY, JSON.stringify(state.layers))
  } catch {
    /* ignore */
  }
}

export function setLayer(key: LayerKey, value: boolean): void {
  state.layers[key] = value
  saveLayers()
  syncSubscriptions()
}

// ------------------------------------------------------------------ topic frames

type TopicCloudHandler = (topic: string, cloud: CloudData) => void
type TopicGridHandler = (topic: string, grid: GridData) => void

const topicCloudHandlers = new Set<TopicCloudHandler>()
const topicGridHandlers = new Set<TopicGridHandler>()

export function onTopicCloud(handler: TopicCloudHandler): () => void {
  topicCloudHandlers.add(handler)
  return () => topicCloudHandlers.delete(handler)
}

export function onTopicGrid(handler: TopicGridHandler): () => void {
  topicGridHandlers.add(handler)
  return () => topicGridHandlers.delete(handler)
}

export function recordCloudMeta(topic: string, cloud: CloudData): void {
  state.pointCounts[topic] = cloud.count
  state.cloudMeta[topic] = {
    count: cloud.count,
    total: cloud.total,
    voxel: cloud.voxel ?? 0,
    maxPoints: cloud.maxPoints ?? 0,
    sourceCount: cloud.sourceCount ?? cloud.count,
    rangeRadius: cloud.rangeRadius ?? 0,
    center: cloud.center ?? null,
  }
}

export function emitTopicCloud(topic: string, cloud: CloudData): void {
  recordCloudMeta(topic, cloud)
  for (const fn of topicCloudHandlers) fn(topic, cloud)
}

export function emitTopicGrid(topic: string, grid: GridData): void {
  state.pointCounts[topic] = grid.width * grid.height
  for (const fn of topicGridHandlers) fn(topic, grid)
}

// ------------------------------------------------------------------ handlers

const TOPIC_CATALOG: Record<string, string> = {
  '/slam/info': 'xzrobot_ros_dependency/SlamInfo',
  '/slam/debug/state': 'std_msgs/String',
  '/nav/debug/state': 'std_msgs/String',
  '/slam_warning_code': 'std_msgs/String',
  '/curr_localization_pose': 'geometry_msgs/PoseStamped',
  '/curr_scan_point': 'sensor_msgs/PointCloud2',
  '/curr_submap_point': 'sensor_msgs/PointCloud2',
  '/global_map': 'sensor_msgs/PointCloud2',
  '/global_map2': 'nav_msgs/OccupancyGrid',
  '/global_grid_map': 'nav_msgs/OccupancyGrid',
  '/map': 'nav_msgs/OccupancyGrid',
  '/clean_map': 'nav_msgs/OccupancyGrid',
  '/local_map': 'nav_msgs/OccupancyGrid',
  '/loc_map': '',
  '/points_2d': 'sensor_msgs/PointCloud2',
  '/scan': 'sensor_msgs/LaserScan',
  '/scan_f_map': 'sensor_msgs/PointCloud',
  '/scan_f_laser': 'sensor_msgs/PointCloud',
  '/scan_matched_points2': '',
  '/loop_constraint': 'visualization_msgs/MarkerArray',
  '/mapping_path': 'nav_msgs/Path',
  '/origin_point': 'sensor_msgs/PointCloud2',
  '/lio_odom': 'nav_msgs/Odometry',
  '/odom': 'nav_msgs/Odometry',
  '/odometry/filtered': 'nav_msgs/Odometry',
  '/tf': 'tf2_msgs/TFMessage',
  '/tf_static': 'tf2_msgs/TFMessage',
  '/initialpose': 'geometry_msgs/PoseWithCovarianceStamped',
  '/move_base_simple/goal': 'geometry_msgs/PoseStamped',
  '/set_pose': 'geometry_msgs/PoseWithCovarianceStamped',
  '/global_path': 'nav_msgs/Path',
  '/local_path': 'nav_msgs/Path',
  '/robot_footprint': 'geometry_msgs/PolygonStamped',
  '/robot_polygon': 'geometry_msgs/PolygonStamped',
  '/robot_pose': 'geometry_msgs/PoseStamped',
  '/particlecloud': '',
  '/laser_odom': 'nav_msgs/Odometry',
  '/trajectories_rviz': 'visualization_msgs/MarkerArray',
  '/re_point': 'geometry_msgs/PointStamped',
  '/location_info': '',
  '/nav_feedback': 'std_msgs/String',
  '/cmd_vel': 'geometry_msgs/Twist',
  '/movebase_cmd_vel': 'geometry_msgs/Twist',
  '/diagnostics': 'diagnostic_msgs/DiagnosticArray',
  '/rosout_agg': 'rosgraph_msgs/Log',
  '/rosout': 'rosgraph_msgs/Log',
  '/robot_monitor': 'xzrobot_ros_dependency/MonitorInfo',
  '/monitor/info': 'std_msgs/String',
  '/driver/chassis/info': 'xzrobot_ros_dependency/ChassisInfo',
  '/driver/bms': 'sensor_msgs/BatteryState',
  '/imu/data': 'sensor_msgs/Imu',
  '/livox/lidar': 'livox_ros_driver2/CustomMsg',
  '/livox/imu': 'sensor_msgs/Imu',
  '/vanjee_points722': 'sensor_msgs/PointCloud2',
  '/device/base64_map': 'std_msgs/String',
  '/mapBase64': 'std_msgs/String',
  '/encoder_raw_odom': 'geometry_msgs/PointStamped',
}

let handlersReady = false

let lastMatchSample = 0

/** 定位状态插件：把 /slam/info 的枚举/字符串统一成可读文本。 */
function numeric(value: unknown, fallback = -1): number {
  if (typeof value === 'number') return Number.isFinite(value) ? value : fallback
  if (typeof value === 'string' && value.trim() !== '') {
    const n = Number(value)
    return Number.isFinite(n) ? n : fallback
  }
  return fallback
}

function describeLocationStatus(slamState: unknown, location: unknown): string {
  const locMap: Record<string, string> = {
    '0': '定位正常',
    '1': '定位中 / 恢复中',
    '2': '定位失败',
    SUCCESS: '定位正常',
    RECOVERING: '定位中 / 恢复中',
    FAILED: '定位失败',
  }
  const slamMap: Record<string, string> = {
    '0': '建图模式',
    '1': '定位模式',
    '2': '错误模式',
    MAPPING: '建图模式',
    LOCALIZATION: '定位模式',
    ERROR: '错误模式',
  }
  const loc = typeof location === 'string' ? (locMap[location] ?? location) : locMap[String(location)]
  const mode = typeof slamState === 'string' ? (slamMap[slamState] ?? slamState) : slamMap[String(slamState)]
  return [mode, loc].filter(Boolean).join(' · ') || '状态未知'
}

function imageMime(encoding: string): string {
  if (encoding === 'jpeg' || encoding === 'jpg') return 'image/jpeg'
  if (encoding === 'png') return 'image/png'
  return 'application/octet-stream'
}

function rawImageUrl(frame: {
  width: number
  height: number
  encoding: string
  step: number
  data: Uint8Array
}): string | null {
  const { width, height, encoding, step, data } = frame
  if (!width || !height) return null
  const canvas = document.createElement('canvas')
  canvas.width = width
  canvas.height = height
  const ctx = canvas.getContext('2d')
  if (!ctx) return null
  const out = ctx.createImageData(width, height)
  const dst = out.data
  if (encoding === 'bgr8' || encoding === 'rgb8') {
    const swap = encoding === 'bgr8'
    for (let y = 0; y < height; y++) {
      const row = y * step
      for (let x = 0; x < width; x++) {
        const s = row + x * 3
        const d = (y * width + x) * 4
        dst[d] = data[swap ? s + 2 : s]
        dst[d + 1] = data[s + 1]
        dst[d + 2] = data[swap ? s : s + 2]
        dst[d + 3] = 255
      }
    }
  } else if (encoding === 'mono8' || encoding === '8uc1') {
    for (let y = 0; y < height; y++) {
      const row = y * step
      for (let x = 0; x < width; x++) {
        const v = data[row + x]
        const d = (y * width + x) * 4
        dst[d] = dst[d + 1] = dst[d + 2] = v
        dst[d + 3] = 255
      }
    }
  } else if (encoding === 'mono16' || encoding === '16uc1') {
    const view = new DataView(data.buffer, data.byteOffset, data.byteLength)
    let min = 65535
    let max = 0
    for (let y = 0; y < height; y++) {
      for (let x = 0; x < width; x++) {
        const v = view.getUint16(y * step + x * 2, true)
        if (v < min) min = v
        if (v > max) max = v
      }
    }
    const span = max - min || 1
    for (let y = 0; y < height; y++) {
      for (let x = 0; x < width; x++) {
        const v = ((view.getUint16(y * step + x * 2, true) - min) / span) * 255
        const d = (y * width + x) * 4
        dst[d] = dst[d + 1] = dst[d + 2] = v
        dst[d + 3] = 255
      }
    }
  } else if (encoding === '32fc1') {
    const view = new DataView(data.buffer, data.byteOffset, data.byteLength)
    let min = Infinity
    let max = -Infinity
    for (let y = 0; y < height; y++) {
      for (let x = 0; x < width; x++) {
        const v = view.getFloat32(y * step + x * 4, true)
        if (Number.isFinite(v)) {
          if (v < min) min = v
          if (v > max) max = v
        }
      }
    }
    const span = max - min || 1
    for (let y = 0; y < height; y++) {
      for (let x = 0; x < width; x++) {
        const raw = view.getFloat32(y * step + x * 4, true)
        const v = Number.isFinite(raw) ? ((raw - min) / span) * 255 : 0
        const d = (y * width + x) * 4
        dst[d] = dst[d + 1] = dst[d + 2] = v
        dst[d + 3] = 255
      }
    }
  } else {
    return null
  }
  ctx.putImageData(out, 0, 0)
  return canvas.toDataURL('image/jpeg', 0.85)
}

function emitTopicImage(topic: string, frame: {
  width: number
  height: number
  encoding: string
  step: number
  data: Uint8Array
  stamp: number
}): void {
  let url: string | null = null
  const mime = imageMime(frame.encoding)
  if (mime.startsWith('image/')) {
    url = URL.createObjectURL(new Blob([frame.data], { type: mime }))
  } else {
    url = rawImageUrl(frame)
  }
  if (!url) return
  const prev = state.images[topic]
  if (prev?.url.startsWith('blob:')) URL.revokeObjectURL(prev.url)
  state.images[topic] = {
    url,
    width: frame.width,
    height: frame.height,
    stamp: frame.stamp,
    encoding: frame.encoding,
  }
  state.pointCounts[topic] = 1
}

function registerHandlers(): void {
  if (handlersReady) return
  handlersReady = true

  bridge.onHello((hello) => {
    state.bridgeVersion = hello.version
  })

  ros.onTopic('/tf', (msg) => tfTree.ingest(msg, false))
  ros.onTopic('/tf_static', (msg) => tfTree.ingest(msg, true))

  ros.onTopic('/slam/info', (msg) => {
    const slam = msg?.slam ?? msg
    const stateRaw = slam?.slam_state
    const locRaw = slam?.location_status
    const loc = numeric(locRaw)
    // 核心在 LOCALIZED / INIT / LOST 都持续给出本帧位姿与匹配度；
    // 前端原样显示，不做“丢失前数值”兜底，便于分析丢定位时的实时状态。
    const rawMatch = numeric(slam?.matching_degree, 0)
    state.slam = {
      slam_state: numeric(stateRaw),
      location_status: loc,
      matching_degree: rawMatch,
      update_request: numeric(slam?.update_request, 0),
      map_name: String(slam?.map_name ?? ''),
      map_area: numeric(slam?.map_area, 0),
      robot_pose: {
        x: numeric(slam?.robot_pose?.x, 0),
        y: numeric(slam?.robot_pose?.y, 0),
        theta: numeric(slam?.robot_pose?.theta, 0),
      },
    }
    state.slamTime = Date.now()
    state.statusText = describeLocationStatus(stateRaw, locRaw)

    // 匹配度趋势：约 2.5Hz 采样，保留最近 120 点（~48s）
    const now = performance.now()
    if (now - lastMatchSample > 400) {
      lastMatchSample = now
      state.matchHistory.push(state.slam.matching_degree)
      if (state.matchHistory.length > 120) state.matchHistory.shift()
    }
  })

  ros.onTopic('/device/robot_shadow', (msg) => {
    try {
      const raw = typeof msg?.data === 'string' ? msg.data : msg
      const obj = typeof raw === 'string' ? JSON.parse(raw) : raw
      if (obj && typeof obj === 'object') {
        state.robotShadow = mergeRobotShadow(state.robotShadow, obj)
        state.shadowTime = Date.now()
      }
    } catch (e) {
      pushLog('warn', `robot_shadow 解析失败：${(e as Error).message}`)
    }
  })

  // SLAM 状态插件 (/slam/debug/state, std_msgs/String): 解析见 slamState.ts
  let lastSlamStateWarn = 0
  ros.onTopic('/slam/debug/state', (msg) => {
    const raw = typeof msg?.data === 'string' ? msg.data : ''
    const parsed = parseSlamState(raw)
    if (!parsed) {
      const now = performance.now()
      if (now - lastSlamStateWarn > 5000) {
        lastSlamStateWarn = now
        pushLog('warn', '/slam/debug/state 内容无法解析（SLAM 节点版本可能不带这个话题）')
      }
      return
    }
    state.slamState = parsed
    state.slamStateTime = Date.now()
    state.slamStateRaw = raw
    state.slamFitnessHistory.push(parsed.localization?.match.fitness ?? null)
    if (state.slamFitnessHistory.length > 180) state.slamFitnessHistory.shift()
    // 合并插件只订阅 /slam/debug/state；同步一份摘要到 state.slam 供地图管理和其它面板使用
    if (parsed.map) state.slam.map_name = parsed.map
    const loc = parsed.localization
    if (loc) {
      const p = loc.pose
      if (p.x !== null && p.y !== null && p.yawDeg !== null) {
        state.slam.robot_pose = { x: p.x, y: p.y, theta: (p.yawDeg * Math.PI) / 180 }
      }
      if (loc.match.fitness !== null) state.slam.matching_degree = loc.match.fitness
      const st = loc.status
      state.slam.location_status = st === 'LOCALIZED' ? 0 : st === 'INIT' ? 1 : st === 'LOST' ? 2 : state.slam.location_status
    }
    if (parsed.mode) {
      state.slam.slam_state = parsed.mode === 'mapping' ? 0 : parsed.mode === 'localization' ? 1 : 2
    }
    state.slamTime = Date.now()
    if (!state.maps.length && !state.mapsLoading) void refreshMaps()
  })

  // 导航调试状态 (/nav/debug/state, std_msgs/String): 插件 + 画布叠加层共用
  let lastNavDebugWarn = 0
  ros.onTopic('/nav/debug/state', (msg) => {
    const raw = typeof msg?.data === 'string' ? msg.data : ''
    const parsed = parseNavDebug(raw)
    if (!parsed) {
      const now = performance.now()
      if (now - lastNavDebugWarn > 5000) {
        lastNavDebugWarn = now
        pushLog('warn', '/nav/debug/state 内容无法解析（导航节点版本可能不带这个话题）')
      }
      return
    }
    state.navDebug = parsed
    state.navDebugTime = Date.now()
    state.navDebugRaw = raw
  })

  ros.onTopic('/rosout_agg', (msg) => {
    if (state.pausedLogs) return
    const source = String(msg?.name ?? 'ros')
    if (state.mutedSources.includes(source)) return
    const level = ROSOUT_LEVEL[Number(msg?.level)] ?? 'info'
    pushLog(level, String(msg?.msg ?? ''), source)
  })

  bridge.onStat((stat) => {
    // rate_hz 是帧率；换算成字节速率用于全局流量
    state.topicTraffic[stat.topic] = {
      rate: stat.rate_hz * stat.bytes,
      total: stat.total_bytes,
    }
    let total = 0
    let rate = 0
    for (const item of Object.values(state.topicTraffic)) {
      total += item.total
      rate += item.rate
    }
    state.totalBytes = total
    state.totalRate = rate
    const d = state.displays.find((x) => x.topic === stat.topic)
    if (d) {
      d.stats = {
        hz: stat.rate_hz,
        bytes: stat.bytes,
        total: stat.total_bytes,
        age: stat.age_ms,
      }
    }
  })

  bridge.onImage((frame) => emitTopicImage(frame.stream, frame))

  // /tf 帧列表低频刷新（面板展示用）
  window.setInterval(() => {
    if (ros.status === 'open') state.frames = tfTree.frames()
  }, 2000)
}

// ------------------------------------------------------------------ stats

const topicRateTracker = new TopicRateTracker()
let linkPingBusy = false
let lastLinkPing = 0

async function probeLinkLatency(): Promise<void> {
  if (linkPingBusy || state.status !== 'open') return
  linkPingBusy = true
  const t0 = performance.now()
  try {
    await bridge.getTopics(3000)
    const sample = Math.max(0, Math.round((performance.now() - t0) * 10) / 10)
    const prev = state.link.latencyMs
    if (prev >= 0) {
      state.link.jitterMs = Math.round((state.link.jitterMs * 0.7 + Math.abs(sample - prev) * 0.3) * 10) / 10
      state.link.latencyMs = Math.round((prev * 0.7 + sample * 0.3) * 10) / 10
    } else {
      state.link.latencyMs = sample
      state.link.jitterMs = 0
    }
  } catch {
    /* 链路短暂忙或超时，下次再测 */
  } finally {
    linkPingBusy = false
  }
}

interface StatsSource {
  count: number
  lastSize: number
  lastTime: number
  dropped: number
  encodeMs: number
  queueBytes: number
  fallbackHz: number
}

function statsTick(): void {
  const now = Date.now()
  const merged = new Map<string, StatsSource>()
  for (const [topic, stat] of ros.stats) {
    merged.set(topic, {
      count: stat.count,
      lastSize: stat.lastSize,
      lastTime: stat.lastTime,
      dropped: stat.dropped,
      encodeMs: stat.encodeMs,
      queueBytes: stat.queueBytes,
      fallbackHz: stat.rateHz,
    })
  }
  // bridge 的 TopicStat 不统计 RAW_SUBSCRIBE 话题，这里用本地收到消息兜底
  for (const [topic, stat] of ros.localStats) {
    if (merged.has(topic)) continue
    merged.set(topic, {
      count: stat.count,
      lastSize: stat.lastSize,
      lastTime: stat.lastTime,
      dropped: 0,
      encodeMs: 0,
      queueBytes: 0,
      fallbackHz: 0,
    })
  }

  const next: Record<string, UiTopicStat> = {}
  let newest = 0
  for (const [topic, stat] of merged) {
    const hzRaw = topicRateTracker.update(topic, now, stat.count, stat.fallbackHz)
    const age = stat.lastTime ? Math.max(0, now - stat.lastTime) : -1
    const ttl = computeTopicTtl(hzRaw)
    next[topic] = {
      hz: Math.round(hzRaw * 10) / 10,
      count: stat.count,
      size: stat.lastSize,
      age,
      ttl,
      active: isTopicActive(age, ttl),
      dropped: stat.dropped,
      encodeMs: stat.encodeMs,
      queueBytes: stat.queueBytes,
    }
    if (topic === '/slam/info' || topic === '/tf') {
      if (stat.lastTime > newest) newest = stat.lastTime
    }
  }
  state.stats = next
  state.dataAge = newest ? now - newest : -1
  state.link.connectMs = bridge.linkStats.connectMs
  state.link.reconnectCount = bridge.linkStats.reconnectCount
  state.link.droppedFrames = bridge.droppedFrames
  state.link.frames = bridge.linkStats.frames
  if (state.status === 'open' && now - lastLinkPing > 2500) {
    lastLinkPing = now
    void probeLinkLatency()
  }
  if (tfTree.version !== state.tfVersion) {
    state.tfVersion = tfTree.version
    state.frames = tfTree.frames()
    state.tfEdges = tfTree.edges().map((e) => ({
      parent: e.parent,
      child: e.child,
      t: [e.t[0], e.t[1], e.t[2]],
      rpy: quatToRpy(e.q),
      stamp: e.stamp || 0,
      is_static: !!e.is_static,
    }))
  }
}

// ------------------------------------------------------------------ connect

let stopTunnelRefresh: (() => void) | null = null

export function connect(url?: string): void {
  if (url) {
    state.url = url.trim()
    localStorage.setItem('debug_hmi.url', state.url)
  }
  if (stopTunnelRefresh) {
    stopTunnelRefresh()
    stopTunnelRefresh = null
  }
  ros.connect(state.url)
  stopTunnelRefresh = startTunnelTokenRefresh(state.url, (nextUrl) => {
    state.url = nextUrl
    try {
      localStorage.setItem('debug_hmi.url', nextUrl)
    } catch {
      /* ignore */
    }
    ros.replaceUrl(nextUrl)
  })
}

export function disconnect(): void {
  if (stopTunnelRefresh) {
    stopTunnelRefresh()
    stopTunnelRefresh = null
  }
  ros.disconnect()
}

export function topicType(topic: string): string {
  return state.topicTypes[topic] ?? TOPIC_CATALOG[topic] ?? ''
}

let started = false

export function initHmi(): void {
  if (started) return
  started = true
  registerHandlers()

  state.topicNames = Object.keys(TOPIC_CATALOG).sort()
  state.topicTypes = { ...TOPIC_CATALOG }
  state.mutedSources = loadMutedSources()
  Object.assign(state.layers, loadLayers())
  loadDisplays()
  state.plugins = loadPlugins()
  void restorePcdDisplays()
  // 插件默认未订阅；这里只按用户保存的开关恢复
  syncPluginSubscriptions()

  ros.onStatus((status, detail) => {
    state.status = status
    if (status === 'open') {
      state.connectedAt = Date.now()
      state.error = ''
      syncSubscriptions()
      void refreshTopics()
      void refreshMaps()
    }
    if (detail && (status === 'error' || status === 'closed')) state.error = detail
  })

  ros.onLog((e: RosLogEvent) => pushLog(e.level, e.text))

  window.setInterval(statsTick, 500)
  window.addEventListener('beforeunload', () => ros.disconnect())
  if (typeof document !== 'undefined') {
    document.addEventListener('visibilitychange', () => {
      for (const d of state.displays) {
        if (d.enabled && d.source === 'topic') subscribeDisplay(d)
      }
    })
  }
  connect(state.url)
}

// ------------------------------------------------------------------ services

function poseMessage(x: number, y: number, theta: number, frame = 'map'): any {
  const cov = new Array(36).fill(0)
  cov[0] = 0.25
  cov[7] = 0.25
  cov[35] = 0.0685
  return {
    header: { frame_id: frame, stamp: { secs: 0, nsecs: 0 } },
    pose: {
      pose: {
        position: { x, y, z: 0 },
        orientation: { x: 0, y: 0, z: Math.sin(theta / 2), w: Math.cos(theta / 2) },
      },
      covariance: cov,
    },
  }
}

export async function callService(
  name: string,
  args: Record<string, unknown> = {},
  timeout = 15000,
): Promise<any> {
  state.servicePending = true
  try {
    const result = await ros.callService(name, args, timeout)
    state.lastService = `${name} ✓ ${JSON.stringify(result)}`
    pushLog('info', `服务 ${name} → ${JSON.stringify(result)}`)
    return result
  } catch (e) {
    const message = (e as Error).message
    state.lastService = `${name} ✗ ${message}`
    pushLog('error', `服务 ${name} 失败：${message}`)
    throw e
  } finally {
    state.servicePending = false
  }
}

export async function switchSlamMode(mode: 0 | 1): Promise<any> {
  return callService('/slam/mode_switch', { mode })
}

export async function dumpRecorder(): Promise<any> {
  return callService('/slam/dump_recorder', {})
}

export async function stopMapOperation(mapName?: string): Promise<any> {
  return callService('/stop_map_operation', {
    map_name: mapName || state.slam.map_name || 'map',
    map_dir: '',
    map_resolution: 0.05,
    include_unfinished_submaps: false,
  })
}

export async function relocate(mapName: string, x: number, y: number, theta: number): Promise<any> {
  return callService('/relocation', {
    map_name: mapName,
    initial_pose: poseMessage(x, y, theta),
  })
}

function parseCommonServiceBody(res: any): any {
  const raw = res && typeof res === 'object' && 'response' in res ? res.response : res
  if (typeof raw === 'string') {
    try {
      return JSON.parse(raw)
    } catch {
      return null
    }
  }
  return raw && typeof raw === 'object' ? raw : null
}

export async function refreshMaps(): Promise<void> {
  if (state.mapsLoading) return
  state.mapsLoading = true
  try {
    // 前端业务逻辑：通过通用服务 /map/list 获取地图列表，不再由 bridge 读 sqlite。
    const res = await ros.callService('/map/list', { request: '' }, 8000)
    const body = parseCommonServiceBody(res)
    if (!body || body.success === false) {
      throw new Error(body?.message || '读取地图列表失败')
    }
    const data = Array.isArray(body.data) ? body.data : []
    const current = state.slam.map_name || ''
    state.maps = data
      .filter((m: any) => m && m.uuid)
      .map((m: any) => {
        const origin = Array.isArray(m.origin) ? m.origin : [0, 0, 0]
        const uuid = String(m.uuid)
        return {
          id: Number(m.id) || 0,
          name: m.name || '',
          uuid,
          origin_x: Number(origin[0]) || 0,
          origin_y: Number(origin[1]) || 0,
          resolution: Number(m.resolution) || 0.05,
          map_yaml: `/opt/xzrobot/maps/${uuid}/map.yaml`,
          current: !!m.name && m.name === current,
        }
      })
    state.mapsError = ''
  } catch (e) {
    state.mapsError = (e as Error).message
  } finally {
    state.mapsLoading = false
  }
}

export async function switchMap(
  map: MapInfoData,
  x: number,
  y: number,
  theta: number,
): Promise<any> {
  return callService(
    '/switch_map',
    {
      map_name: map.name,
      map_dir: map.map_yaml,
      map_resolution: map.resolution,
      map_origin: [map.origin_x, map.origin_y, 0.0],
      map_negate: false,
      map_occupied_thresh: 0.65,
      map_free_thresh: 0.25,
      initial_pose: poseMessage(x, y, theta),
      vir_obs: '',
    },
    20000,
  )
}

export function publishInitialPose(x: number, y: number, theta: number): void {
  const ok = ros.publish('/initialpose', poseMessage(x, y, theta))
  pushLog(
    ok ? 'info' : 'error',
    ok
      ? `已发布 /initialpose x=${x.toFixed(2)} y=${y.toFixed(2)} yaw=${((theta * 180) / Math.PI).toFixed(1)}°`
      : '发布 /initialpose 失败：连接未就绪',
  )
}

/** 导航点 (与 RViz "2D Nav Goal" 等价): 发 /move_base_simple/goal, 车按导航栈开过去 */
export function publishNavGoal(x: number, y: number, theta: number): void {
  const ok = ros.publish('/move_base_simple/goal', {
    header: { frame_id: 'map' },
    pose: {
      position: { x, y, z: 0 },
      orientation: { x: 0, y: 0, z: Math.sin(theta / 2), w: Math.cos(theta / 2) },
    },
  })
  const deg = ((theta * 180) / Math.PI).toFixed(1)
  pushLog(
    ok ? 'info' : 'error',
    ok ? `已下发导航点 x=${x.toFixed(2)} y=${y.toFixed(2)} yaw=${deg}°` : '下发导航点失败：连接未就绪',
  )
}

// ------------------------------------------------------------------ misc

/** 进入地图点选模式：选择插件功能后，在地图上点击/拖动标注再弹窗确认 */
export function startPoseTool(tool: PoseTool): void {
  cancelPoseTool()
  clearMeasure()
  state.poseTool = tool
  state.estimating = true
  pushLog('info', poseToolBanner(tool))
}

export function cancelPoseTool(): void {
  state.poseTool = null
  state.pendingPose = null
  state.estimating = false
}

export function setPendingPose(pose: PendingPose | null): void {
  if (pose) {
    clearMeasure()
    state.pendingPose = pose
    state.estimating = true
  } else {
    state.pendingPose = null
    if (!state.poseTool) state.estimating = false
  }
}

/** 地图点选松手后弹窗确认，确认才下发 /initialpose、/relocation 或导航目标点 */
export async function confirmActivePoseTool(): Promise<void> {
  const tool = state.poseTool
  const pose = state.pendingPose
  if (!tool || !pose) return
  const mapName = state.slam.map_name
  const preview = formatPoseToolConfirm(tool, pose, mapName)
  if (!preview.ok) {
    pushLog('warn', preview.reason)
    cancelPoseTool()
    return
  }
  if (!window.confirm(preview.text)) {
    cancelPoseTool()
    return
  }
  if (tool === 'initialpose') {
    publishInitialPose(pose.x, pose.y, pose.theta)
  } else if (tool === 'navgoal') {
    publishNavGoal(pose.x, pose.y, pose.theta)
  } else {
    try {
      await relocate(mapName, pose.x, pose.y, pose.theta)
    } catch {
      /* 已写入日志 */
    }
  }
  cancelPoseTool()
}

// ------------------------------------------------------------------ measure

function resetMeasureData(): void {
  state.measure.a = null
  state.measure.b = null
  state.measure.points = []
  state.measureDistance = 0
  state.measureHorizontal = 0
  state.measureDz = 0
  state.measureArea = 0
  state.measurePerimeter = 0
}

export function toggleMeasure(): void {
  if (state.measure.active) {
    clearMeasure()
    return
  }
  cancelPoseTool()
  state.measure.active = true
  state.measure.mode = 'distance'
  resetMeasureData()
  pushLog('info', '测距：在地图/点云上点两个点（Esc 取消）')
}

export function setMeasureMode(mode: MeasureMode): void {
  if (!state.measure.active) return
  state.measure.mode = mode
  resetMeasureData()
  pushLog('info', mode === 'area' ? '面积：依次点击至少 3 个点（Esc 取消）' : '测距：点击两个点（Esc 取消）')
}

export function clearMeasure(): void {
  state.measure.active = false
  resetMeasureData()
}

export function undoMeasurePoint(): void {
  if (!state.measure.active) return
  if (state.measure.mode === 'area') {
    state.measure.points.pop()
    const { area, perimeter } = polygonAreaPerimeter(state.measure.points)
    state.measureArea = area
    state.measurePerimeter = perimeter
    return
  }
  if (state.measure.b) {
    state.measure.b = null
    state.measureDistance = 0
    state.measureHorizontal = 0
    state.measureDz = 0
  } else {
    state.measure.a = null
  }
}

export function setMeasurePoint(x: number, y: number, z = 0): void {
  if (!state.measure.active) return
  const p: MeasurePoint = { x, y, z }
  if (state.measure.mode === 'area') {
    if (state.measure.points.length >= 32) return
    state.measure.points.push(p)
    const { area, perimeter } = polygonAreaPerimeter(state.measure.points)
    state.measureArea = area
    state.measurePerimeter = perimeter
    return
  }
  if (!state.measure.a || state.measure.b) {
    state.measure.a = p
    state.measure.b = null
    state.measureDistance = 0
    state.measureHorizontal = 0
    state.measureDz = 0
    return
  }
  state.measure.b = p
  const dx = x - state.measure.a.x
  const dy = y - state.measure.a.y
  const dz = z - state.measure.a.z
  state.measureDistance = Math.hypot(dx, dy, dz)
  state.measureHorizontal = Math.hypot(dx, dy)
  state.measureDz = dz
}

export function selectRawTopic(topic: string): void {
  state.rawTopic = topic
  state.rawText = ''
  state.rawTime = 0
}

export function viewFit(): void {
  state.view.fit++
}

export function viewTop(): void {
  state.view.top++
}

export function viewShot(): void {
  state.view.shot++
}
