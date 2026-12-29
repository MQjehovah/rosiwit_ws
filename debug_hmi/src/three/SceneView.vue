<template>
  <div
    ref="host"
    class="viewport"
    :class="{ estimating: state.estimating, measuring: state.measure.active, probing: probeActive }"
  >
    <div class="hud hud-tl">
      <span class="chip">FPS {{ state.fps.toFixed(0) }}</span>
      <span v-if="displayCount" class="chip">{{ displayCount }} 个显示项</span>
      <span v-if="state.totalBytes" class="chip mono">流量 {{ trafficText }}</span>
    </div>
    <div class="hud hud-tr">
      <span class="chip">{{ sourceShort }}</span>
      <span class="chip mono">
        xyz {{ state.robot.x.toFixed(2) }} {{ state.robot.y.toFixed(2) }} {{ state.robot.z.toFixed(2) }}
      </span>
      <span class="chip mono">
        rpy {{ deg(state.robot.roll) }} {{ deg(state.robot.pitch) }} {{ deg(state.robot.yaw) }}°
      </span>
    </div>
    <div class="hud hud-bl">拖动旋转 · 右键平移 · 滚轮缩放</div>
    <div v-if="state.estimating" class="estimate-banner">
      {{ poseBanner }}
    </div>
    <div v-if="noSources" class="empty-hint">
      在左侧「话题」里添加要订阅的话题
    </div>
    <div v-if="state.measure.active || state.measure.a || state.measure.points.length" class="hud hud-measure">
      <template v-if="state.measure.mode === 'distance'">
        <span v-if="!state.measure.a" class="chip">测距：点第一个点</span>
        <span v-else-if="!state.measure.b" class="chip">测距：点第二个点</span>
        <span v-else class="chip accent">
          空间 {{ state.measureDistance.toFixed(2) }} m · 水平
          {{ state.measureHorizontal.toFixed(2) }} m · Δz {{ state.measureDz.toFixed(2) }} m
        </span>
        <button v-if="state.measure.a" class="chip-btn" @click="copyMeasurePoint(state.measure.a, 'A')">
          复制A
        </button>
        <button v-if="state.measure.b" class="chip-btn" @click="copyMeasurePoint(state.measure.b, 'B')">
          复制B
        </button>
      </template>
      <template v-else>
        <span v-if="state.measure.points.length < 3" class="chip">
          面积：已点 {{ state.measure.points.length }} 个点（至少 3 个）
        </span>
        <span v-else class="chip accent">
          面积 {{ state.measureArea.toFixed(2) }} m² · 周长
          {{ state.measurePerimeter.toFixed(2) }} m · {{ state.measure.points.length }} 点
        </span>
        <button
          class="chip-btn"
          :disabled="state.measure.points.length < 3"
          @click="copyMeasurePolygon"
        >
          复制点
        </button>
      </template>
      <button
        v-if="state.measure.active"
        class="chip-btn"
        @click="setMeasureMode(state.measure.mode === 'distance' ? 'area' : 'distance')"
      >
        {{ state.measure.mode === 'distance' ? '面积模式' : '测距模式' }}
      </button>
      <button v-if="state.measure.active" class="chip-btn" @click="undoMeasurePoint">撤销</button>
      <button v-if="state.measure.active" class="chip-btn" @click="clearMeasure">清除</button>
    </div>

    <div v-if="probeInfo" class="probe-card">
      <div class="probe-head">
        <span>空间探针 · {{ probeInfo.topic }}</span>
        <button class="chip-btn" @click="clearProbe">×</button>
      </div>
      <div class="probe-body mono">
        <div v-for="row in probeFrameRows" :key="row.frame" class="probe-coord">
          <span class="probe-frame">{{ row.frame }}</span>
          <span class="probe-xyz">{{ row.pt ? row.text : '—' }}</span>
          <button class="chip-btn" :disabled="!row.pt" @click="copyText(row.text, row.frame)">复制</button>
        </div>
        <div v-if="probeInfo.index >= 0">point #{{ probeInfo.index }} · frame {{ probeInfo.localFrame || '—' }}</div>
        <div v-if="probeInfo.intensity !== null">
          强度 / w: {{ probeInfo.intensity.toFixed(3) }}
          <template v-if="probeInfo.colorMode"> · 着色 {{ probeInfo.colorMode }}</template>
        </div>
        <div v-if="probeInfo.grid">
          栅格 {{ probeInfo.grid.topic }}: [{{ probeInfo.grid.ix }}, {{ probeInfo.grid.iy }}] ·
          {{ probeInfo.grid.label }} ({{ probeInfo.grid.value }})
        </div>
        <div v-if="probeInfo.grid">
          res {{ probeInfo.grid.resolution }} m · origin {{ probeInfo.grid.ox.toFixed(2) }}, {{ probeInfo.grid.oy.toFixed(2) }}
        </div>
      </div>
    </div>

    <div v-if="previewImageData" class="image-preview" @click.self="closeImagePreview">
      <div class="image-card">
        <div class="image-head">
          <span>{{ state.previewImage }}</span>
          <button class="chip-btn" @click="closeImagePreview">关闭</button>
        </div>
        <img :src="previewImageData.url" :alt="state.previewImage" />
      </div>
    </div>

    <div class="view-toolbar">
      <button title="顶视 (T)" @click="topView">顶视</button>
      <button title="适配内容 (F)" @click="fitView">适配</button>
      <button :class="{ on: state.view.follow }" title="跟随机器人" @click="toggleFollow">跟随</button>
      <button :class="{ on: state.measure.active }" title="测距 (M)" @click="toggleMeasure">测距</button>
      <button :class="{ on: probeActive }" title="空间探针：点击查询点云 xyz / 强度 w / 栅格" @click="toggleProbe">探针</button>
      <button title="截图" @click="screenshot">截图</button>
    </div>
  </div>
</template>

<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref, watch } from 'vue'
import * as THREE from 'three'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import { topViewPose } from './viewMath'
import {
  bridge,
  cancelPoseTool,
  clearMeasure,
  closeImagePreview,
  confirmActivePoseTool,
  emitTopicCloud,
  emitTopicGrid,
  getPcdCloud,
  onTopicCloud,
  onTopicGrid,
  pushLog,
  recordCloudMeta,
  ros,
  setMeasureMode,
  setMeasurePoint,
  setPendingPose,
  state,
  tfTree,
  toggleMeasure,
  undoMeasurePoint,
  type DisplayItem,
  type MeasurePoint,
} from '../ros/app'
import { poseToolBanner } from '../ros/poseTool'
import { loadGridCache, saveGridCache } from '../ros/gridCache'
import {
  loadDisplayCloudCache,
  loadDisplayGridCache,
  saveDisplayCloudCache,
  saveDisplayGridCache,
} from '../ros/topicCache'
import { laserToCloud, type CloudData, type GridData } from '../ros/decode'
import { quatToRpy } from '../ros/tf'
import { transformPoint } from '../ros/coords'
import {
  applyTransform,
  GridMapLayer,
  NavActualPathBuffer,
  NavDebugLayer,
  PathLayer,
  PointCloudLayer,
  RobotLayer,
  TfLayer,
  TrailLayer,
} from './layers'

const host = ref<HTMLDivElement | null>(null)

let renderer: THREE.WebGLRenderer | null = null
let scene: THREE.Scene | null = null
let camera: THREE.PerspectiveCamera | null = null
let controls: OrbitControls | null = null
let raf = 0
let resizeObserver: ResizeObserver | null = null
let floorGrid: THREE.GridHelper | null = null
let originAxes: THREE.AxesHelper | null = null
let groundZ = 0
let appliedGroundZ = NaN

/** 本地 PCD 文件不再单独占用固定图层，全部作为显示项渲染 */
const robotLayer = new RobotLayer()
const tfLayer = new TfLayer()
const trailLayer = new TrailLayer(0x38bdf8)
const navDebugLayer = new NavDebugLayer()
const navActualPath = new NavActualPathBuffer()

interface DynamicLayer {
  renderer: string
  layer: PointCloudLayer | GridMapLayer | PathLayer
}

const dynamicLayers = new Map<string, DynamicLayer>()
const lastGrid = new Map<string, GridData>()
/** 最近一帧话题点云：切着色模式 / 手动抓取后没有新帧时也能立即重上色 */
const lastTopicCloud = new Map<string, CloudData>()

// 前端最后一帧缓存（IndexedDB）：显示项勾选“缓存”时保存，重启后先恢复本机缓存
type PendingCacheSave =
  | { kind: 'cloud'; cloud: CloudData }
  | { kind: 'grid'; grid: GridData }
const cacheSaveTimers = new Map<string, number>()
const pendingCacheSaves = new Map<string, PendingCacheSave>()
let cacheRestoreStarted = false

function scheduleDisplayCacheSave(id: string, payload: PendingCacheSave): void {
  const d = state.displays.find((x) => x.id === id)
  if (!d || !d.cacheLast) return
  pendingCacheSaves.set(id, payload)
  if (cacheSaveTimers.has(id)) return
  const timer = window.setTimeout(() => {
    cacheSaveTimers.delete(id)
    const data = pendingCacheSaves.get(id)
    pendingCacheSaves.delete(id)
    const cur = state.displays.find((x) => x.id === id)
    if (!data || !cur || !cur.cacheLast) return
    if (data.kind === 'cloud') void saveDisplayCloudCache(id, data.cloud)
    else void saveDisplayGridCache(id, data.grid)
  }, 800)
  cacheSaveTimers.set(id, timer)
}

function cacheCloudForTopic(topic: string, cloud: CloudData): void {
  for (const d of state.displays) {
    if (d.topic !== topic || d.source !== 'topic' || !d.cacheLast) continue
    if (d.renderer === 'points' || d.renderer === 'laser') {
      scheduleDisplayCacheSave(d.id, { kind: 'cloud', cloud })
    }
  }
}

function cacheGridForTopic(topic: string, grid: GridData): void {
  for (const d of state.displays) {
    if (d.topic !== topic || d.source !== 'topic' || !d.cacheLast || d.renderer !== 'grid') continue
    scheduleDisplayCacheSave(d.id, { kind: 'grid', grid })
  }
}

/** 刚勾选缓存时，把当前内存里的最后一帧立即写入本机缓存 */
function syncCachedDisplays(): void {
  for (const d of state.displays) {
    if (d.source !== 'topic' || !d.cacheLast) continue
    if (d.renderer === 'points' || d.renderer === 'laser') {
      const cloud = lastTopicCloud.get(d.topic)
      if (cloud) scheduleDisplayCacheSave(d.id, { kind: 'cloud', cloud })
    } else if (d.renderer === 'grid') {
      const grid = lastGrid.get(d.topic)
      if (grid) scheduleDisplayCacheSave(d.id, { kind: 'grid', grid })
    }
  }
}

async function restoreDisplayCaches(): Promise<void> {
  if (cacheRestoreStarted || !scene || !state.displays.length) return
  cacheRestoreStarted = true
  let restored = 0
  const targets = state.displays.filter((d) => d.source === 'topic' && d.cacheLast)
  for (const d of targets) {
    if (d.renderer === 'points' || d.renderer === 'laser') {
      const cloud = await loadDisplayCloudCache(d.id)
      if (!cloud) continue
      lastTopicCloud.set(d.topic, cloud)
      recordCloudMeta(d.topic, cloud)
      if (d.enabled && d.visible) renderTopicCloud(d, cloud)
      restored++
    } else if (d.renderer === 'grid') {
      const grid = await loadDisplayGridCache(d.id)
      if (!grid) continue
      lastGrid.set(d.topic, grid)
      state.pointCounts[d.topic] = grid.width * grid.height
      if (d.enabled && d.visible) {
        const entry = ensureDynamic(d.topic, 'grid')
        if (entry && entry.layer instanceof GridMapLayer) {
          entry.layer.update(grid)
          entry.layer.setVisible(true)
        }
        if (d.topic === '/map') {
          state.gridCells = grid.width * grid.height
          state.gridTime = Date.now()
          state.gridFromCache = true
        }
      }
      restored++
    }
  }
  if (restored) pushLog('info', `已从前端缓存恢复 ${restored} 个显示项`)
}
/** 已经上传到 GPU 的 (positions, colorMode)，避免拖点大小/改颜色时重复上传几十万点 */
const appliedClouds = new Map<string, { positions: Float32Array; mode: string; color: string }>()
const warnedIntensity = new Set<string>()

const pendingGroup = new THREE.Group()
const groundPlane = new THREE.Plane(new THREE.Vector3(0, 0, 1), 0)
const raycaster = new THREE.Raycaster()

/**
 * 机器人 base_footprint 的 z 不一定等于 0（设备 TF map→base_footprint 约 0.16m）。
 * 2D 栅格、地面网格、轨迹、路径和导航叠加层都统一跟随这个地面高度，
 * 避免地图/路径与地面网格、机器人本体分层。
 */
function applyGroundZ(z: number): void {
  if (!Number.isFinite(z)) return
  if (Number.isFinite(appliedGroundZ) && Math.abs(appliedGroundZ - z) < 0.0005) {
    groundZ = z
    return
  }
  groundZ = z
  appliedGroundZ = z
  if (floorGrid) floorGrid.position.z = z - 0.005
  if (originAxes) originAxes.position.z = z + 0.03
  groundPlane.constant = -z
  trailLayer.object.position.z = z
  navDebugLayer.object.position.z = z
  for (const entry of dynamicLayers.values()) {
    if (entry.layer instanceof GridMapLayer) {
      entry.layer.object.position.z = z
    } else if (entry.layer instanceof PathLayer && entry.layer.object.userData.mapGround) {
      entry.layer.object.position.z = z
    }
  }
}

const measureGroup = new THREE.Group()
const MAX_MEASURE_DOTS = 32
const measureLineGeom = new THREE.BufferGeometry()
measureLineGeom.setAttribute(
  'position',
  new THREE.BufferAttribute(new Float32Array((MAX_MEASURE_DOTS + 1) * 3), 3),
)
measureLineGeom.setDrawRange(0, 0)
const measureLine = new THREE.Line(
  measureLineGeom,
  new THREE.LineDashedMaterial({ color: 0xfbbf24, dashSize: 0.35, gapSize: 0.2 }),
)
const measureDotGeom = new THREE.RingGeometry(0.12, 0.2, 24)
const measureDotMaterial = new THREE.MeshBasicMaterial({ color: 0xfbbf24, side: THREE.DoubleSide })
const measureDots = Array.from({ length: MAX_MEASURE_DOTS }, () => {
  const dot = new THREE.Mesh(measureDotGeom, measureDotMaterial)
  dot.visible = false
  return dot
})
measureGroup.add(measureLine, ...measureDots)
measureGroup.visible = false

const probeActive = ref(false)
const probeGroup = new THREE.Group()
const probeDot = new THREE.Mesh(
  new THREE.SphereGeometry(0.1, 12, 8),
  new THREE.MeshBasicMaterial({ color: 0xfbbf24, depthTest: false }),
)
probeDot.renderOrder = 10
probeGroup.add(probeDot)
probeGroup.visible = false

interface ProbeGridInfo {
  topic: string
  ix: number
  iy: number
  value: number
  label: string
  resolution: number
  ox: number
  oy: number
}

interface ProbeInfo {
  topic: string
  x: number
  y: number
  z: number
  local: [number, number, number]
  localFrame: string
  index: number
  intensity: number | null
  colorMode: string
  grid: ProbeGridInfo | null
}

const probeInfo = ref<ProbeInfo | null>(null)
let lastStatsPublish = 0

const probeFrameRows = computed(() => {
  const info = probeInfo.value
  if (!info) return []
  void state.tfVersion
  const mapPt = { x: info.x, y: info.y, z: info.z }
  const candidates = ['map', 'odom', 'base_link', 'lidar']
  if (info.localFrame) candidates.push(info.localFrame)
  const frames = Array.from(
    new Set(
      candidates.filter(
        (f) => f === 'map' || f === info.localFrame || state.frames.includes(f),
      ),
    ),
  ).slice(0, 6)
  return frames.map((frame) => {
    const pt = transformPoint(mapPt, frame, 'map', tfTree)
    return {
      frame,
      pt,
      text: pt ? `${pt.x.toFixed(4)} ${pt.y.toFixed(4)} ${pt.z.toFixed(4)}` : '',
    }
  })
})

async function copyText(text: string, label: string): Promise<void> {
  if (!text) return
  try {
    await navigator.clipboard.writeText(text)
    pushLog('info', `已复制 ${label} 坐标：${text}`)
  } catch (e) {
    pushLog('warn', `复制失败：${(e as Error).message}`)
  }
}

function copyMeasurePoint(point: MeasurePoint, label: string): void {
  void copyText(
    `${point.x.toFixed(4)} ${point.y.toFixed(4)} ${point.z.toFixed(4)}`,
    `测点 ${label} (map)`,
  )
}

function copyMeasurePolygon(): void {
  const text = state.measure.points
    .map((p, i) => `${i + 1}: ${p.x.toFixed(4)}, ${p.y.toFixed(4)}, ${p.z.toFixed(4)}`)
    .join('\n')
  void copyText(text, '测量多边形 (map)')
}

const unsubs: Array<() => void> = []
const warned = new Set<string>()

let userMoved = false
let autoCentered = false
let lastRobotPose = { x: Number.NaN, y: Number.NaN }
let lastRobotPublish = 0
let lastTrail = 0
let frameCounter = 0
let fpsTime = performance.now()
let frameCache: string[] = []
let frameCacheVersion = -1

function currentFrames(): string[] {
  if (frameCacheVersion !== tfTree.version) {
    frameCacheVersion = tfTree.version
    frameCache = tfTree.frames()
  }
  return frameCache
}

const displayCount = computed(() => state.displays.filter((d) => d.enabled && d.visible).length)

const previewImageData = computed(() => (state.previewImage ? state.images[state.previewImage] : null))

/** 没有任何显示项 */
const noSources = computed(() => state.displays.length === 0)

const trafficText = computed(() => {
  const rate = state.totalRate
  const rateText =
    rate >= 1024 * 1024 ? `${(rate / 1048576).toFixed(2)} MB/s` : `${(rate / 1024).toFixed(2)} KB/s`
  const total = state.totalBytes
  const totalText =
    total >= 1024 * 1024 ? `${(total / 1048576).toFixed(2)} MB` : `${(total / 1024).toFixed(2)} KB`
  return `${rateText} · ${totalText}`
})

const sourceShort = computed(() => state.robot.source.replace('TF map→', 'TF '))
const poseBanner = computed(() => (state.poseTool ? poseToolBanner(state.poseTool) : ''))

function deg(rad: number): string {
  return ((rad * 180) / Math.PI).toFixed(1)
}

function toggleFollow(): void {
  state.view.follow = !state.view.follow
}

function warnOnce(key: string, text: string): void {
  if (warned.has(key)) return
  warned.add(key)
  pushLog('warn', text)
}

function placeInMap(object: THREE.Object3D, frame: string): void {
  if (!frame || frame === 'map' || frame === 'world') {
    object.position.set(0, 0, 0)
    object.quaternion.identity()
    return
  }
  let tf = tfTree.lookup('map', frame)
  if (!tf && frame === 'vanjee_lidar') {
    // 万集驱动把点云去旋转成"重力对齐"系, 但 frame_id 仍是 vanjee_lidar,
    // 而 TF 树里只有 lidar(物理安装角 39°). 直接查会失败, 点云会停在原点不旋转.
    // 点云原点=雷达位置, 姿态=重力对齐(与 base_link 一致): 用 lidar 的平移 + base_link 的旋转.
    const lidar = tfTree.lookup('map', 'lidar')
    const base = tfTree.lookup('map', 'base_link')
    if (lidar && base) tf = { parent: 'map', child: frame, t: lidar.t, q: base.q }
  }
  if (tf) applyTransform(object, tf)
}

function buildMarker(): void {
  const ring = new THREE.Mesh(
    new THREE.RingGeometry(0.38, 0.5, 40),
    new THREE.MeshBasicMaterial({ color: 0xfbbf24, side: THREE.DoubleSide, transparent: true, opacity: 0.9 }),
  )
  const disc = new THREE.Mesh(
    new THREE.CircleGeometry(0.08, 16),
    new THREE.MeshBasicMaterial({ color: 0xfbbf24 }),
  )
  const arrow = new THREE.Mesh(
    new THREE.ConeGeometry(0.16, 0.65, 4),
    new THREE.MeshBasicMaterial({ color: 0xfbbf24 }),
  )
  arrow.rotation.z = -Math.PI / 2
  arrow.position.set(0.75, 0, 0)
  pendingGroup.add(ring, disc, arrow)
  pendingGroup.visible = false
}

// ---------------------------------------------------------------- dynamic layers

function hexColor(value: string): number {
  const c = new THREE.Color(value)
  return c.getHex()
}

function heightColors(positions: Float32Array): Float32Array {
  const n = positions.length / 3
  const out = new Float32Array(n * 3)
  let zmin = Infinity
  let zmax = -Infinity
  for (let i = 2; i < positions.length; i += 3) {
    const z = positions[i]
    if (z < zmin) zmin = z
    if (z > zmax) zmax = z
  }
  const span = zmax - zmin || 1
  for (let i = 0; i < n; i++) {
    const t = (positions[i * 3 + 2] - zmin) / span
    // 蓝(0.66) -> 青 -> 绿 -> 黄 -> 红(0)
    const h = 0.66 * (1 - t)
    const s = 0.85
    const l = 0.52
    const q = l < 0.5 ? l * (1 + s) : l + s - l * s
    const p = 2 * l - q
    const hue = (x: number): number => {
      let v = x
      if (v < 0) v += 1
      if (v > 1) v -= 1
      if (v < 1 / 6) return p + (q - p) * 6 * v
      if (v < 1 / 2) return q
      if (v < 2 / 3) return p + (q - p) * (2 / 3 - v) * 6
      return p
    }
    out[i * 3] = hue(h + 1 / 3)
    out[i * 3 + 1] = hue(h)
    out[i * 3 + 2] = hue(h - 1 / 3)
  }
  return out
}

function disposeDynamic(topic: string): void {
  const entry = dynamicLayers.get(topic)
  if (!entry) return
  if (scene) scene.remove(entry.layer.object)
  if (entry.layer instanceof PointCloudLayer) entry.layer.dispose()
  else if (entry.layer instanceof PathLayer) entry.layer.dispose()
  else entry.layer.clear()
  dynamicLayers.delete(topic)
  lastTopicCloud.delete(topic)
  appliedClouds.delete(topic)
}

function ensureDynamic(topic: string, rendererKind: string): DynamicLayer | null {
  const existing = dynamicLayers.get(topic)
  if (existing && existing.renderer === rendererKind) return existing
  if (existing) disposeDynamic(topic)
  appliedClouds.delete(topic)
  const d = state.displays.find((x) => x.topic === topic)
  let layer: PointCloudLayer | GridMapLayer | PathLayer
  if (rendererKind === 'grid') layer = new GridMapLayer()
  else if (rendererKind === 'path' || rendererKind === 'polygon') layer = new PathLayer(hexColor(d?.color || '#38bdf8'), 0.9)
  else if (rendererKind === 'points' || rendererKind === 'laser') {
    layer = new PointCloudLayer({
      size: d?.pointSize || 0.08,
      color: hexColor(d?.color || '#38bdf8'),
      opacity: 0.95,
    })
    layer.setViewport(
      host.value?.clientHeight || 900,
      camera?.fov ?? 55,
      renderer?.getPixelRatio() ?? 1,
    )
  } else {
    return null
  }
  const entry = { renderer: rendererKind, layer }
  if (layer instanceof GridMapLayer) layer.object.position.z = groundZ
  dynamicLayers.set(topic, entry)
  if (scene) scene.add(layer.object)
  return entry
}

/** 按显示项当前着色模式生成顶点色；null = 用条目颜色平涂 */
function cloudColors(d: { colorMode: string }, cloud: CloudData): Float32Array | null {
  if (d.colorMode === 'intensity') return cloud.colors
  if (d.colorMode === 'height' && cloud.count <= 1500000) return heightColors(cloud.positions)
  return null
}

function warnMissingIntensity(d: {
  id: string
  topic: string
  source: string
  type?: string
  renderer?: string
}): void {
  const key = `${d.source}:${d.id}`
  if (warnedIntensity.has(key)) return
  warnedIntensity.add(key)
  const laser = d.renderer === 'laser' || !!d.type?.includes('LaserScan')
  pushLog(
    'warn',
    `${d.topic}：没有 intensity 通道，无法按「强度/持久度」着色。` +
      (d.source === 'pcd'
        ? '该 PCD 不含 intensity 字段；若这是旧缓存，请重新选择文件。'
        : laser
          ? '该 LaserScan 没有 intensities，或设备端 debug_bridge 尚未更新到支持激光强度的版本。'
          : '请确认设备上的 debug_bridge 已更新到 v4（2026-11-24 之后，带 CloudFrame.intensity），且点云本身带 intensity 字段。'),
  )
}

function syncDisplayLayers(): void {
  const alive = new Set(state.displays.map((d) => d.topic))
  for (const topic of [...dynamicLayers.keys()]) {
    if (!alive.has(topic)) disposeDynamic(topic)
  }
  for (const d of state.displays) {
    const entry = ensureDynamic(d.topic, d.renderer)
    if (!entry) continue
    entry.layer.setVisible(d.enabled && d.visible)
    if (!d.enabled && !d.cacheLast) {
      if (entry.layer instanceof PointCloudLayer || entry.layer instanceof GridMapLayer || entry.layer instanceof PathLayer) {
        entry.layer.clear()
      }
      lastTopicCloud.delete(d.topic)
      lastGrid.delete(d.topic)
      appliedClouds.delete(d.topic)
      continue
    }
    if (entry.layer instanceof PointCloudLayer) {
      entry.layer.setSize(d.pointSize)
      const cloud = d.source === 'pcd' ? getPcdCloud(d.id) : lastTopicCloud.get(d.topic)
      if (cloud) {
        if (d.colorMode === 'intensity' && !cloud.colors) warnMissingIntensity(d)
        else if (cloud.colors) warnedIntensity.delete(`${d.source}:${d.id}`)
        const colors = cloudColors(d, cloud)
        const prev = appliedClouds.get(d.topic)
        if (!prev || prev.positions !== cloud.positions || prev.mode !== d.colorMode) {
          entry.layer.setPoints(cloud.positions, colors)
          appliedClouds.set(d.topic, {
            positions: cloud.positions,
            mode: d.colorMode,
            color: d.color,
          })
        }
        if (!colors) entry.layer.setColor(hexColor(d.color))
        entry.layer.setVisible(d.enabled && d.visible)
        placeInMap(entry.layer.object, cloud.frame || 'map')
      } else if (d.source === 'pcd') {
        entry.layer.clear()
        entry.layer.setVisible(false)
      } else {
        entry.layer.setColor(hexColor(d.color))
      }
    } else if (entry.layer instanceof PathLayer) {
      entry.layer.setColor(hexColor(d.color))
    } else if (entry.layer instanceof GridMapLayer) {
      const cached = lastGrid.get(d.topic)
      if (cached) entry.layer.update(cached)
    }
  }
}

// ---------------------------------------------------------------- topic frames

function renderTopicCloud(
  d: {
    id: string
    topic: string
    type?: string
    source: string
    renderer: string
    enabled: boolean
    visible: boolean
    colorMode: string
    color: string
    pointSize: number
  },
  cloud: CloudData,
): void {
  const entry = ensureDynamic(d.topic, d.renderer)
  if (!entry || !(entry.layer instanceof PointCloudLayer)) return
  if (d.colorMode === 'intensity' && !cloud.colors) warnMissingIntensity(d)
  else if (cloud.colors) warnedIntensity.delete(`${d.source}:${d.id}`)
  // intensity: 用服务端/解码器带来的标量着色 (2D 激光自动拉伸, 点云固定 0~255 色标);
  // height: 本地按 z 上色; flat: 用条目颜色.
  const colors = cloudColors(d, cloud)
  entry.layer.setPoints(cloud.positions, colors)
  appliedClouds.set(d.topic, { positions: cloud.positions, mode: d.colorMode, color: d.color })
  if (!colors) entry.layer.setColor(hexColor(d.color))
  entry.layer.setSize(d.pointSize)
  entry.layer.setVisible(d.enabled && d.visible)
  placeInMap(entry.layer.object, cloud.frame || 'map')
  recordCloudMeta(d.topic, cloud)
}

function applyTopicCloud(topic: string, cloud: CloudData): void {
  const d = state.displays.find((x) => x.topic === topic)
  if (!d || !d.enabled || d.renderer !== 'points') return
  lastTopicCloud.set(topic, cloud)
  renderTopicCloud(d, cloud)
  cacheCloudForTopic(topic, cloud)
}

function applyTopicGrid(topic: string, grid: GridData): void {
  const d = state.displays.find((x) => x.topic === topic)
  if (!d || !d.enabled || d.renderer !== 'grid') return
  const entry = ensureDynamic(topic, 'grid')
  if (!entry || !(entry.layer instanceof GridMapLayer)) return
  entry.layer.update(grid)
  entry.layer.setVisible(d.enabled && d.visible)
  lastGrid.set(topic, grid)
  state.pointCounts[topic] = grid.width * grid.height
  cacheGridForTopic(topic, grid)
  if (topic === '/map') {
    state.gridCells = grid.width * grid.height
    state.gridTime = Date.now()
    state.gridFromCache = false
    void saveGridCache(grid).catch(() => {
      /* 缓存失败不影响显示 */
    })
  }
}

function applyTopicLaser(l: {
  stream: string
  frame: string
  stamp?: number
  ranges: Float32Array
  intensities?: Float32Array | null
  angle_min: number
  angle_increment: number
  range_min: number
  range_max: number
}): void {
  const d = state.displays.find((x) => x.topic === l.stream)
  if (!d || !d.enabled || d.renderer !== 'laser') return
  const cloud = laserToCloud(l, { z: 0.15 })
  if (!cloud) return
  lastTopicCloud.set(l.stream, cloud)
  renderTopicCloud(d, cloud)
  cacheCloudForTopic(l.stream, cloud)
}

function applyTopicPath(p: { stream: string; frame: string; poses: Array<{ x: number; y: number; z: number }> }): void {
  const d = state.displays.find((x) => x.topic === p.stream)
  if (!d || !d.enabled || d.renderer !== 'path') return
  const entry = ensureDynamic(p.stream, 'path')
  if (!entry || !(entry.layer instanceof PathLayer)) return
  const positions = new Float32Array(p.poses.length * 3)
  p.poses.forEach((q, i) => {
    positions[i * 3] = q.x
    positions[i * 3 + 1] = q.y
    positions[i * 3 + 2] = q.z
  })
  entry.layer.setPoints(positions)
  entry.layer.setColor(hexColor(d.color))
  entry.layer.setVisible(d.enabled && d.visible)
  placeInMap(entry.layer.object, p.frame)
  const mapGround = !p.frame || p.frame === 'map' || p.frame === 'world'
  entry.layer.object.userData.mapGround = mapGround
  if (mapGround) entry.layer.object.position.z = groundZ
}

function applyTopicPolygon(p: { stream: string; frame: string; xy: Float32Array }): void {
  const d = state.displays.find((x) => x.topic === p.stream)
  if (!d || !d.enabled || d.renderer !== 'polygon') return
  const n = Math.floor(p.xy.length / 2)
  if (n < 2) return
  const entry = ensureDynamic(p.stream, 'polygon')
  if (!entry || !(entry.layer instanceof PathLayer)) return
  const positions = new Float32Array((n + 1) * 3)
  for (let i = 0; i < n; i++) {
    positions[i * 3] = p.xy[i * 2]
    positions[i * 3 + 1] = p.xy[i * 2 + 1]
    positions[i * 3 + 2] = 0.02
  }
  positions[n * 3] = p.xy[0]
  positions[n * 3 + 1] = p.xy[1]
  positions[n * 3 + 2] = 0.02
  entry.layer.setPoints(positions)
  entry.layer.setColor(hexColor(d.color))
  entry.layer.setVisible(d.enabled && d.visible)
  placeInMap(entry.layer.object, p.frame)
  const mapGround = !p.frame || p.frame === 'map' || p.frame === 'world'
  entry.layer.object.userData.mapGround = mapGround
  if (mapGround) entry.layer.object.position.z = groundZ
}

function bindTopics(): void {
  unsubs.push(bridge.onCloud((topic, cloud) => applyTopicCloud(topic, cloud)))
  unsubs.push(bridge.onGrid((topic, grid) => applyTopicGrid(topic, grid)))
  unsubs.push(bridge.onLaser((l) => applyTopicLaser(l)))
  unsubs.push(bridge.onPath((p) => applyTopicPath(p)))
  unsubs.push(bridge.onPolygon((p) => applyTopicPolygon(p)))
  unsubs.push(onTopicCloud((topic, cloud) => applyTopicCloud(topic, cloud)))
  unsubs.push(onTopicGrid((topic, grid) => applyTopicGrid(topic, grid)))
}

function applyVisibility(): void {
  // 机器人本体只依赖 TF，常显示
  robotLayer.setVisible(true)
  robotLayer.setFootprintVisible(true)
  trailLayer.setVisible(state.layers.trail)
  tfLayer.object.visible = state.layers.tf
  for (const d of state.displays) {
    const entry = dynamicLayers.get(d.topic)
    if (entry) entry.layer.setVisible(d.enabled && d.visible)
  }
}

// ---------------------------------------------------------------- interactions

function syncMeasure(): void {
  const { active, mode, a, b, points } = state.measure
  const shown = mode === 'area' ? points : a ? (b ? [a, b] : [a]) : []
  measureGroup.visible = active && shown.length > 0
  measureDots.forEach((dot, i) => {
    const p = shown[i]
    dot.visible = !!p
    if (p) dot.position.set(p.x, p.y, p.z + 0.04)
  })
  const pos = measureLineGeom.getAttribute('position') as THREE.BufferAttribute
  let n = 0
  if (mode === 'distance') {
    if (a && b) {
      pos.setXYZ(0, a.x, a.y, a.z + 0.02)
      pos.setXYZ(1, b.x, b.y, b.z + 0.02)
      n = 2
    }
  } else if (points.length >= 2) {
    for (let i = 0; i < points.length && i < MAX_MEASURE_DOTS; i++) {
      const p = points[i]
      pos.setXYZ(i, p.x, p.y, p.z + 0.02)
    }
    n = Math.min(points.length, MAX_MEASURE_DOTS)
    if (points.length >= 3) {
      const p = points[0]
      pos.setXYZ(n, p.x, p.y, p.z + 0.02)
      n++
    }
  }
  pos.needsUpdate = true
  measureLineGeom.setDrawRange(0, n)
  measureLine.visible = n >= 2
  if (n >= 2) {
    measureLineGeom.computeBoundingSphere()
    measureLine.computeLineDistances()
  }
}

function setupScene(): void {
  const el = host.value
  if (!el) return
  scene = new THREE.Scene()
  scene.background = new THREE.Color(0x070b10)

  camera = new THREE.PerspectiveCamera(55, 1, 0.05, 6000)
  camera.up.set(0, 0, 1)
  camera.position.set(-14, -16, 14)

  renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true })
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2))
  renderer.outputColorSpace = THREE.SRGBColorSpace
  renderer.domElement.style.display = 'block'
  el.appendChild(renderer.domElement)

  controls = new OrbitControls(camera, renderer.domElement)
  controls.enableDamping = true
  controls.dampingFactor = 0.08
  controls.maxPolarAngle = Math.PI * 0.495
  controls.minDistance = 0.8
  controls.maxDistance = 900
  controls.target.set(0, 0, 0)
  controls.addEventListener('start', () => {
    userMoved = true
  })
  controls.update()

  const grid = new THREE.GridHelper(400, 80, 0x1e3a4d, 0x132029)
  floorGrid = grid
  grid.rotation.x = Math.PI / 2
  grid.position.z = -0.02
  ;(grid.material as THREE.Material).transparent = true
  ;(grid.material as THREE.Material).opacity = 0.7
  scene.add(grid)

  originAxes = new THREE.AxesHelper(2)
  originAxes.position.z = groundZ + 0.03
  scene.add(originAxes)

  scene.add(new THREE.HemisphereLight(0xd8ecff, 0x091018, 1.4))
  const sun = new THREE.DirectionalLight(0xffffff, 1.2)
  sun.position.set(40, -30, 90)
  scene.add(sun)

  buildMarker()
  const all = [
    trailLayer.object,
    robotLayer.object,
    tfLayer.object,
    navDebugLayer.object,
    pendingGroup,
    measureGroup,
    probeGroup,
  ]
  for (const object of all) scene.add(object)

  applyVisibility()
  syncDisplayLayers()
  syncMeasure()
  resize()
  resizeObserver = new ResizeObserver(resize)
  resizeObserver.observe(el)
  renderer.domElement.addEventListener('pointerdown', onPointerDown)
  renderer.domElement.addEventListener('pointermove', onPointerMove)
  renderer.domElement.addEventListener('pointerup', onPointerUp)
  renderer.domElement.addEventListener('pointercancel', onPointerUp)
  window.addEventListener('keydown', onKeyDown)
}

function resize(): void {
  const el = host.value
  if (!el || !renderer || !camera) return
  const width = Math.max(1, el.clientWidth)
  const height = Math.max(1, el.clientHeight)
  renderer.setSize(width, height, false)
  renderer.domElement.style.width = `${width}px`
  renderer.domElement.style.height = `${height}px`
  camera.aspect = width / height
  camera.updateProjectionMatrix()
  const dpr = renderer.getPixelRatio()
  for (const entry of dynamicLayers.values()) {
    if (entry.layer instanceof PointCloudLayer) entry.layer.setViewport(height, camera.fov, dpr)
  }
}

// ---------------------------------------------------------------- interactions

function pointerToGround(event: { clientX: number; clientY: number }): THREE.Vector3 | null {
  if (!camera || !renderer) return null
  const rect = renderer.domElement.getBoundingClientRect()
  const ndc = new THREE.Vector2(
    ((event.clientX - rect.left) / rect.width) * 2 - 1,
    -((event.clientY - rect.top) / rect.height) * 2 + 1,
  )
  raycaster.setFromCamera(ndc, camera)
  const point = new THREE.Vector3()
  return raycaster.ray.intersectPlane(groundPlane, point) ? point : null
}

let draggingPose = false

function toggleProbe(): void {
  probeActive.value = !probeActive.value
  if (!probeActive.value) clearProbe()
}

function clearProbe(): void {
  probeInfo.value = null
  probeGroup.visible = false
}

function cellLabel(v: number): string {
  if (v < 0) return '未知'
  if (v === 0) return '空闲'
  if (v >= 100) return '占据'
  return v >= 60 ? '高代价' : v >= 50 ? '中代价' : '低代价'
}

function probeGridAt(wx: number, wy: number): ProbeGridInfo | null {
  for (const d of state.displays) {
    if (d.renderer !== 'grid' || !d.enabled || !d.visible) continue
    const g = lastGrid.get(d.topic)
    if (!g || !g.width || !g.height) continue
    const ix = Math.floor((wx - g.origin.x) / g.resolution)
    const iy = Math.floor((wy - g.origin.y) / g.resolution)
    if (ix < 0 || iy < 0 || ix >= g.width || iy >= g.height) continue
    const value = g.data[iy * g.width + ix]
    return {
      topic: d.topic,
      ix,
      iy,
      value,
      label: cellLabel(value),
      resolution: g.resolution,
      ox: g.origin.x,
      oy: g.origin.y,
    }
  }
  return null
}

function raycastCloudPoint(event: PointerEvent | MouseEvent): {
  d: DisplayItem
  cloud: CloudData
  index: number
  point: THREE.Vector3
  dist: number
} | null {
  if (!renderer || !camera) return null
  const rect = renderer.domElement.getBoundingClientRect()
  const ndc = new THREE.Vector2(
    ((event.clientX - rect.left) / rect.width) * 2 - 1,
    -((event.clientY - rect.top) / rect.height) * 2 + 1,
  )
  raycaster.setFromCamera(ndc, camera)

  let best: {
    d: DisplayItem
    cloud: CloudData
    index: number
    point: THREE.Vector3
    dist: number
  } | null = null
  for (const [topic, entry] of dynamicLayers.entries()) {
    if (!(entry.layer instanceof PointCloudLayer) || !entry.layer.object.visible) continue
    const d = state.displays.find((x) => x.topic === topic && x.enabled && x.visible && x.source !== undefined)
    if (!d) continue
    const cloud = d.source === 'pcd' ? getPcdCloud(d.id) : lastTopicCloud.get(topic)
    if (!cloud || !cloud.count) continue
    raycaster.params.Points.threshold = Math.max(0.06, (d.pointSize || 0.08) * 1.8)
    const hits = raycaster.intersectObject(entry.layer.object, false)
    const hit = hits[0]
    if (!hit || hit.index == null || hit.index >= cloud.count) continue
    if (!best || hit.distance < best.dist) {
      best = { d, cloud, index: hit.index, point: hit.point.clone(), dist: hit.distance }
    }
  }
  return best
}

function runProbe(event: PointerEvent): void {
  if (!renderer || !camera) return
  const best = raycastCloudPoint(event)

  if (best) {
    const { d, cloud, index, point } = best
    const local: [number, number, number] = [
      cloud.positions[index * 3] ?? 0,
      cloud.positions[index * 3 + 1] ?? 0,
      cloud.positions[index * 3 + 2] ?? 0,
    ]
    const intensity = cloud.intensity && index < cloud.intensity.length ? cloud.intensity[index] : null
    probeInfo.value = {
      topic: d.topic,
      x: point.x,
      y: point.y,
      z: point.z,
      local,
      localFrame: cloud.frame || 'map',
      index,
      intensity,
      colorMode: d.colorMode,
      grid: probeGridAt(point.x, point.y),
    }
    probeGroup.position.copy(point)
    probeGroup.visible = true
    return
  }

  const ground = pointerToGround(event)
  if (!ground) {
    clearProbe()
    return
  }
  const grid = probeGridAt(ground.x, ground.y)
  if (!grid) {
    clearProbe()
    return
  }
  probeInfo.value = {
    topic: `栅格 · ${grid.topic}`,
    x: ground.x,
    y: ground.y,
    z: 0,
    local: [ground.x, ground.y, 0],
    localFrame: 'map',
    index: -1,
    intensity: null,
    colorMode: '',
    grid,
  }
  probeGroup.position.set(ground.x, ground.y, groundZ + 0.05)
  probeGroup.visible = true
}

function onPointerDown(event: PointerEvent): void {
  if (event.button !== 0) return

  if (probeActive.value) {
    runProbe(event)
    return
  }

  if (state.measure.active) {
    const hit = raycastCloudPoint(event)
    const point = hit ? hit.point : pointerToGround(event)
    if (point) setMeasurePoint(point.x, point.y, point.z)
    return
  }

  if (!state.estimating || !state.poseTool) return
  const point = pointerToGround(event)
  if (!point) return
  draggingPose = true
  if (controls) controls.enabled = false
  setPendingPose({ x: point.x, y: point.y, theta: state.pendingPose?.theta ?? 0 })
  renderer?.domElement.setPointerCapture(event.pointerId)
}

function onPointerMove(event: PointerEvent): void {
  if (!draggingPose || !state.pendingPose) return
  const point = pointerToGround(event)
  if (!point) return
  const dx = point.x - state.pendingPose.x
  const dy = point.y - state.pendingPose.y
  if (Math.hypot(dx, dy) < 0.25) return
  setPendingPose({ ...state.pendingPose, theta: Math.atan2(dy, dx) })
}

function onPointerUp(event: PointerEvent): void {
  if (!draggingPose) return
  draggingPose = false
  if (controls) controls.enabled = true
  renderer?.domElement.releasePointerCapture(event.pointerId)
  if (state.pendingPose && state.poseTool) {
    void confirmActivePoseTool()
  }
}

function onKeyDown(event: KeyboardEvent): void {
  const target = event.target as HTMLElement | null
  if (target && (target.tagName === 'INPUT' || target.tagName === 'TEXTAREA' || target.tagName === 'SELECT')) {
    return
  }
  if (target?.isContentEditable) return

  if (event.key === 'Escape') {
    if (state.estimating) {
      cancelPoseTool()
      if (controls) controls.enabled = true
    }
    if (state.measure.active) clearMeasure()
    if (probeInfo.value) clearProbe()
    return
  }
  if (event.key === 'm' || event.key === 'M') {
    toggleMeasure()
  } else if (event.key === 'f' || event.key === 'F') {
    fitView()
  } else if (event.key === 't' || event.key === 'T') {
    topView()
  }
}

// ---------------------------------------------------------------- views

function contentBox(): THREE.Box3 {
  const box = new THREE.Box3()
  const include = (object: THREE.Object3D) => {
    if (!object.visible) return
    const b = new THREE.Box3().setFromObject(object)
    if (!b.isEmpty()) box.union(b)
  }
  for (const entry of dynamicLayers.values()) include(entry.layer.object)
  if (state.robot.source !== '-') {
    box.expandByPoint(new THREE.Vector3(state.robot.x, state.robot.y, 0))
  }
  return box
}

function fitView(): void {
  if (!camera || !controls) return
  const box = contentBox()
  if (box.isEmpty()) {
    box.setFromCenterAndSize(new THREE.Vector3(), new THREE.Vector3(40, 40, 10))
  }
  const center = box.getCenter(new THREE.Vector3())
  const size = box.getSize(new THREE.Vector3())
  const span = Math.max(size.x, size.y, size.z, 4)
  camera.up.set(0, 0, 1)
  controls.target.copy(center)
  camera.position.copy(center).add(new THREE.Vector3(0.8, -0.9, 0.8).normalize().multiplyScalar(span * 0.85 + 6))
  controls.update()
}

function topView(): void {
  if (!camera || !controls) return
  const box = contentBox()
  const center = box.isEmpty()
    ? new THREE.Vector3()
    : box.getCenter(new THREE.Vector3())
  if (state.robot.source !== '-') center.set(state.robot.x, state.robot.y, 0)
  const size = box.isEmpty() ? new THREE.Vector3(30, 30, 1) : box.getSize(new THREE.Vector3())
  const span = Math.max(size.x, size.y, 20)
  const pose = topViewPose(center, span)
  camera.up.set(pose.up[0], pose.up[1], pose.up[2])
  controls.target.set(pose.target[0], pose.target[1], pose.target[2])
  camera.position.set(pose.position[0], pose.position[1], pose.position[2])
  controls.update()
}

function screenshot(): void {
  if (!renderer) return
  renderer.render(scene as THREE.Scene, camera as THREE.PerspectiveCamera)
  const url = renderer.domElement.toDataURL('image/png')
  const a = document.createElement('a')
  a.href = url
  a.download = `hmi-${new Date().toISOString().replace(/[:.]/g, '-')}.png`
  a.click()
}

// ---------------------------------------------------------------- nav debug overlay

let navDebugAppliedStamp = -1
let navDebugAppliedVisible = false
let navDebugCheckedAt = 0
let navActualDirty = false

function syncNavDebugLayer(force = false): void {
  const pluginOn = state.plugins.some((p) => p.id === 'plugin-nav' && p.enabled)
  if (!pluginOn) {
    if (navActualPath.points().length || navActualDirty) {
      navActualPath.clear()
      navActualDirty = true
    }
  }
  const data = state.navDebug
  const fresh = !!data && state.navDebugTime > 0 && Date.now() - state.navDebugTime < 6000
  const visible = pluginOn && fresh
  if (!visible) {
    if (navDebugAppliedVisible || navDebugLayer.object.visible) {
      navDebugLayer.update(null, false)
      navDebugAppliedVisible = false
      navDebugAppliedStamp = -1
    }
    navActualDirty = false
    return
  }
  if (force || state.navDebugTime !== navDebugAppliedStamp || navActualDirty) {
    navDebugLayer.update(data, true, navActualPath.points())
    navDebugAppliedStamp = state.navDebugTime
    navDebugAppliedVisible = true
    navActualDirty = false
  }
}

// ---------------------------------------------------------------- animate

function animate(): void {
  raf = requestAnimationFrame(animate)
  if (!renderer || !scene || !camera || !controls) return
  // 页面不可见时暂停绘制，降低 GPU/CPU 占用（数据侧也会自动降频）
  if (typeof document !== 'undefined' && document.hidden) {
    fpsTime = performance.now()
    frameCounter = 0
    return
  }

  const now = performance.now()
  if (now - navDebugCheckedAt > 500) {
    navDebugCheckedAt = now
    syncNavDebugLayer()
  }
  frameCounter++
  if (now - fpsTime > 500) {
    state.fps = (frameCounter * 1000) / (now - fpsTime)
    frameCounter = 0
    fpsTime = now
  }

  // 机器人位姿：优先 TF map→base_link，回退 /slam/info
  const tf = tfTree.lookup('map', 'base_footprint') ?? tfTree.lookup('map', 'base_link')
  if (tf) {
    const [roll, pitch, yaw] = quatToRpy(tf.q)
    // base_footprint 才是接地点；用它的 z 把模型放到地面，而不是 base_link 车体中心
    robotLayer.setPose(tf.t[0], tf.t[1], yaw, tf.t[2])
    applyGroundZ(tf.t[2])
    if (now - lastRobotPublish > 100) {
      lastRobotPublish = now
      state.robot = {
        x: tf.t[0],
        y: tf.t[1],
        z: tf.t[2],
        roll,
        pitch,
        yaw,
        source: tf.child === 'base_footprint' ? 'TF map→base_footprint' : 'TF map→base_link',
        stamp: Date.now(),
      }
    }
  } else if (state.slamTime > 0) {
    const pose = state.slam.robot_pose
    robotLayer.setPose(pose.x, pose.y, pose.theta)
    applyGroundZ(0)
    if (now - lastRobotPublish > 100) {
      lastRobotPublish = now
      state.robot = {
        x: pose.x,
        y: pose.y,
        z: 0,
        roll: 0,
        pitch: 0,
        yaw: pose.theta,
        source: '/slam/info',
        stamp: Date.now(),
      }
    }
  }

  if (state.layers.tf) {
    tfLayer.update(currentFrames(), (frame) => tfTree.lookup('map', frame), true)
  }

  // 导航调试：只记录当前导航任务实际走过的轨迹，供叠加层用另一种颜色显示
  {
    const pluginOn = state.plugins.some((p) => p.id === 'plugin-nav' && p.enabled)
    const nd = state.navDebug
    const fresh = !!nd && state.navDebugTime > 0 && Date.now() - state.navDebugTime < 6000
    if (pluginOn && fresh && nd && state.robot.source !== '-') {
      const active = !!(nd.navigating || nd.taskActive || nd.planning)
      if (navActualPath.update(state.robot.x, state.robot.y, active)) {
        navActualDirty = true
      }
    } else if (!pluginOn) {
      if (navActualPath.points().length) {
        navActualPath.clear()
        navActualDirty = true
      }
    }
  }

  // 轨迹
  if (state.layers.trail && state.robot.source !== '-' && now - lastTrail > 200) {
    if (
      !Number.isFinite(lastRobotPose.x) ||
      Math.hypot(state.robot.x - lastRobotPose.x, state.robot.y - lastRobotPose.y) > 0.15
    ) {
      lastRobotPose = { x: state.robot.x, y: state.robot.y }
      lastTrail = now
      trailLayer.push(state.robot.x, state.robot.y)
    }
  }

  // 首次拿到位姿时把相机挪过去（用户手动操作过就不打扰）
  if (!autoCentered && state.robot.source !== '-') {
    autoCentered = true
    if (!userMoved) {
      const target = new THREE.Vector3(state.robot.x, state.robot.y, 0)
      controls.target.copy(target)
      camera.position.copy(target).add(new THREE.Vector3(-10, -12, 11))
      controls.update()
    }
  }

  // 跟随
  if (state.view.follow && state.robot.source !== '-') {
    const target = new THREE.Vector3(state.robot.x, state.robot.y, 0)
    const delta = target.clone().sub(controls.target).multiplyScalar(0.1)
    if (delta.lengthSq() > 1e-6) {
      camera.position.add(delta)
      controls.target.add(delta)
    }
  }

  controls.update()
  renderer.render(scene, camera)
  if (now - lastStatsPublish > 500) {
    lastStatsPublish = now
    const info = renderer.info
    state.rendererStats = {
      calls: info.render.calls || 0,
      points: info.render.points || 0,
      triangles: info.render.triangles || 0,
      geometries: info.memory.geometries || 0,
      textures: info.memory.textures || 0,
    }
  }
}

watch(
  () => state.layers,
  () => applyVisibility(),
  { deep: true },
)

watch(
  () => [state.navDebugTime, state.plugins.find((p) => p.id === 'plugin-nav')?.enabled],
  () => syncNavDebugLayer(true),
)

watch(
  () =>
    state.displays.map((d) => [
      d.id,
      d.topic,
      d.source,
      d.pcdName,
      d.renderer,
      d.enabled,
      d.visible,
      d.pointSize,
      d.color,
      d.colorMode,
      d.cacheLast,
    ]),
  () => {
    syncDisplayLayers()
    syncCachedDisplays()
    void restoreDisplayCaches()
  },
  { deep: true },
)

watch(
  () => state.pcdVersion,
  () => syncDisplayLayers(),
)

watch(
  () => state.measure,
  () => syncMeasure(),
  { deep: true },
)

watch(
  () => state.pendingPose,
  (pose) => {
    pendingGroup.visible = !!pose
    if (pose) {
      pendingGroup.position.set(pose.x, pose.y, groundZ + 0.06)
      pendingGroup.rotation.z = pose.theta
    }
  },
  { deep: true },
)

watch(
  () => state.view.fit,
  () => fitView(),
)
watch(
  () => state.view.top,
  () => topView(),
)
watch(
  () => state.view.shot,
  () => screenshot(),
)

onMounted(() => {
  setupScene()
  bindTopics()
  animate()
  window.setTimeout(() => void restoreDisplayCaches(), 100)

  void robotLayer
    .loadModel(`${import.meta.env.BASE_URL}models/robot.glb`)
    .then((size) => {
      if (size) {
        pushLog(
          'info',
          `机器人模型已加载：${size.width.toFixed(2)} × ${size.depth.toFixed(2)} × ${size.height.toFixed(2)} m`,
        )
      }
    })
    .catch((e) => pushLog('warn', `机器人模型加载失败，使用简易模型：${(e as Error).message}`))

  // 恢复上次抓取的栅格（43MB / 1~2 分钟，刷新页面不必重来）
  void loadGridCache()
    .then((cached) => {
      if (!cached) return
      lastGrid.set('/map', cached.grid)
      state.gridCells = cached.grid.width * cached.grid.height
      state.gridTime = cached.savedAt
      state.gridFromCache = true
      if (state.displays.some((d) => d.topic === '/map')) applyTopicGrid('/map', cached.grid)
      pushLog(
        'info',
        `已从缓存恢复栅格地图：${cached.grid.width}×${cached.grid.height}` +
          `（${(state.gridCells / 1e6).toFixed(1)}M 格）`,
      )
    })
    .catch(() => {
      /* 没有缓存/被浏览器禁用都忽略 */
    })
})

onBeforeUnmount(() => {
  cancelAnimationFrame(raf)
  for (const timer of cacheSaveTimers.values()) window.clearTimeout(timer)
  cacheSaveTimers.clear()
  pendingCacheSaves.clear()
  resizeObserver?.disconnect()
  for (const unsub of unsubs) unsub()
  window.removeEventListener('keydown', onKeyDown)
  for (const topic of [...dynamicLayers.keys()]) disposeDynamic(topic)
  navDebugLayer.update(null, false)
  controls?.dispose()
  renderer?.dispose()
  renderer?.domElement.remove()
  renderer = null
  scene = null
  camera = null
  controls = null
})
</script>

<style scoped>
.viewport {
  position: relative;
  width: 100%;
  height: 100%;
  overflow: hidden;
  background: #070b10;
  cursor: grab;
}
.viewport.estimating {
  cursor: crosshair;
}
.viewport.measuring {
  cursor: crosshair;
}

.hud-measure {
  bottom: 30px;
  left: 50%;
  transform: translateX(-50%);
  align-items: center;
  flex-wrap: wrap;
  justify-content: center;
  max-width: calc(100% - 40px);
  pointer-events: auto;
  z-index: 5;
}
.hud-measure .chip.accent {
  color: #fcd34d;
  border-color: rgba(251, 191, 36, 0.55);
  background: rgba(251, 191, 36, 0.12);
  font-variant-numeric: tabular-nums;
}
.chip-btn {
  padding: 3px 8px;
  border-radius: 4px;
  border: 1px solid #33475a;
  background: #0d151e;
  color: #9fb4c7;
  font-size: 11px;
  cursor: pointer;
}
.chip-btn:hover {
  border-color: #4b657d;
  color: #d7e3ef;
}
.viewport :deep(canvas) {
  display: block;
}

.hud {
  position: absolute;
  display: flex;
  gap: 6px;
  pointer-events: none;
  z-index: 3;
  font-size: 11px;
}
.hud-tl {
  top: 10px;
  left: 12px;
}
.hud-tr {
  top: 10px;
  right: 12px;
  flex-direction: column;
  align-items: flex-end;
}
.hud-bl {
  bottom: 10px;
  left: 12px;
  color: #6b7f93;
  letter-spacing: 0.02em;
}
.chip {
  padding: 3px 8px;
  border-radius: 4px;
  background: rgba(13, 21, 30, 0.82);
  border: 1px solid #1c2b3a;
  color: #9fb4c7;
  font-variant-numeric: tabular-nums;
}
.chip.mono {
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
  font-size: 10px;
  letter-spacing: 0.01em;
}

.estimate-banner {
  position: absolute;
  top: 52px;
  left: 50%;
  transform: translateX(-50%);
  z-index: 4;
  padding: 7px 14px;
  border-radius: 6px;
  background: rgba(120, 78, 6, 0.92);
  border: 1px solid #b7791f;
  color: #fde68a;
  font-size: 12px;
  pointer-events: none;
}

.map-hint {
  position: absolute;
  left: 50%;
  top: 46px;
  transform: translateX(-50%);
  z-index: 4;
  padding: 3px 10px;
  border-radius: 11px;
  border: 1px solid rgba(251, 191, 36, 0.32);
  background: rgba(38, 29, 9, 0.88);
  color: #fcd34d;
  font-size: 10.5px;
  line-height: 1.5;
  white-space: nowrap;
  pointer-events: none;
}
.map-hint code {
  color: #fde68a;
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
}

.empty-hint {
  position: absolute;
  left: 50%;
  bottom: 56px;
  transform: translateX(-50%);
  z-index: 4;
  padding: 5px 11px;
  border: 1px dashed #2b3d4f;
  border-radius: 6px;
  background: rgba(8, 13, 19, 0.82);
  color: #7e91a4;
  font-size: 10.5px;
  white-space: nowrap;
  pointer-events: none;
}

.image-preview {
  position: absolute;
  inset: 0;
  z-index: 9;
  display: flex;
  align-items: center;
  justify-content: center;
  background: rgba(2, 6, 10, 0.72);
  cursor: zoom-out;
}

.image-card {
  max-width: 86%;
  max-height: 82%;
  display: flex;
  flex-direction: column;
  gap: 6px;
  padding: 8px;
  border: 1px solid #24455c;
  border-radius: 6px;
  background: #05090d;
  box-shadow: 0 12px 40px rgba(0, 0, 0, 0.55);
}

.image-head {
  display: flex;
  align-items: center;
  gap: 12px;
  color: #9fb4c7;
  font-size: 11px;
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
}

.image-head button {
  margin-left: auto;
}

.image-card img {
  max-width: 100%;
  max-height: 70vh;
  object-fit: contain;
  background: #000;
}

.view-toolbar {
  position: absolute;
  right: 12px;
  bottom: 12px;
  z-index: 6;
  display: flex;
  gap: 3px;
  padding: 4px;
  border-radius: 8px;
  border: 1px solid #1c2b3a;
  background: rgba(10, 16, 22, 0.84);
  backdrop-filter: blur(4px);
}
.view-toolbar button {
  padding: 4px 9px;
  border: 1px solid transparent;
  border-radius: 5px;
  background: transparent;
  color: #8aa0b4;
  font-size: 10.5px;
  line-height: 1.2;
  cursor: pointer;
}
.view-toolbar button:hover {
  background: #15202c;
  color: #d7e3ef;
}
.view-toolbar button.on {
  color: #7dd3fc;
  border-color: rgba(56, 189, 248, 0.4);
  background: rgba(56, 189, 248, 0.14);
}
.viewport.probing :deep(canvas) {
  cursor: crosshair;
}
.probe-card {
  position: absolute;
  right: 14px;
  bottom: 58px;
  z-index: 8;
  width: min(360px, calc(100% - 28px));
  border: 1px solid rgba(251, 191, 36, 0.35);
  border-radius: 7px;
  background: rgba(9, 15, 22, 0.94);
  box-shadow: 0 8px 26px rgba(0, 0, 0, 0.45);
  color: #cfe4f5;
}
.probe-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  padding: 6px 8px;
  border-bottom: 1px solid rgba(30, 42, 56, 0.8);
  color: #fcd34d;
  font-size: 11px;
}
.probe-body {
  padding: 7px 8px;
  display: flex;
  flex-direction: column;
  gap: 3px;
  font-size: 10px;
  line-height: 1.45;
  word-break: break-word;
}
.probe-coord {
  display: grid;
  grid-template-columns: 72px minmax(0, 1fr) auto;
  gap: 5px;
  align-items: center;
}
.probe-frame {
  color: #7f97ab;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.probe-xyz {
  color: #cfe4f5;
  font-variant-numeric: tabular-nums;
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}
.probe-coord .chip-btn {
  padding: 1px 5px;
  font-size: 9px;
}
</style>
