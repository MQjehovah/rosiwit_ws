import * as THREE from 'three'
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js'
import type { GridData } from '../ros/decode'
import type { TfTransform } from '../ros/tf'
import type { NavDebugState, NavPathPose, NavPoint } from '../ros/navDebug'
import { gridToImage } from './gridImage'

export function applyTransform(object: THREE.Object3D, tf: TfTransform): void {
  object.position.set(tf.t[0], tf.t[1], tf.t[2])
  object.quaternion.set(tf.q[0], tf.q[1], tf.q[2], tf.q[3])
}

// ------------------------------------------------------------------ point cloud

export class PointCloudLayer {
  readonly object: THREE.Points
  private geometry = new THREE.BufferGeometry()
  private material: THREE.ShaderMaterial
  private colored = false
  private posCap = 0
  private colorCap = 0
  private posAttr: THREE.BufferAttribute | null = null
  private colorAttr: THREE.BufferAttribute | null = null

  constructor(opts: { size: number; color?: number; opacity?: number; depthWrite?: boolean }) {
    this.material = new THREE.ShaderMaterial({
      uniforms: {
        uSize: { value: opts.size },
        uColor: { value: new THREE.Color(opts.color ?? 0xffffff) },
        uOpacity: { value: opts.opacity ?? 1 },
        uScale: { value: 900 },
      },
      vertexShader: `
        uniform float uSize;
        uniform float uScale;
        uniform vec3 uColor;
        varying vec3 vColor;
        #ifdef USE_COLORING
          attribute vec3 color;
        #endif
        void main() {
          vec4 mv = modelViewMatrix * vec4(position, 1.0);
          gl_Position = projectionMatrix * mv;
          gl_PointSize = clamp(uSize * uScale / max(0.1, -mv.z), 1.0, 96.0);
          #ifdef USE_COLORING
            vColor = color;
          #else
            vColor = uColor;
          #endif
        }
      `,
      fragmentShader: `
        uniform float uOpacity;
        varying vec3 vColor;
        void main() {
          vec2 c = gl_PointCoord - vec2(0.5);
          if (dot(c, c) > 0.25) discard;
          gl_FragColor = vec4(vColor, uOpacity);
          #include <colorspace_fragment>
        }
      `,
      transparent: (opts.opacity ?? 1) < 1,
      depthWrite: opts.depthWrite ?? true,
    })
    this.object = new THREE.Points(this.geometry, this.material)
    // 有正确包围球后开启视锥裁剪；点云数量大时可省掉大量屏幕外绘制
    this.object.frustumCulled = true
  }

  /** 更新点大小在世界系下的投影比例（窗口尺寸/相机 FOV/pixelRatio 变化时调用）。 */
  setViewport(heightCssPx: number, fovDeg: number, pixelRatio = 1): void {
    const scale =
      (heightCssPx * pixelRatio) / (2 * Math.tan(THREE.MathUtils.degToRad(fovDeg) / 2))
    this.material.uniforms.uScale.value = Math.max(1, scale)
  }

  setPoints(positions: Float32Array, colors: Float32Array | null): void {
    const count = Math.floor(positions.length / 3)
    if (count > this.posCap) {
      const cap = Math.max(count, Math.ceil(this.posCap * 1.5), 1024)
      this.posCap = cap
      this.posAttr = new THREE.BufferAttribute(new Float32Array(cap * 3), 3)
      this.posAttr.setUsage(THREE.DynamicDrawUsage)
      this.geometry.setAttribute('position', this.posAttr)
    }
    if (this.posAttr) {
      const arr = this.posAttr.array as Float32Array
      arr.set(positions.subarray(0, count * 3))
      this.posAttr.needsUpdate = true
    }

    if (colors && colors.length) {
      const cn = Math.floor(colors.length / 3)
      if (cn > this.colorCap) {
        const cap = Math.max(cn, Math.ceil(this.colorCap * 1.5), 1024)
        this.colorCap = cap
        this.colorAttr = new THREE.BufferAttribute(new Float32Array(cap * 3), 3)
        this.colorAttr.setUsage(THREE.DynamicDrawUsage)
        this.geometry.setAttribute('color', this.colorAttr)
      }
      if (this.colorAttr) {
        ;(this.colorAttr.array as Float32Array).set(colors.subarray(0, cn * 3))
        this.colorAttr.needsUpdate = true
      }
      if (!this.colored) {
        this.colored = true
        ;(this.material.defines as Record<string, string>).USE_COLORING = ''
        this.material.needsUpdate = true
      }
    } else if (this.colored) {
      this.geometry.deleteAttribute('color')
      this.colorAttr = null
      this.colorCap = 0
      this.colored = false
      delete (this.material.defines as Record<string, string>).USE_COLORING
      this.material.needsUpdate = true
    }

    // 只按真实点数算包围球，避免复用容量里的 0 点把包围球撑大
    if (count > 0) {
      let minX = Infinity,
        minY = Infinity,
        minZ = Infinity,
        maxX = -Infinity,
        maxY = -Infinity,
        maxZ = -Infinity
      for (let i = 0; i < count; i++) {
        const x = positions[i * 3]
        const y = positions[i * 3 + 1]
        const z = positions[i * 3 + 2]
        if (x < minX) minX = x
        if (x > maxX) maxX = x
        if (y < minY) minY = y
        if (y > maxY) maxY = y
        if (z < minZ) minZ = z
        if (z > maxZ) maxZ = z
      }
      const cx = (minX + maxX) / 2
      const cy = (minY + maxY) / 2
      const cz = (minZ + maxZ) / 2
      let r2 = 0
      for (let i = 0; i < count; i++) {
        const dx = positions[i * 3] - cx
        const dy = positions[i * 3 + 1] - cy
        const dz = positions[i * 3 + 2] - cz
        const d = dx * dx + dy * dy + dz * dz
        if (d > r2) r2 = d
      }
      this.geometry.boundingSphere = new THREE.Sphere(
        new THREE.Vector3(cx, cy, cz),
        Math.sqrt(r2) + 0.001,
      )
    } else {
      this.geometry.boundingSphere = null
    }
    this.geometry.setDrawRange(0, count)
  }

  setVisible(visible: boolean): void {
    this.object.visible = visible
  }

  setSize(size: number): void {
    this.material.uniforms.uSize.value = size
  }

  setColor(color: number): void {
    this.material.uniforms.uColor.value.setHex(color)
  }

  clear(): void {
    // 保留已分配的 position/color 属性；只清绘制范围。
    // 若替换成空属性，posAttr 仍指向旧 buffer，重新启用后 setPoints 不会重建，
    // 导致新帧写入已脱离 geometry 的旧 buffer，显示为空白。
    this.geometry.setDrawRange(0, 0)
    this.geometry.boundingSphere = null
  }

  get count(): number {
    return this.geometry.getAttribute('position')?.count ?? 0
  }

  dispose(): void {
    this.geometry.dispose()
    this.material.dispose()
  }
}

// ------------------------------------------------------------------ occupancy grid

export class GridMapLayer {
  readonly object = new THREE.Group()
  private mesh: THREE.Mesh | null = null
  private texture: THREE.DataTexture | null = null
  private width = 0
  private height = 0
  private step = 1

  update(grid: GridData): void {
    if (!grid.width || !grid.height) return
    const image = gridToImage(grid)

    const texture = new THREE.DataTexture(image.pixels, image.width, image.height, THREE.RGBAFormat)
    texture.magFilter = THREE.LinearFilter
    texture.minFilter = THREE.LinearFilter
    texture.generateMipmaps = false
    texture.needsUpdate = true
    this.texture?.dispose()
    this.texture = texture

    if (!this.mesh) {
      const material = new THREE.MeshBasicMaterial({
        map: texture,
        transparent: true,
        depthWrite: false,
        side: THREE.DoubleSide,
      })
      this.mesh = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), material)
      this.mesh.renderOrder = -1
      this.object.add(this.mesh)
    } else {
      const material = this.mesh.material as THREE.MeshBasicMaterial
      material.map = texture
      material.needsUpdate = true
    }

    this.width = image.width
    this.height = image.height
    this.step = image.step

    const wm = image.width * image.step * grid.resolution
    const hm = image.height * image.step * grid.resolution
    const cos = Math.cos(grid.origin.theta)
    const sin = Math.sin(grid.origin.theta)
    this.mesh.scale.set(wm, hm, 1)
    this.mesh.position.set(
      grid.origin.x + (wm / 2) * cos - (hm / 2) * sin,
      grid.origin.y + (wm / 2) * sin + (hm / 2) * cos,
      0.01,
    )
    this.mesh.rotation.z = grid.origin.theta
  }

  setVisible(visible: boolean): void {
    this.object.visible = visible
  }

  get cellCount(): number {
    return this.width * this.height
  }

  clear(): void {
    if (this.mesh) {
      this.object.remove(this.mesh)
      this.mesh.geometry.dispose()
      ;(this.mesh.material as THREE.Material).dispose()
      this.mesh = null
    }
    this.texture?.dispose()
    this.texture = null
    this.width = this.height = 0
  }
}

// ------------------------------------------------------------------ robot

// Navigation footprint is x[-0.262, 0.644], y[-0.338, 0.338] in base_footprint.
// The robot GLB is symmetric around its own body center, so centering it at
// base_footprint puts it ~0.19m too far back relative to the footprint/TF.
export const ROBOT_MODEL_FORWARD_OFFSET = (0.644 - 0.262) / 2

export class RobotLayer {
  readonly object = new THREE.Group()
  private footprint: THREE.LineLoop
  private footprintGeom = new THREE.BufferGeometry()
  private placeholder = new THREE.Group()
  private modelRoot: THREE.Object3D | null = null
  private groundShadow: THREE.Mesh
  private groundShadowMat: THREE.MeshBasicMaterial

  constructor() {
    this.groundShadowMat = new THREE.MeshBasicMaterial({
      color: 0x000000,
      transparent: true,
      opacity: 0.3,
      depthWrite: false,
    })
    this.groundShadow = new THREE.Mesh(new THREE.CircleGeometry(0.62, 48), this.groundShadowMat)
    this.groundShadow.position.set(ROBOT_MODEL_FORWARD_OFFSET, 0, 0.002)
    this.groundShadow.renderOrder = 1
    this.object.add(this.groundShadow)

    const bodyMat = new THREE.MeshLambertMaterial({
      color: 0x0e7490,
      transparent: true,
      opacity: 0.85,
    })
    const body = new THREE.Mesh(new THREE.BoxGeometry(0.9, 0.62, 0.32), bodyMat)
    body.position.set(ROBOT_MODEL_FORWARD_OFFSET, 0, 0.16)
    const edges = new THREE.LineSegments(
      new THREE.EdgesGeometry(body.geometry),
      new THREE.LineBasicMaterial({ color: 0x67e8f9 }),
    )
    edges.position.copy(body.position)
    this.placeholder.add(body, edges)

    const nose = new THREE.Mesh(
      new THREE.ConeGeometry(0.14, 0.34, 4),
      new THREE.MeshLambertMaterial({ color: 0x22d3ee }),
    )
    nose.rotation.z = -Math.PI / 2
    nose.position.set(ROBOT_MODEL_FORWARD_OFFSET + 0.34, 0, 0.16)
    this.placeholder.add(nose)

    const mast = new THREE.Mesh(
      new THREE.CylinderGeometry(0.05, 0.05, 0.55, 8),
      new THREE.MeshLambertMaterial({ color: 0x94a3b8 }),
    )
    mast.position.set(ROBOT_MODEL_FORWARD_OFFSET, 0, 0.45)
    this.placeholder.add(mast)

    this.object.add(this.placeholder)

    this.footprint = new THREE.LineLoop(
      this.footprintGeom,
      new THREE.LineBasicMaterial({ color: 0x22d3ee, transparent: true, opacity: 0.9 }),
    )
    this.object.add(this.footprint)
  }

  /** 加载 GLB 机器人模型；加载失败时保留简易占位盒。 */
  async loadModel(url: string): Promise<{ width: number; height: number; depth: number } | null> {
    const gltf = await new Promise<any>((resolve, reject) => {
      new GLTFLoader().load(url, resolve, undefined, reject)
    })
    const root: THREE.Object3D = gltf.scene
    root.updateMatrixWorld(true)

    // 不缩放：GLB 根节点已经带 0.001（毫米→米），直接使用模型自身尺寸
    const box = new THREE.Box3().setFromObject(root)
    const center = box.getCenter(new THREE.Vector3())

    // 先把模型中心移到原点，再做姿态变换
    root.position.set(-center.x, -center.y, -center.z)
    const wrapper = new THREE.Group()
    const qx = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), Math.PI / 2)
    // 机身立起来：绕 X +90°。Z 轴再转 180° 会让车头朝后，所以这里不加 Z 旋转。
    wrapper.quaternion.copy(qx)
    wrapper.add(root)
    wrapper.updateMatrixWorld(true)

    // 旋转后再把脚底对齐 z=0、水平居中；GLB 自身按车体中心建模，
    // 需前移到导航 footprint 的中心 (base_footprint 前方约 0.191m)。
    const wbox = new THREE.Box3().setFromObject(wrapper)
    const wcenter = wbox.getCenter(new THREE.Vector3())
    wrapper.position.set(
      -wcenter.x + ROBOT_MODEL_FORWARD_OFFSET,
      -wcenter.y,
      -wbox.min.z,
    )
    wrapper.updateMatrixWorld(true)

    wrapper.traverse((obj) => {
      if ((obj as THREE.Mesh).isMesh) obj.frustumCulled = false
    })

    if (this.modelRoot) this.object.remove(this.modelRoot)
    this.modelRoot = wrapper
    this.placeholder.visible = false
    this.object.add(wrapper)
    const wsize = wbox.getSize(new THREE.Vector3())
    return { width: wsize.x, height: wsize.z, depth: wsize.y }
  }

  setPose(x: number, y: number, yaw: number, z = 0): void {
    this.object.position.set(x, y, z)
    this.object.rotation.z = yaw
  }

  setTransform(tf: TfTransform): void {
    applyTransform(this.object, tf)
  }

  setFootprint(points: Float32Array): void {
    if (points.length < 9) return
    const closed = new Float32Array(points.length + 3)
    closed.set(points, 0)
    closed[points.length] = points[0]
    closed[points.length + 1] = points[1]
    closed[points.length + 2] = 0.02
    this.footprintGeom.setAttribute('position', new THREE.BufferAttribute(closed, 3))
    this.footprintGeom.computeBoundingSphere()
  }

  setVisible(visible: boolean): void {
    this.object.visible = visible
  }

  setFootprintVisible(visible: boolean): void {
    this.footprint.visible = visible
  }
}

// ------------------------------------------------------------------ TF frames

const AXIS_SIZE = 0.45

export class TfLayer {
  readonly object = new THREE.Group()
  private axes = new Map<string, THREE.AxesHelper>()
  private updatedAt = 0

  update(
    frameIds: string[],
    resolve: (frame: string) => TfTransform | null,
    visible: boolean,
  ): void {
    this.object.visible = visible
    if (!visible) return
    if (performance.now() - this.updatedAt < 200) return
    this.updatedAt = performance.now()

    const wanted = new Set<string>()
    for (const frame of frameIds) {
      if (frame === 'map' || frame === 'world') continue
      if (/camera|^ar_marker|^tag_|detected/i.test(frame)) continue
      wanted.add(frame)
      if (wanted.size >= 24) break
    }

    for (const [frame, helper] of this.axes) {
      if (!wanted.has(frame)) {
        this.object.remove(helper)
        helper.geometry.dispose()
        ;(helper.material as THREE.Material).dispose()
        this.axes.delete(frame)
      }
    }

    for (const frame of wanted) {
      let helper = this.axes.get(frame)
      if (!helper) {
        helper = new THREE.AxesHelper(AXIS_SIZE)
        this.axes.set(frame, helper)
        this.object.add(helper)
      }
      const tf = resolve(frame)
      if (!tf) {
        helper.visible = false
        continue
      }
      helper.visible = true
      helper.position.set(tf.t[0], tf.t[1], tf.t[2])
      helper.quaternion.set(tf.q[0], tf.q[1], tf.q[2], tf.q[3])
    }
  }

  clear(): void {
    for (const [, helper] of this.axes) {
      this.object.remove(helper)
      helper.geometry.dispose()
      ;(helper.material as THREE.Material).dispose()
    }
    this.axes.clear()
  }
}

// ------------------------------------------------------------------ path / trail

export class PathLayer {
  readonly object: THREE.Line
  private geometry = new THREE.BufferGeometry()

  constructor(color: number, opacity = 1) {
    this.object = new THREE.Line(
      this.geometry,
      new THREE.LineBasicMaterial({ color, transparent: opacity < 1, opacity }),
    )
    this.object.frustumCulled = false
  }

  setPoints(positions: Float32Array): void {
    this.geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3))
    this.geometry.computeBoundingSphere()
    this.geometry.setDrawRange(0, positions.length / 3)
  }

  setVisible(visible: boolean): void {
    this.object.visible = visible
  }

  clear(): void {
    this.geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(0), 3))
    this.geometry.setDrawRange(0, 0)
  }

  setColor(color: number): void {
    ;(this.object.material as THREE.LineBasicMaterial).color.setHex(color)
  }

  dispose(): void {
    this.geometry.dispose()
    ;(this.object.material as THREE.Material).dispose()
  }
}

export class TrailLayer {
  readonly object: THREE.Line
  private geometry = new THREE.BufferGeometry()
  private capacity = 8000
  private positions = new Float32Array(this.capacity * 3)
  private count = 0

  constructor(color = 0x38bdf8) {
    this.geometry.setAttribute('position', new THREE.BufferAttribute(this.positions, 3))
    this.geometry.setDrawRange(0, 0)
    this.object = new THREE.Line(
      this.geometry,
      new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.7 }),
    )
    this.object.frustumCulled = false
  }

  push(x: number, y: number, z = 0.03): void {
    if (this.count >= this.capacity) {
      this.positions.copyWithin(0, 3 * 1000)
      this.count -= 1000
    }
    const o = this.count * 3
    this.positions[o] = x
    this.positions[o + 1] = y
    this.positions[o + 2] = z
    this.count++
    const attr = this.geometry.getAttribute('position') as THREE.BufferAttribute
    attr.needsUpdate = true
    this.geometry.setDrawRange(0, this.count)
  }

  clear(): void {
    this.count = 0
    this.geometry.setDrawRange(0, 0)
  }

  setVisible(visible: boolean): void {
    this.object.visible = visible
  }
}

// ------------------------------------------------------------------ nav debug overlay

type NavWorldPoint = { x: number; y: number }

export interface NavSweepLane {
  left: NavPoint[]
  right: NavPoint[]
  center: NavPathPose[]
}

function wrapNavAngle(angle: number): number {
  let a = angle
  while (a > Math.PI) a -= 2 * Math.PI
  while (a < -Math.PI) a += 2 * Math.PI
  return a
}

function navFootprintAt(
  footprint: NavPoint[],
  x: number,
  y: number,
  yaw: number,
): NavWorldPoint[] {
  const c = Math.cos(yaw)
  const s = Math.sin(yaw)
  return footprint.map((q) => ({
    x: x + c * q.x - s * q.y,
    y: y + s * q.x + c * q.y,
  }))
}

/**
 * 按路径位姿连续扫掠车身 footprint，生成左右外边界与中心线。
 * 路径点之间按位置/朝向最短角插值；边界取 footprint 在车体系下的左右最大横向范围。
 */
export function buildNavSweepLane(
  path: NavPathPose[],
  footprint: NavPoint[],
  maxStep = 0.08,
): NavSweepLane | null {
  if (path.length < 2 || footprint.length < 3) return null
  let leftExtent = -Infinity
  let rightExtent = Infinity
  for (const q of footprint) {
    if (!Number.isFinite(q.x) || !Number.isFinite(q.y)) continue
    leftExtent = Math.max(leftExtent, q.y)
    rightExtent = Math.min(rightExtent, q.y)
  }
  if (!Number.isFinite(leftExtent) || !Number.isFinite(rightExtent) ||
      leftExtent - rightExtent < 1e-6) return null

  const center: NavPathPose[] = []
  const step = Math.max(0.02, maxStep)
  const maxSamples = 1200
  for (let i = 0; i + 1 < path.length && center.length < maxSamples; i++) {
    const a = path[i]
    const b = path[i + 1]
    if (!Number.isFinite(a.x) || !Number.isFinite(a.y) || !Number.isFinite(a.yaw) ||
        !Number.isFinite(b.x) || !Number.isFinite(b.y) || !Number.isFinite(b.yaw)) continue
    const dx = b.x - a.x
    const dy = b.y - a.y
    const dist = Math.hypot(dx, dy)
    const dyaw = wrapNavAngle(b.yaw - a.yaw)
    const steps = Math.max(1, Math.ceil(Math.max(dist / step, Math.abs(dyaw) / 0.08)))
    const startK = i === 0 ? 0 : 1
    for (let k = startK; k <= steps && center.length < maxSamples; k++) {
      const t = k / steps
      const pose: NavPathPose = {
        x: a.x + dx * t,
        y: a.y + dy * t,
        yaw: wrapNavAngle(a.yaw + dyaw * t),
      }
      const prev = center[center.length - 1]
      if (prev &&
          Math.hypot(prev.x - pose.x, prev.y - pose.y) < 1e-6 &&
          Math.abs(wrapNavAngle(prev.yaw - pose.yaw)) < 1e-6) continue
      center.push(pose)
    }
  }
  if (center.length < 2) return null

  const left: NavPoint[] = []
  const right: NavPoint[] = []
  for (const p of center) {
    const nx = -Math.sin(p.yaw)
    const ny = Math.cos(p.yaw)
    left.push({ x: p.x + nx * leftExtent, y: p.y + ny * leftExtent })
    right.push({ x: p.x + nx * rightExtent, y: p.y + ny * rightExtent })
  }
  return { left, right, center }
}

/** 累积当前导航任务实际走过的轨迹（按最小距离采样，新任务开始时清空）。 */
export class NavActualPathBuffer {
  private pts: NavPoint[] = []
  private active = false
  private readonly minStep: number
  private readonly maxPoints: number

  constructor(minStep = 0.05, maxPoints = 4000) {
    this.minStep = minStep
    this.maxPoints = maxPoints
  }

  update(x: number, y: number, active: boolean): boolean {
    if (!Number.isFinite(x) || !Number.isFinite(y)) return false
    let changed = false
    if (active && !this.active) {
      this.pts = []
      changed = true
    }
    this.active = active
    if (!active) return changed
    const last = this.pts[this.pts.length - 1]
    if (!last || Math.hypot(x - last.x, y - last.y) >= this.minStep) {
      this.pts.push({ x, y })
      if (this.pts.length > this.maxPoints) {
        this.pts.splice(0, this.pts.length - this.maxPoints)
      }
      changed = true
    }
    return changed
  }

  clear(): void {
    this.pts = []
    this.active = false
  }

  points(): NavPoint[] {
    return this.pts
  }
}

/**
 * 导航调试叠加层：/nav/debug/state 的路径、路径 footprint、当前 footprint、
 * 目标点、STOP/SLOWDOWN 安全区，画在 map 坐标系（z 略高于栅格）。
 * 数据由节点发世界坐标多边形，2Hz 重建开销很小。
 */
export class NavDebugLayer {
  readonly object = new THREE.Group()

  constructor() {
    this.object.visible = false
  }

  private add(obj: THREE.Object3D): void {
    this.object.add(obj)
  }

  private disposeContent(): void {
    for (const child of [...this.object.children]) {
      this.object.remove(child)
      const mesh = child as THREE.Mesh
      mesh.geometry?.dispose?.()
      const material = mesh.material as THREE.Material | THREE.Material[] | undefined
      if (Array.isArray(material)) material.forEach((m) => m.dispose())
      else material?.dispose?.()
    }
  }

  private addPolyline(
    points: NavWorldPoint[],
    color: number,
    opacity: number,
    z: number,
    closed = false,
    name = '',
  ): void {
    if (points.length < 2) return
    const n = points.length + (closed ? 1 : 0)
    const positions = new Float32Array(n * 3)
    for (let i = 0; i < n; i++) {
      const p = points[i % points.length]
      positions[i * 3] = p.x
      positions[i * 3 + 1] = p.y
      positions[i * 3 + 2] = z
    }
    const geom = new THREE.BufferGeometry()
    geom.setAttribute('position', new THREE.BufferAttribute(positions, 3))
    geom.computeBoundingSphere()
    const line = new THREE.Line(
      geom,
      new THREE.LineBasicMaterial({ color, transparent: opacity < 1, opacity, depthWrite: false }),
    )
    line.frustumCulled = false
    line.renderOrder = 6
    if (name) line.name = name
    this.add(line)
  }

  private addZone(
    points: NavWorldPoint[],
    color: number,
    fillOpacity: number,
    lineOpacity: number,
    z: number,
  ): void {
    if (points.length < 3) return
    const shape = new THREE.Shape()
    shape.moveTo(points[0].x, points[0].y)
    for (let i = 1; i < points.length; i++) shape.lineTo(points[i].x, points[i].y)
    shape.closePath()
    const fill = new THREE.Mesh(
      new THREE.ShapeGeometry(shape),
      new THREE.MeshBasicMaterial({
        color,
        transparent: true,
        opacity: fillOpacity,
        depthWrite: false,
        side: THREE.DoubleSide,
      }),
    )
    fill.position.z = z
    fill.renderOrder = 3
    this.add(fill)

    const n = points.length + 1
    const positions = new Float32Array(n * 3)
    for (let i = 0; i < n; i++) {
      const p = points[i % points.length]
      positions[i * 3] = p.x
      positions[i * 3 + 1] = p.y
      positions[i * 3 + 2] = z + 0.01
    }
    const geom = new THREE.BufferGeometry()
    geom.setAttribute('position', new THREE.BufferAttribute(positions, 3))
    geom.computeBoundingSphere()
    const line = new THREE.Line(
      geom,
      new THREE.LineBasicMaterial({ color, transparent: true, opacity: lineOpacity, depthWrite: false }),
    )
    line.frustumCulled = false
    line.renderOrder = 5
    this.add(line)
  }

  private addPathRibbon(
    points: NavWorldPoint[],
    width: number,
    color: number,
    opacity: number,
    z: number,
    name = '',
  ): void {
    const pts: NavWorldPoint[] = []
    for (const p of points) {
      const prev = pts[pts.length - 1]
      if (!prev || Math.hypot(p.x - prev.x, p.y - prev.y) > 1e-4) pts.push(p)
    }
    if (pts.length < 2) return
    const n = pts.length
    const half = width / 2
    const positions = new Float32Array(n * 6)
    const indices: number[] = []
    for (let i = 0; i < n; i++) {
      const prev = pts[Math.max(0, i - 1)]
      const next = pts[Math.min(n - 1, i + 1)]
      const dx = next.x - prev.x
      const dy = next.y - prev.y
      const len = Math.hypot(dx, dy) || 1
      const nx = -dy / len
      const ny = dx / len
      const p = pts[i]
      positions[i * 6 + 0] = p.x + nx * half
      positions[i * 6 + 1] = p.y + ny * half
      positions[i * 6 + 2] = z
      positions[i * 6 + 3] = p.x - nx * half
      positions[i * 6 + 4] = p.y - ny * half
      positions[i * 6 + 5] = z
      if (i < n - 1) {
        const a = i * 2
        indices.push(a, a + 1, a + 2, a + 1, a + 3, a + 2)
      }
    }
    const geom = new THREE.BufferGeometry()
    geom.setAttribute('position', new THREE.BufferAttribute(positions, 3))
    geom.setIndex(indices)
    geom.computeBoundingSphere()
    const ribbon = new THREE.Mesh(
      geom,
      new THREE.MeshBasicMaterial({
        color,
        transparent: true,
        opacity,
        depthWrite: false,
        side: THREE.DoubleSide,
      }),
    )
    ribbon.renderOrder = 4
    if (name) ribbon.name = name
    this.add(ribbon)
  }

  private addLaneFill(
    left: NavPoint[],
    right: NavPoint[],
    color: number,
    opacity: number,
    z: number,
    name: string,
  ): void {
    if (left.length < 2 || left.length !== right.length) return
    const n = left.length
    const positions = new Float32Array(n * 6)
    const indices: number[] = []
    for (let i = 0; i < n; i++) {
      positions[i * 6 + 0] = left[i].x
      positions[i * 6 + 1] = left[i].y
      positions[i * 6 + 2] = z
      positions[i * 6 + 3] = right[i].x
      positions[i * 6 + 4] = right[i].y
      positions[i * 6 + 5] = z
      if (i < n - 1) {
        const a = i * 2
        indices.push(a, a + 1, a + 2, a + 1, a + 3, a + 2)
      }
    }
    const geom = new THREE.BufferGeometry()
    geom.setAttribute('position', new THREE.BufferAttribute(positions, 3))
    geom.setIndex(indices)
    geom.computeBoundingSphere()
    const mesh = new THREE.Mesh(
      geom,
      new THREE.MeshBasicMaterial({
        color,
        transparent: true,
        opacity,
        depthWrite: false,
        side: THREE.DoubleSide,
      }),
    )
    mesh.renderOrder = 3
    mesh.name = name
    this.add(mesh)
  }

  private addGoalMarker(x: number, y: number, yaw: number): void {
    const ring = new THREE.Mesh(
      new THREE.RingGeometry(0.18, 0.25, 28),
      new THREE.MeshBasicMaterial({
        color: 0xf59e0b,
        transparent: true,
        opacity: 0.95,
        side: THREE.DoubleSide,
        depthWrite: false,
      }),
    )
    ring.position.set(x, y, 0.08)
    ring.renderOrder = 6
    this.add(ring)
    this.addPolyline(
      [
        { x, y },
        { x: x + Math.cos(yaw) * 0.45, y: y + Math.sin(yaw) * 0.45 },
      ],
      0xfbbf24,
      0.95,
      0.085,
    )
  }

  update(data: NavDebugState | null, visible: boolean, actualPath: NavPoint[] = []): void {
    this.disposeContent()
    if (!data || !visible || !data.pose.valid || data.pose.x === null || data.pose.y === null) {
      this.object.visible = false
      return
    }
    this.object.visible = true

    // coverage cleaning region (map_area / navi_cmd=20 polygon)
    if ((data.coverage.active || data.coverage.ready) && data.coverage.polygon.length >= 3) {
      this.addZone(data.coverage.polygon, 0x22c55e, 0.10, 0.9, 0.032)
    }

    // safety zones (map frame polygons from nav node)
    if (data.safety.slowdownEnabled) {
      this.addZone(data.safety.slowPolygon, 0xfbbf24, 0.12, 0.75, 0.035)
    }
    this.addZone(data.safety.stopPolygon, 0xf87171, 0.22, 1.0, 0.042)

    if (data.path.length >= 2) {
      const lane = buildNavSweepLane(data.path, data.footprint)
      if (lane) {
        this.addLaneFill(lane.left, lane.right, 0x0ea5e9, 0.16, 0.045, 'nav-sweep-lane-fill')
        this.addPolyline(lane.left, 0x38bdf8, 0.9, 0.06, false, 'nav-sweep-left')
        this.addPolyline(lane.right, 0x38bdf8, 0.9, 0.06, false, 'nav-sweep-right')
      }
      const pathPoints = lane
        ? lane.center.map((p) => ({ x: p.x, y: p.y }))
        : data.path.map((p) => ({ x: p.x, y: p.y }))
      this.addPathRibbon(pathPoints, 0.10, 0x7dd3fc, 0.95, 0.064, 'nav-planned-path-ribbon')
      this.addPolyline(pathPoints, 0xf0f9ff, 1, 0.068, false, 'nav-planned-path')
    }

    if (actualPath.length >= 2) {
      this.addPathRibbon(actualPath, 0.06, 0x22c55e, 0.7, 0.069, 'nav-actual-path-ribbon')
      this.addPolyline(actualPath, 0x86efac, 0.95, 0.071, false, 'nav-actual-path')
    }

    const pose = data.pose
    if (pose.x !== null && pose.y !== null && data.footprint.length >= 3) {
      const fpWorld = navFootprintAt(data.footprint, pose.x, pose.y, pose.yaw ?? 0)
      const stopping =
        data.safety.hardStop || data.safety.state === 'STOP' || data.safety.state === 'STALE'
      this.addZone(
        fpWorld,
        stopping ? 0xf87171 : 0x38bdf8,
        stopping ? 0.22 : 0.16,
        1,
        0.055,
      )
      this.addPolyline(fpWorld, stopping ? 0xfca5a5 : 0x7dd3fc, 1, 0.072, true)
    }

    if (data.goal.valid && data.goal.x !== null && data.goal.y !== null) {
      this.addGoalMarker(data.goal.x, data.goal.y, data.goal.yaw ?? 0)
    }
  }
}
