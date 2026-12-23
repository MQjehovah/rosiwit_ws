import * as THREE from 'three'
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js'
import type { GridData } from '../ros/decode'
import type { TfTransform } from '../ros/tf'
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
    this.groundShadow.position.z = 0.002
    this.groundShadow.renderOrder = 1
    this.object.add(this.groundShadow)

    const bodyMat = new THREE.MeshLambertMaterial({
      color: 0x0e7490,
      transparent: true,
      opacity: 0.85,
    })
    const body = new THREE.Mesh(new THREE.BoxGeometry(0.9, 0.62, 0.32), bodyMat)
    body.position.z = 0.16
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
    nose.position.set(0.62, 0, 0.16)
    this.placeholder.add(nose)

    const mast = new THREE.Mesh(
      new THREE.CylinderGeometry(0.05, 0.05, 0.55, 8),
      new THREE.MeshLambertMaterial({ color: 0x94a3b8 }),
    )
    mast.position.set(0.05, 0, 0.45)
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

    // 旋转后再把脚底对齐 z=0、水平居中
    const wbox = new THREE.Box3().setFromObject(wrapper)
    const wcenter = wbox.getCenter(new THREE.Vector3())
    wrapper.position.set(-wcenter.x, -wcenter.y, -wbox.min.z)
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
