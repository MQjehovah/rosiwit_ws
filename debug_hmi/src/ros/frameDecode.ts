import { intensityColors, type CloudData, type GridData } from './decode'

/** 大帧解码（栅格 / 点云），可在 Web Worker 中复用。 */

async function inflate(bytes: Uint8Array): Promise<Uint8Array> {
  const DS = (globalThis as any).DecompressionStream
  if (!DS) throw new Error('浏览器不支持 DecompressionStream（需要 Chrome/Edge 80+）')
  const stream = new Blob([bytes]).stream().pipeThrough(new DS('deflate'))
  return new Uint8Array(await new Response(stream).arrayBuffer())
}

export async function decodeGrid(frame: any): Promise<GridData> {
  const width = Number(frame.width) || 0
  const height = Number(frame.height) || 0
  if (!width || !height) throw new Error('栅格尺寸为 0')
  const raw = Number(frame.compression) === 1 ? await inflate(frame.data) : frame.data
  const total = width * height
  if (raw.byteLength < total) throw new Error(`栅格数据不足：${raw.byteLength} < ${total}`)
  return {
    stream: frame.stream || '',
    width,
    height,
    resolution: Number(frame.resolution) || 0.05,
    origin: {
      x: Number(frame.origin?.x) || 0,
      y: Number(frame.origin?.y) || 0,
      theta: Number(frame.origin?.theta) || 0,
    },
    data: new Int8Array(raw.buffer, raw.byteOffset, total),
    frame: frame.header?.frame_id || 'map',
    stamp: Number(frame.header?.stamp) || 0,
  }
}

export async function decodeCloud(frame: any): Promise<CloudData> {
  const count = Number(frame.count) || 0
  if (!count) throw new Error('点云为空')
  const raw = Number(frame.compression) === 1 ? await inflate(frame.xyz_cm) : frame.xyz_cm
  if (raw.byteLength < count * 6) throw new Error(`点云数据不足：${raw.byteLength} < ${count * 6}`)

  const view = new DataView(raw.buffer, raw.byteOffset, raw.byteLength)
  const originX = Number(frame.origin_x) || 0
  const originY = Number(frame.origin_y) || 0
  const originZ = Number(frame.origin_z) || 0
  const positions = new Float32Array(count * 3)
  let minX = Infinity
  let minY = Infinity
  let minZ = Infinity
  let maxX = -Infinity
  let maxY = -Infinity
  let maxZ = -Infinity
  for (let i = 0; i < count; i++) {
    const x = view.getInt16(i * 6, true) / 100 + originX
    const y = view.getInt16(i * 6 + 2, true) / 100 + originY
    const z = view.getInt16(i * 6 + 4, true) / 100 + originZ
    positions[i * 3] = x
    positions[i * 3 + 1] = y
    positions[i * 3 + 2] = z
    if (x < minX) minX = x
    if (x > maxX) maxX = x
    if (y < minY) minY = y
    if (y > maxY) maxY = y
    if (z < minZ) minZ = z
    if (z > maxZ) maxZ = z
  }
  // 强度/持久度通道 (可选): uint8 [count], 与 xyz 同顺序; 没有就是 null.
  let colors: Float32Array | null = null
  let intensity: Float32Array | null = null
  const iv = frame.intensity
  if (iv && iv.byteLength) {
    const rawI = Number(frame.compression) === 1 ? await inflate(iv) : iv
    if (rawI && rawI.byteLength >= count) {
      colors = intensityColors(rawI as Uint8Array, count)
      intensity = new Float32Array(count)
      for (let i = 0; i < count; i++) intensity[i] = rawI[i]
    }
  }
  const rangeRadius = Number(frame.range_radius) || 0
  const maxPoints = Number(frame.max_points) || 0
  const sourceCount = Number(frame.source_count) || 0
  return {
    positions,
    colors,
    intensity,
    count,
    total: sourceCount || count,
    frame: frame.header?.frame_id || 'map',
    bbox: count ? { min: [minX, minY, minZ], max: [maxX, maxY, maxZ] } : null,
    stamp: Number(frame.header?.stamp) || 0,
    voxel: Number(frame.voxel) || 0,
    maxPoints: maxPoints || undefined,
    sourceCount: sourceCount || undefined,
    rangeRadius,
    center:
      rangeRadius > 0
        ? { x: Number(frame.center_x) || 0, y: Number(frame.center_y) || 0 }
        : null,
  }
}
