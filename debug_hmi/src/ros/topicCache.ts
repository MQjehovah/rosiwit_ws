import type { CloudData, GridData } from './decode'

/**
 * 前端显示项缓存（IndexedDB）。
 *
 * 显示项勾选「缓存」后，除了让 bridge 保留最后一条消息，HMI 本机也保存最后一帧
 * 点云/栅格；刷新页面或重新打开应用时先恢复本机缓存，不必等待设备重新发帧。
 * 缓存按显示项 id 存储，取消缓存 / 删除显示项时同步清理。
 */

const DB_NAME = 'debug_hmi_topic_cache'
const DB_VERSION = 1
const STORE = 'frames'
const SCHEMA = 1

interface CachedCloudRecord {
  schema: number
  kind: 'cloud'
  savedAt: number
  count: number
  total: number
  frame: string
  positions: Float32Array
  colors: Float32Array | null
  intensity: Float32Array | null
  bbox: CloudData['bbox']
  stamp?: number
  voxel?: number
  maxPoints?: number
  sourceCount?: number
  rangeRadius?: number
  center?: CloudData['center']
}

interface CachedGridRecord {
  schema: number
  kind: 'grid'
  savedAt: number
  width: number
  height: number
  resolution: number
  origin: GridData['origin']
  data: Int8Array
  frame: string
  stamp?: number
  step?: number
}

type CachedRecord = CachedCloudRecord | CachedGridRecord

const writeChains = new Map<string, Promise<void>>()

function openDb(): Promise<IDBDatabase> {
  return new Promise((resolve, reject) => {
    const req = indexedDB.open(DB_NAME, DB_VERSION)
    req.onupgradeneeded = () => {
      const db = req.result
      if (!db.objectStoreNames.contains(STORE)) db.createObjectStore(STORE)
    }
    req.onsuccess = () => resolve(req.result)
    req.onerror = () => reject(req.error ?? new Error('topic cache db open failed'))
  })
}

async function putRecord(id: string, record: CachedRecord): Promise<void> {
  const db = await openDb()
  try {
    await new Promise<void>((resolve, reject) => {
      const tx = db.transaction(STORE, 'readwrite')
      tx.objectStore(STORE).put(record, id)
      tx.oncomplete = () => resolve()
      tx.onerror = () => reject(tx.error ?? new Error('topic cache write failed'))
    })
  } finally {
    db.close()
  }
}

async function readRecord(id: string): Promise<CachedRecord | null> {
  const db = await openDb()
  try {
    const record = await new Promise<CachedRecord | null>((resolve, reject) => {
      const tx = db.transaction(STORE, 'readonly')
      const req = tx.objectStore(STORE).get(id)
      req.onsuccess = () => resolve((req.result as CachedRecord) ?? null)
      req.onerror = () => reject(req.error ?? new Error('topic cache read failed'))
    })
    if (!record || record.schema !== SCHEMA) return null
    return record
  } finally {
    db.close()
  }
}

function enqueueWrite(id: string, task: () => Promise<void>): Promise<void> {
  const prev = writeChains.get(id) ?? Promise.resolve()
  const next = prev.catch(() => undefined).then(task)
  writeChains.set(id, next)
  next.finally(() => {
    if (writeChains.get(id) === next) writeChains.delete(id)
  })
  return next
}

function asFloat32(value: unknown): Float32Array | null {
  if (value instanceof Float32Array) return value
  if (ArrayBuffer.isView(value)) {
    const view = value as ArrayBufferView
    return new Float32Array(view.buffer, view.byteOffset, Math.floor(view.byteLength / 4))
  }
  return null
}

function asInt8(value: unknown, expected: number): Int8Array | null {
  if (value instanceof Int8Array && value.length >= expected) return value
  if (ArrayBuffer.isView(value)) {
    const view = value as ArrayBufferView
    if (view.byteLength >= expected) return new Int8Array(view.buffer, view.byteOffset, expected)
  }
  return null
}

export function saveDisplayCloudCache(id: string, cloud: CloudData): Promise<void> {
  if (typeof indexedDB === 'undefined' || !id || !cloud.count) return Promise.resolve()
  const record: CachedCloudRecord = {
    schema: SCHEMA,
    kind: 'cloud',
    savedAt: Date.now(),
    count: cloud.count,
    total: cloud.total,
    frame: cloud.frame || 'map',
    positions: cloud.positions,
    colors: cloud.colors ?? null,
    intensity: cloud.intensity ?? null,
    bbox: cloud.bbox,
    stamp: cloud.stamp,
    voxel: cloud.voxel,
    maxPoints: cloud.maxPoints,
    sourceCount: cloud.sourceCount,
    rangeRadius: cloud.rangeRadius,
    center: cloud.center,
  }
  return enqueueWrite(id, () => putRecord(id, record)).catch(() => {
    /* 配额不足/浏览器禁用时不影响实时显示 */
  })
}

export function saveDisplayGridCache(id: string, grid: GridData): Promise<void> {
  if (typeof indexedDB === 'undefined' || !id || !grid.width || !grid.height) return Promise.resolve()
  const record: CachedGridRecord = {
    schema: SCHEMA,
    kind: 'grid',
    savedAt: Date.now(),
    width: grid.width,
    height: grid.height,
    resolution: grid.resolution,
    origin: grid.origin,
    data: grid.data,
    frame: grid.frame || 'map',
    stamp: grid.stamp,
    step: grid.step,
  }
  return enqueueWrite(id, () => putRecord(id, record)).catch(() => {
    /* ignore */
  })
}

export async function loadDisplayCloudCache(id: string): Promise<CloudData | null> {
  if (typeof indexedDB === 'undefined' || !id) return null
  try {
    const rec = await readRecord(id)
    if (!rec || rec.kind !== 'cloud') return null
    const positions = asFloat32(rec.positions)
    if (!positions || positions.length < rec.count * 3 || !rec.count) return null
    const colors = asFloat32(rec.colors)
    const intensity = asFloat32(rec.intensity)
    return {
      positions,
      colors: colors && colors.length >= rec.count * 3 ? colors : null,
      intensity: intensity && intensity.length >= rec.count ? intensity : null,
      count: rec.count,
      total: rec.total || rec.count,
      frame: rec.frame || 'map',
      bbox: rec.bbox ?? null,
      stamp: rec.stamp,
      voxel: rec.voxel,
      maxPoints: rec.maxPoints,
      sourceCount: rec.sourceCount,
      rangeRadius: rec.rangeRadius,
      center: rec.center ?? null,
    }
  } catch {
    return null
  }
}

export async function loadDisplayGridCache(id: string): Promise<GridData | null> {
  if (typeof indexedDB === 'undefined' || !id) return null
  try {
    const rec = await readRecord(id)
    if (!rec || rec.kind !== 'grid') return null
    const expected = rec.width * rec.height
    if (!expected) return null
    const data = asInt8(rec.data, expected)
    if (!data) return null
    return {
      width: rec.width,
      height: rec.height,
      resolution: rec.resolution || 0.05,
      origin: rec.origin,
      data,
      frame: rec.frame || 'map',
      stamp: rec.stamp,
      step: rec.step,
    }
  } catch {
    return null
  }
}

export async function deleteDisplayFrameCache(id: string): Promise<void> {
  if (typeof indexedDB === 'undefined' || !id) return
  try {
    const db = await openDb()
    try {
      await new Promise<void>((resolve, reject) => {
        const tx = db.transaction(STORE, 'readwrite')
        tx.objectStore(STORE).delete(id)
        tx.oncomplete = () => resolve()
        tx.onerror = () => reject(tx.error ?? new Error('topic cache delete failed'))
      })
    } finally {
      db.close()
    }
  } catch {
    /* ignore */
  }
}

export async function clearAllDisplayFrameCache(): Promise<void> {
  if (typeof indexedDB === 'undefined') return
  try {
    const db = await openDb()
    try {
      await new Promise<void>((resolve, reject) => {
        const tx = db.transaction(STORE, 'readwrite')
        tx.objectStore(STORE).clear()
        tx.oncomplete = () => resolve()
        tx.onerror = () => reject(tx.error ?? new Error('topic cache clear failed'))
      })
    } finally {
      db.close()
    }
  } catch {
    /* ignore */
  }
}
